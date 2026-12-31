"""2027.1.6 完整形态考核一键启动文件（支持真车与离线仿真录屏双模式）。

示例：
- 离线 VM 绕桩 + RViz2 可视化演示：
    ros2 launch diesel_decision assessment.launch.py scenario:=slalom sim:=true rviz:=true nav_dir:=<diesel_navigation 路径>
- 离线 VM 比赛场地避障 + RViz2 演示：
    ros2 launch diesel_decision assessment.launch.py scenario:=field sim:=true inject_dynamic:=true rviz:=true nav_dir:=<diesel_navigation 路径>
- 离线 VM 选做项 5 隧道往返 3 次演示：
    ros2 launch diesel_decision assessment.launch.py scenario:=tunnel sim:=true rviz:=true nav_dir:=<diesel_navigation 路径>
- 实车上机（已启动定位与底盘桥，先低速暂停核对 RViz2 再放行）：
    ros2 launch diesel_decision assessment.launch.py scenario:=slalom sim:=false start_paused:=true max_linear:=0.6 rviz:=true nav_dir:=<diesel_navigation 路径>
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription

SCENARIO_TO_PROFILE = {
    "slalom": "assessment_slalom",
    "field": "assessment_field_demo",
    "tunnel": "assessment_tunnel",
}


def _resolve_nav_file(explicit: str, rel_path: str, nav_dir: str = "") -> str:
    if explicit:
        return explicit
    env_nav = os.environ.get("DIESEL_NAV_SOURCE_DIR")
    candidates = [
        Path(nav_dir) if nav_dir else None,
        Path(env_nav) if env_nav else None,
        Path(__file__).resolve().parents[2] / "diesel_navigation",
        Path.cwd() / "diesel_navigation",
        Path.cwd().parent / "diesel_navigation",
        Path.home() / "ZQU-Foray" / "diesel_navigation",
    ]
    for root in candidates:
        if root is not None:
            candidate = root / rel_path
            if candidate.is_file():
                return str(candidate)
    raise FileNotFoundError(
        f"未找到导航配置文件 '{rel_path}'，请设置 nav_dir、nav_*_file 启动参数或 DIESEL_NAV_SOURCE_DIR"
    )


def _parse_optional_bool(raw: str, name: str):
    text = raw.strip().lower()
    if not text:
        return None
    if text in ("true", "1", "yes", "on"):
        return True
    if text in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"invalid boolean for '{name}': '{raw}'")


def _build_nodes(context):
    share = get_package_share_directory("diesel_decision")
    scenario = LaunchConfiguration("scenario").perform(context)
    if scenario not in SCENARIO_TO_PROFILE:
        raise ValueError(
            f"unsupported scenario '{scenario}', expected one of {tuple(SCENARIO_TO_PROFILE)}"
        )

    profile = SCENARIO_TO_PROFILE[scenario]
    profile_file = LaunchConfiguration("profile_file").perform(context).strip()
    nav_dir = LaunchConfiguration("nav_dir").perform(context).strip()
    use_sim = LaunchConfiguration("sim").perform(context).lower() == "true"
    use_rviz = LaunchConfiguration("rviz").perform(context).lower() == "true"
    inject_dynamic = (
        LaunchConfiguration("inject_dynamic").perform(context).lower() == "true"
    )
    cmd_vel_frame = LaunchConfiguration("cmd_vel_frame").perform(context)
    pose_source = LaunchConfiguration("pose_source").perform(context)

    nav_params = _resolve_nav_file(
        LaunchConfiguration("nav_params_file").perform(context),
        "config/shared.yaml",
        nav_dir,
    )
    nav_robot = _resolve_nav_file(
        LaunchConfiguration("nav_robot_file").perform(context),
        "config/rmul_2027.yaml",
        nav_dir,
    )
    nav_regions = _resolve_nav_file(
        LaunchConfiguration("nav_regions_file").perform(context),
        "config/rmul_2027.regions.txt",
        nav_dir,
    )

    resolved_profile = (
        profile_file
        if profile_file
        else os.path.join(share, "config", "profiles", f"{profile}.yaml")
    )
    overrides = {
        "backend": "diesel",
        "nav_params_file": nav_params,
        "nav_robot_file": nav_robot,
        "nav_regions_file": nav_regions,
        "cmd_vel_frame": cmd_vel_frame,
        "pose_source": pose_source,
        "viz_enabled": True,
    }

    start_paused = _parse_optional_bool(
        LaunchConfiguration("start_paused").perform(context), "start_paused"
    )
    if start_paused is not None:
        overrides["assessment_start_paused"] = start_paused

    tunnel_bypass = _parse_optional_bool(
        LaunchConfiguration("tunnel_bypass").perform(context), "tunnel_bypass"
    )
    if tunnel_bypass is not None:
        overrides["tunnel_bypass_default"] = tunnel_bypass

    max_linear_raw = LaunchConfiguration("max_linear").perform(context).strip()
    if max_linear_raw:
        overrides["assessment_max_linear_mps"] = float(max_linear_raw)

    max_accel_raw = LaunchConfiguration("max_accel").perform(context).strip()
    if max_accel_raw:
        overrides["assessment_max_accel_mps2"] = float(max_accel_raw)

    ox_raw = LaunchConfiguration("offset_x").perform(context).strip()
    oy_raw = LaunchConfiguration("offset_y").perform(context).strip()
    oyaw_raw = LaunchConfiguration("offset_yaw").perform(context).strip()
    if ox_raw or oy_raw or oyaw_raw:
        overrides["assessment_frame_offset"] = [
            float(ox_raw or "0.0"),
            float(oy_raw or "0.0"),
            float(oyaw_raw or "0.0"),
        ]

    param_files = [
        os.path.join(share, "config", "decision.yaml"),
        resolved_profile,
        overrides,
    ]

    nodes = [
        Node(
            package="diesel_decision",
            executable="diesel_decision_node",
            output="screen",
            parameters=param_files,
        )
    ]

    if use_sim:
        sim_args = [
            "--scenario",
            scenario,
            "--cmd-vel-frame",
            cmd_vel_frame,
        ]
        if nav_dir:
            sim_args.extend(["--nav-dir", nav_dir])
        if inject_dynamic:
            sim_args.append("--inject-dynamic")
        nodes.append(
            Node(
                package="diesel_decision",
                executable="diesel_assessment_sim",
                output="screen",
                arguments=sim_args,
            )
        )

    if use_rviz:
        rviz_cfg = os.path.join(share, "config", "rviz", "sentry_nav_assessment.rviz")
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                output="screen",
                arguments=["-d", rviz_cfg],
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario",
                default_value="slalom",
                description="考核场景：slalom（6m x 1m 四桩绕桩）、field（RMUL 2027 场地演示）或 tunnel（250mm 隧道往返 3 次）",
            ),
            DeclareLaunchArgument(
                "profile_file",
                default_value="",
                description="自定义考核配置 YAML 路径（例如由 diesel_generate_slalom 生成）；非空时覆盖内置 scenario 配置",
            ),
            DeclareLaunchArgument(
                "nav_dir",
                default_value="",
                description="diesel_navigation 源码根目录（用于解析 config/* 与 maps/rmul_2027/*）",
            ),
            DeclareLaunchArgument(
                "sim",
                default_value="false",
                description="是否启动离线运动学仿真演示台（无真车时置 true）",
            ),
            DeclareLaunchArgument(
                "inject_dynamic",
                default_value="false",
                description="仿真模式下是否投放动态障碍演示实时避障",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="是否同步启动 RViz2 并加载四要素考核配置",
            ),
            DeclareLaunchArgument(
                "cmd_vel_frame",
                default_value="base_footprint",
                description="cmd_vel 坐标系：base_footprint（车体系）或 map（世界系）",
            ),
            DeclareLaunchArgument(
                "pose_source",
                default_value="auto",
                description="位姿源：auto / odom / localization_state",
            ),
            DeclareLaunchArgument(
                "start_paused",
                default_value="",
                description="可选覆盖 assessment_start_paused（true/false）",
            ),
            DeclareLaunchArgument(
                "max_linear",
                default_value="",
                description="可选覆盖考核线速度上限（m/s，0 表示沿用导航配置）",
            ),
            DeclareLaunchArgument(
                "max_accel",
                default_value="",
                description="可选覆盖考核加速度上限（m/s²，0 表示沿用导航配置）",
            ),
            DeclareLaunchArgument(
                "offset_x",
                default_value="",
                description="可选刚体 X 平移偏移（m）",
            ),
            DeclareLaunchArgument(
                "offset_y",
                default_value="",
                description="可选刚体 Y 平移偏移（m）",
            ),
            DeclareLaunchArgument(
                "offset_yaw",
                default_value="",
                description="可选刚体偏航旋转偏移（rad）",
            ),
            DeclareLaunchArgument(
                "tunnel_bypass",
                default_value="",
                description="可选覆盖 tunnel_bypass_default（true/false）",
            ),
            DeclareLaunchArgument("nav_params_file", default_value=""),
            DeclareLaunchArgument("nav_robot_file", default_value=""),
            DeclareLaunchArgument("nav_regions_file", default_value=""),
            OpaqueFunction(function=_build_nodes),
        ]
    )
