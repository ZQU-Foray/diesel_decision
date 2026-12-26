"""2027.1.6 完整形态考核一键启动文件（支持真车与离线仿真录屏双模式）。

示例：
- 离线 VM 绕桩 + RViz2 可视化演示：
    ros2 launch diesel_decision assessment.launch.py scenario:=slalom sim:=true rviz:=true
- 离线 VM 比赛场地避障 + RViz2 演示：
    ros2 launch diesel_decision assessment.launch.py scenario:=field sim:=true inject_dynamic:=true rviz:=true
- 实车上机（已启动定位与底盘桥）：
    ros2 launch diesel_decision assessment.launch.py scenario:=slalom sim:=false rviz:=true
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
}


def _resolve_nav_file(explicit: str, rel_path: str) -> str:
    if explicit:
        return explicit
    env_nav = os.environ.get("DIESEL_NAV_SOURCE_DIR")
    candidates = [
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
        f"未找到导航配置文件 '{rel_path}'，请设置 nav_*_file 启动参数或 DIESEL_NAV_SOURCE_DIR"
    )


def _build_nodes(context):
    share = get_package_share_directory("diesel_decision")
    scenario = LaunchConfiguration("scenario").perform(context)
    if scenario not in SCENARIO_TO_PROFILE:
        raise ValueError(
            f"unsupported scenario '{scenario}', expected one of {tuple(SCENARIO_TO_PROFILE)}"
        )

    profile = SCENARIO_TO_PROFILE[scenario]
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
    )
    nav_robot = _resolve_nav_file(
        LaunchConfiguration("nav_robot_file").perform(context),
        "config/rmul_2027.yaml",
    )
    nav_regions = _resolve_nav_file(
        LaunchConfiguration("nav_regions_file").perform(context),
        "config/rmul_2027.regions.txt",
    )

    param_files = [
        os.path.join(share, "config", "decision.yaml"),
        os.path.join(share, "config", "profiles", f"{profile}.yaml"),
        {
            "backend": "diesel",
            "nav_params_file": nav_params,
            "nav_robot_file": nav_robot,
            "nav_regions_file": nav_regions,
            "cmd_vel_frame": cmd_vel_frame,
            "pose_source": pose_source,
            "viz_enabled": True,
        },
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
                description="考核场景：slalom（6m x 1m 四桩绕桩）或 field（RMUL 2027 场地演示）",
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
            DeclareLaunchArgument("nav_params_file", default_value=""),
            DeclareLaunchArgument("nav_robot_file", default_value=""),
            DeclareLaunchArgument("nav_regions_file", default_value=""),
            OpaqueFunction(function=_build_nodes),
        ]
    )
