#!/usr/bin/env python3
"""2027.1.6 必做项 1（6 m x 1 m 四桩全自动绕桩）现场标定 YAML 生成器。

纯 Python 标准库实现，无 ROS 依赖。现场 SLAM 建图后只需量出起始位置与
方向（或起始位置 + 1 号标志物坐标），即可一键生成严格符合横向 6 m、纵向 1 m
几何排布及安全绕桩余量的 diesel_decision_node 参数文件。

示例：
    python3 scripts/generate_slalom_profile.py --start 1.2 0.8 --heading-deg 12 -o /tmp/field_slalom.yaml
    ros2 run diesel_decision diesel_generate_slalom --start 0.0 0.0 --cone1 6.0 1.0 --max-linear 1.0 -o field.yaml
"""

import argparse
import math
import sys
from pathlib import Path

# 2027.1.6 考核必做项 1 官方几何间距（横向 6.0 m、纵向 1.0 m）
TRANSVERSE_SPACING_M = 6.0
LONGITUDINAL_SPACING_M = 1.0
OFFICIAL_START_TO_CONE1_M = math.hypot(TRANSVERSE_SPACING_M, LONGITUDINAL_SPACING_M)
# 593 mm 车体半宽 0.2965 m + 桩半径 0.15 m = 0.4465 m，留出切弯安全下限 0.65 m
MIN_CLEARANCE_M = 0.65
MAX_LINEAR_CAP_MPS = 6.0
MAX_ACCEL_CAP_MPS2 = 15.0


def _local_to_world(
    start: tuple[float, float],
    heading_rad: float,
    mirror_y: bool,
    lx: float,
    ly: float,
) -> tuple[float, float]:
    sy = -ly if mirror_y else ly
    c = math.cos(heading_rad)
    s = math.sin(heading_rad)
    return (start[0] + lx * c - sy * s, start[1] + lx * s + sy * c)


def compute_heading_from_cone1(
    start: tuple[float, float],
    cone1: tuple[float, float],
    mirror_y: bool = False,
) -> tuple[float, float]:
    """由实测起点与 1 号桩坐标反算场地坐标系偏航角（rad）及实测距离（m）。"""
    dx = cone1[0] - start[0]
    dy = cone1[1] - start[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        raise ValueError("起点与 1 号标志物坐标重合，无法计算方向")
    local_y = -LONGITUDINAL_SPACING_M if mirror_y else LONGITUDINAL_SPACING_M
    heading = math.atan2(dy, dx) - math.atan2(local_y, TRANSVERSE_SPACING_M)
    return heading, dist


def compute_slalom_geometry(
    start: tuple[float, float] = (2.5, 1.5),
    heading_rad: float = 0.0,
    mirror_y: bool = False,
    clearance_m: float = 1.0,
    cone_radius_m: float = 0.15,
) -> tuple[
    list[tuple[float, float]], list[tuple[float, float, float]], tuple[float, float]
]:
    """计算 13 个绕桩航点、4 个标志物及终点在 map 坐标系中的精确坐标。"""
    if not all(
        math.isfinite(v) for v in (*start, heading_rad, clearance_m, cone_radius_m)
    ):
        raise ValueError("几何输入参数必须为有限浮点数")
    if clearance_m < MIN_CLEARANCE_M:
        raise ValueError(
            f"clearance_m={clearance_m:.3f} 过小，须 >= {MIN_CLEARANCE_M:.2f} m 以避免切弯碰桩"
        )
    if cone_radius_m <= 0.0:
        raise ValueError("cone_radius_m 必须大于 0")

    t = TRANSVERSE_SPACING_M
    d = LONGITUDINAL_SPACING_M
    c = clearance_m

    local_cones = [
        (t, 1.0 * d),
        (0.0, 2.0 * d),
        (t, 3.0 * d),
        (0.0, 4.0 * d),
    ]
    local_finish = (t, 5.0 * d)
    # 沿用已在 Ubuntu 闭环验证的 S 弯外扩比例（默认 c=1.0 时与 assessment_slalom.yaml 精确一致）。
    local_waypoints = [
        (t + 0.20 * c, 1.0 * d - 0.90 * c),
        (t + 1.05 * c, 1.0 * d),
        (t - 0.10 * c, 1.0 * d + 0.90 * c),
        (0.0 - 0.10 * c, 2.0 * d - 0.90 * c),
        (0.0 - 1.05 * c, 2.0 * d),
        (0.0 + 0.10 * c, 2.0 * d + 0.90 * c),
        (t + 0.10 * c, 3.0 * d - 0.90 * c),
        (t + 1.05 * c, 3.0 * d),
        (t - 0.10 * c, 3.0 * d + 0.90 * c),
        (0.0 - 0.10 * c, 4.0 * d - 0.90 * c),
        (0.0 - 1.05 * c, 4.0 * d),
        (0.0 + 0.10 * c, 4.0 * d + 0.90 * c),
        local_finish,
    ]

    waypoints = [
        _local_to_world(start, heading_rad, mirror_y, lx, ly)
        for lx, ly in local_waypoints
    ]
    cones = [
        (*_local_to_world(start, heading_rad, mirror_y, lx, ly), cone_radius_m)
        for lx, ly in local_cones
    ]
    finish = _local_to_world(start, heading_rad, mirror_y, *local_finish)
    return waypoints, cones, finish


def render_profile_yaml(
    start: tuple[float, float],
    heading_rad: float,
    mirror_y: bool,
    clearance_m: float,
    cone_radius_m: float,
    max_linear_mps: float,
    max_accel_mps2: float,
    start_paused: bool,
    cmd_vel_frame: str,
    pose_source: str,
) -> str:
    """生成可直接传给 assessment.launch.py profile_file:=... 的标准 YAML 文本。"""
    if not (
        math.isfinite(max_linear_mps) and 0.0 <= max_linear_mps <= MAX_LINEAR_CAP_MPS
    ):
        raise ValueError(f"max_linear_mps 必须在 [0.0, {MAX_LINEAR_CAP_MPS}] 范围内")
    if not (
        math.isfinite(max_accel_mps2) and 0.0 <= max_accel_mps2 <= MAX_ACCEL_CAP_MPS2
    ):
        raise ValueError(f"max_accel_mps2 必须在 [0.0, {MAX_ACCEL_CAP_MPS2}] 范围内")
    if cmd_vel_frame not in ("base_footprint", "map"):
        raise ValueError(f"不支持的 cmd_vel_frame: {cmd_vel_frame}")
    if pose_source not in ("auto", "odom", "localization_state"):
        raise ValueError(f"不支持的 pose_source: {pose_source}")

    waypoints, cones, finish = compute_slalom_geometry(
        start=start,
        heading_rad=heading_rad,
        mirror_y=mirror_y,
        clearance_m=clearance_m,
        cone_radius_m=cone_radius_m,
    )
    heading_deg = math.degrees(heading_rad)
    wp_lines = [f"      {x:.4f}, {y:.4f}, {heading_rad:.6f}" for x, y in waypoints]
    cone_lines = [f"      {x:.4f}, {y:.4f}, {r:.4f}" for x, y, r in cones]

    lines = [
        "# 由 diesel_generate_slalom 自动生成的 2027.1.6 现场绕桩配置文件（6 m x 1 m 四桩）",
        f"# 起始位置: ({start[0]:.4f}, {start[1]:.4f})  偏航角: {heading_deg:.3f}°  镜像: {mirror_y}",
        f"# 终点位置: ({finish[0]:.4f}, {finish[1]:.4f})  绕桩外扩余量: {clearance_m:.3f} m",
        "diesel_decision_node:",
        "  ros__parameters:",
        "    assessment_mode: true",
        "    assessment_loop: false",
        "    assessment_continuous: true",
        "    assessment_waypoint_pass_radius_m: 0.45",
        "    assessment_goal_tolerance_m: 0.18",
        "    assessment_window_length_m: 4.5",
        f"    assessment_start_paused: {'true' if start_paused else 'false'}",
        f"    assessment_max_linear_mps: {max_linear_mps:.3f}",
        f"    assessment_max_accel_mps2: {max_accel_mps2:.3f}",
        f"    cmd_vel_frame: {cmd_vel_frame}",
        f"    pose_source: {pose_source}",
        "    tunnel_bypass_default: false",
        "    viz_enabled: true",
        "    assessment_waypoints: [",
        ",\n".join(wp_lines),
        "    ]",
        "    assessment_cone_markers: [",
        ",\n".join(cone_lines),
        "    ]",
        "",
    ]
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="生成 2027.1.6 现场标定 6 m x 1 m 全自动绕桩 YAML 配置"
    )
    parser.add_argument(
        "--start",
        nargs=2,
        type=float,
        metavar=("X", "Y"),
        default=[2.5, 1.5],
        help="实测起始位置坐标（map 系，米），默认 2.5 1.5",
    )
    orient = parser.add_mutually_exclusive_group()
    orient.add_argument(
        "--heading-deg",
        type=float,
        default=0.0,
        help="起点指向 1 号桩横向方向的偏航角（度），默认 0.0",
    )
    orient.add_argument(
        "--cone1",
        nargs=2,
        type=float,
        metavar=("X1", "Y1"),
        default=None,
        help="实测 1 号标志物坐标（map 系，米），自动反算场地旋转角",
    )
    parser.add_argument(
        "--mirror-y",
        action="store_true",
        help="镜像纵向排布方向（当 1 号桩位于起点右侧而非左侧时使用）",
    )
    parser.add_argument(
        "--clearance",
        type=float,
        default=1.0,
        help=f"绕桩外扩基准距离（米，须 >= {MIN_CLEARANCE_M:.2f}），默认 1.0",
    )
    parser.add_argument(
        "--cone-radius",
        type=float,
        default=0.15,
        help="转弯标志物半径（米），默认 0.15",
    )
    parser.add_argument(
        "--max-linear",
        type=float,
        default=0.0,
        help=f"线速度上限（m/s，0 表示沿用导航默认，上限 {MAX_LINEAR_CAP_MPS:.1f}）",
    )
    parser.add_argument(
        "--max-accel",
        type=float,
        default=0.0,
        help=f"加速度上限（m/s²，0 表示沿用导航默认，上限 {MAX_ACCEL_CAP_MPS2:.1f}）",
    )
    paused_group = parser.add_mutually_exclusive_group()
    paused_group.add_argument(
        "--start-paused",
        dest="start_paused",
        action="store_true",
        default=True,
        help="默认开启启动暂停安全锁（推荐实车）",
    )
    paused_group.add_argument(
        "--no-start-paused",
        dest="start_paused",
        action="store_false",
        help="关闭启动暂停安全锁",
    )
    parser.add_argument(
        "--cmd-vel-frame",
        choices=["base_footprint", "map"],
        default="base_footprint",
        help="cmd_vel 坐标系，默认 base_footprint",
    )
    parser.add_argument(
        "--pose-source",
        choices=["auto", "odom", "localization_state"],
        default="auto",
        help="定位源策略，默认 auto",
    )
    parser.add_argument(
        "-o",
        "--output",
        default="-",
        help="输出 YAML 路径（'-' 表示打印到标准输出）",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    start = (float(args.start[0]), float(args.start[1]))
    try:
        if args.cone1 is not None:
            cone1 = (float(args.cone1[0]), float(args.cone1[1]))
            heading_rad, measured_dist = compute_heading_from_cone1(
                start, cone1, mirror_y=args.mirror_y
            )
            diff = abs(measured_dist - OFFICIAL_START_TO_CONE1_M)
            print(
                f"实测起点→1号桩距={measured_dist:.3f}m（理论 {OFFICIAL_START_TO_CONE1_M:.3f}m，"
                f"偏差 {diff:.3f}m），反算偏航角={math.degrees(heading_rad):.2f}°",
                file=sys.stderr,
            )
            if diff > 0.15:
                print(
                    "警告：实测起点至 1 号桩距离与官方 6 m x 1 m 理论值偏差 > 0.15 m，请复核测量！",
                    file=sys.stderr,
                )
        else:
            heading_rad = math.radians(float(args.heading_deg))

        yaml_text = render_profile_yaml(
            start=start,
            heading_rad=heading_rad,
            mirror_y=args.mirror_y,
            clearance_m=float(args.clearance),
            cone_radius_m=float(args.cone_radius),
            max_linear_mps=float(args.max_linear),
            max_accel_mps2=float(args.max_accel),
            start_paused=bool(args.start_paused),
            cmd_vel_frame=args.cmd_vel_frame,
            pose_source=args.pose_source,
        )
    except ValueError as exc:
        print(f"参数错误：{exc}", file=sys.stderr)
        return 2

    if args.output == "-":
        sys.stdout.write(yaml_text)
    else:
        out_path = Path(args.output)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(yaml_text, encoding="utf-8", newline="\n")
        print(f"已写入绕桩配置：{out_path}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
