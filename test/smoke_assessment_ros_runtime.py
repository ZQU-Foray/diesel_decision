#!/usr/bin/env python3
"""Ubuntu ROS 2 隔离域端到端冒烟：验证 6 m x 1 m 全自动绕桩、急停归零与 RViz2 四要素可视化。"""

import math
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from diesel_decision.msg import PrototypeDecision
from geometry_msgs.msg import Pose, PoseArray, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray

CONES = [(8.5, 2.5), (2.5, 3.5), (8.5, 4.5), (2.5, 5.5)]
CONE_RADIUS = 0.15


def build_slalom_map() -> OccupancyGrid:
    width = 240
    height = 160
    res = 0.05
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = res
    grid.info.width = width
    grid.info.height = height
    grid.info.origin.orientation.w = 1.0
    data = [0] * (width * height)
    for iy in range(height):
        wy = (iy + 0.5) * res
        row = iy * width
        for ix in range(width):
            if ix == 0 or iy == 0 or ix == width - 1 or iy == height - 1:
                data[row + ix] = 100
                continue
            wx = (ix + 0.5) * res
            for cx, cy in CONES:
                if math.hypot(wx - cx, wy - cy) <= CONE_RADIUS:
                    data[row + ix] = 100
                    break
    grid.data = data
    return grid


def main() -> None:
    os.environ["ROS_DOMAIN_ID"] = "175"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

    repo_root = Path(__file__).resolve().parents[1]
    env_nav = os.environ.get("DIESEL_NAV_SOURCE_DIR")
    candidates = [
        Path(env_nav) if env_nav else None,
        repo_root.parent / "diesel_navigation",
        Path.cwd() / "diesel_navigation",
        Path.cwd().parent / "diesel_navigation",
        Path.home() / "ZQU-Foray" / "diesel_navigation",
    ]
    nav_root = next((p for p in candidates if p and p.is_dir()), None)
    if nav_root is None:
        raise RuntimeError(
            "未找到 diesel_navigation 源码目录，可设置 DIESEL_NAV_SOURCE_DIR"
        )
    nav_files = [
        nav_root / "config/shared.yaml",
        nav_root / "config/rmul_2027.yaml",
        nav_root / "config/rmul_2027.regions.txt",
    ]
    if any(not p.is_file() for p in nav_files):
        raise RuntimeError("导航参数或区域表文件不存在")

    base_yaml = repo_root / "config/decision.yaml"
    profile_yaml = repo_root / "config/profiles/assessment_slalom.yaml"

    rclpy.init()
    node = Node("diesel_assessment_smoke")

    map_qos = QoSProfile(depth=1)
    map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    map_qos.reliability = ReliabilityPolicy.RELIABLE

    map_pub = node.create_publisher(OccupancyGrid, "map", map_qos)
    odom_pub = node.create_publisher(Odometry, "odom", 10)
    obs_pub = node.create_publisher(
        PoseArray, "/decision/dynamic_obstacles_circles", 10
    )
    estop_pub = node.create_publisher(Bool, "/decision/emergency_stop", map_qos)

    latest_cmd = Twist()
    cmd_count = 0
    zero_cmd_streak = 0
    peak_speed = 0.0
    hud_texts = []
    statuses = []
    viz_seen = {
        "trail": 0,
        "footprint": 0,
        "costmap_inflated": 0,
        "dyn_obs": 0,
        "planned_path": 0,
        "waypoints": 0,
        "vel_arrow": 0,
        "hud": 0,
    }

    def on_cmd(msg: Twist) -> None:
        nonlocal latest_cmd, cmd_count, zero_cmd_streak, peak_speed
        latest_cmd = msg
        cmd_count += 1
        speed = math.hypot(msg.linear.x, msg.linear.y)
        peak_speed = max(peak_speed, speed)
        if abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z) < 1e-6:
            zero_cmd_streak += 1
        else:
            zero_cmd_streak = 0

    def on_trail(msg: NavPath) -> None:
        if len(msg.poses) >= 5:
            viz_seen["trail"] += 1

    def on_path(msg: NavPath) -> None:
        if len(msg.poses) >= 5:
            viz_seen["planned_path"] += 1

    def on_costmap(msg: OccupancyGrid) -> None:
        if viz_seen["costmap_inflated"] > 0:
            viz_seen["costmap_inflated"] += 1
            return
        if any(1 <= v <= 99 for v in msg.data) and any(v == 100 for v in msg.data):
            viz_seen["costmap_inflated"] += 1

    def on_dyn_markers(msg: MarkerArray) -> None:
        if len(msg.markers) >= 2:
            viz_seen["dyn_obs"] += 1

    def on_wp_markers(msg: MarkerArray) -> None:
        if len(msg.markers) >= 10:
            viz_seen["waypoints"] += 1

    def on_footprint(msg: Marker) -> None:
        if msg.scale.x > 0.5:
            viz_seen["footprint"] += 1

    def on_arrow(msg: Marker) -> None:
        if msg.action == Marker.ADD and len(msg.points) == 2:
            viz_seen["vel_arrow"] += 1

    def on_hud(msg: Marker) -> None:
        if msg.text:
            hud_texts.append(msg.text)
            if "ASSESS" in msg.text and "WP" in msg.text:
                viz_seen["hud"] += 1

    node.create_subscription(Twist, "cmd_vel", on_cmd, 10)
    node.create_subscription(
        PrototypeDecision, "/decision/prototype_status", statuses.append, 10
    )
    node.create_subscription(NavPath, "/decision/viz/robot_trail", on_trail, 10)
    node.create_subscription(NavPath, "/decision/viz/planned_path", on_path, 10)
    node.create_subscription(
        OccupancyGrid, "/decision/viz/inflated_costmap", on_costmap, map_qos
    )
    node.create_subscription(
        MarkerArray, "/decision/viz/dynamic_obstacles", on_dyn_markers, 10
    )
    node.create_subscription(MarkerArray, "/decision/viz/waypoints", on_wp_markers, 10)
    node.create_subscription(Marker, "/decision/viz/robot_footprint", on_footprint, 10)
    node.create_subscription(Marker, "/decision/viz/cmd_vel_arrow", on_arrow, 10)
    node.create_subscription(Marker, "/decision/viz/hud_text", on_hud, 10)

    command = [
        "ros2",
        "run",
        "diesel_decision",
        "diesel_decision_node",
        "--ros-args",
        "--params-file",
        str(base_yaml),
        "--params-file",
        str(profile_yaml),
        "-p",
        "backend:=diesel",
        "-p",
        "assessment_start_paused:=true",
        "-p",
        "assessment_max_linear_mps:=2.2",
        "-p",
        f"nav_params_file:={nav_files[0]}",
        "-p",
        f"nav_robot_file:={nav_files[1]}",
        "-p",
        f"nav_regions_file:={nav_files[2]}",
    ]

    grid = build_slalom_map()
    # 故意设置非零初始朝向 0.6 rad（约 34°），端到端验证 base_footprint 速度旋转正确性。
    x, y, yaw = 2.5, 1.5, 0.60
    min_cone_dist = float("inf")
    dyn_obs = (5.5, 3.0)
    min_dyn_dist = float("inf")
    dyn_injected = False
    paused_verified = False
    paused_started = 0.0
    estop_tested = False
    estop_active = False
    estop_zero_ok = False
    estop_started = 0.0
    finish_zero_ticks = 0

    with tempfile.TemporaryFile(mode="w+t", encoding="utf-8") as log:
        process = subprocess.Popen(
            command,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            # 启动暂停约 1 s + 中途急停约 0.5 s + 2.2 m/s 限速在 VM 下需留足余量。
            deadline = time.monotonic() + 48.0
            last_step = time.monotonic()
            map_sent = False
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError("考核决策节点提前退出")

                now = time.monotonic()
                dt = max(0.01, min(0.08, now - last_step))
                last_step = now
                stamp = node.get_clock().now().to_msg()

                if not map_sent:
                    grid.header.stamp = stamp
                    map_pub.publish(grid)
                    map_sent = True

                # 全向车体系 -> 场地系积分（与真车底盘一致）
                vx_map = latest_cmd.linear.x * math.cos(
                    yaw
                ) - latest_cmd.linear.y * math.sin(yaw)
                vy_map = latest_cmd.linear.x * math.sin(
                    yaw
                ) + latest_cmd.linear.y * math.cos(yaw)
                x += vx_map * dt
                y += vy_map * dt
                yaw += latest_cmd.angular.z * dt

                for cx, cy in CONES:
                    min_cone_dist = min(min_cone_dist, math.hypot(x - cx, y - cy))
                if dyn_injected:
                    min_dyn_dist = min(
                        min_dyn_dist, math.hypot(x - dyn_obs[0], y - dyn_obs[1])
                    )

                odom = Odometry()
                odom.header.stamp = stamp
                odom.header.frame_id = "map"
                odom.child_frame_id = "base_footprint"
                odom.pose.pose.position.x = x
                odom.pose.pose.position.y = y
                odom.pose.pose.orientation.z = math.sin(yaw * 0.5)
                odom.pose.pose.orientation.w = math.cos(yaw * 0.5)
                odom_pub.publish(odom)

                last_status = statuses[-1] if statuses else None
                if last_status is not None:
                    if not paused_verified:
                        if paused_started == 0.0:
                            paused_started = now
                        if peak_speed > 1e-6:
                            raise RuntimeError(
                                f"start_paused=true 期间不应发布非零速度: {peak_speed:.3f}"
                            )
                        if (
                            now - paused_started >= 0.6
                            and viz_seen["waypoints"] > 0
                            and viz_seen["costmap_inflated"] > 0
                            and any("ESTOP" in t for t in hud_texts)
                        ):
                            paused_verified = True
                            estop_pub.publish(Bool(data=False))
                        for _ in range(32):
                            rclpy.spin_once(node, timeout_sec=0.0)
                        time.sleep(0.02)
                        continue

                    if not estop_tested and last_status.patrol_index >= 2:
                        estop_tested = True
                        estop_active = True
                        estop_started = now
                        estop_pub.publish(Bool(data=True))
                    if estop_active:
                        if zero_cmd_streak >= 3:
                            estop_zero_ok = True
                        if now - estop_started >= 0.45 and estop_zero_ok:
                            estop_active = False
                            estop_pub.publish(Bool(data=False))

                    if 3 <= last_status.patrol_index <= 6:
                        dyn_injected = True
                        pa = PoseArray()
                        pa.header.stamp = stamp
                        pa.header.frame_id = "map"
                        p = Pose()
                        p.position.x = dyn_obs[0]
                        p.position.y = dyn_obs[1]
                        p.position.z = 0.25
                        pa.poses.append(p)
                        obs_pub.publish(pa)
                    elif dyn_injected and last_status.patrol_index > 6:
                        pa = PoseArray()
                        pa.header.stamp = stamp
                        pa.header.frame_id = "map"
                        obs_pub.publish(pa)

                    if last_status.phase == "Succeeded":
                        if zero_cmd_streak >= 3:
                            finish_zero_ticks += 1
                        if finish_zero_ticks >= 2:
                            break

                # 排空 10 路高频话题回调，避免仅单次 spin_once 造成 cmd_vel 延迟积压。
                for _ in range(32):
                    rclpy.spin_once(node, timeout_sec=0.0)
                time.sleep(0.02)
            else:
                raise RuntimeError(
                    f"绕桩冒烟超时: pos=({x:.2f},{y:.2f}), "
                    f"last_status={statuses[-1] if statuses else None}, "
                    f"viz={viz_seen}"
                )

            if not paused_verified:
                raise RuntimeError("start_paused=true 暂停锁存与 RViz2 预显未通过")
            if not (0.5 < peak_speed <= 2.25):
                raise RuntimeError(
                    f"assessment_max_linear_mps=2.2 限速未生效: peak={peak_speed:.3f} m/s"
                )
            if not estop_zero_ok:
                raise RuntimeError("急停触发后未观测到连续归零速度")
            if min_cone_dist <= 0.45:
                raise RuntimeError(f"绕桩距转弯标志物过近/碰撞: {min_cone_dist:.3f} m")
            if not dyn_injected or min_dyn_dist <= 0.35:
                raise RuntimeError(f"动态障碍未注入或碰撞: {min_dyn_dist:.3f} m")
            missing_viz = [k for k, v in viz_seen.items() if v == 0]
            if missing_viz:
                raise RuntimeError(f"缺少 RViz2 可视化话题输出: {missing_viz}")
            print(
                f"PASS: 6m x 1m 四桩全自动绕桩+启动暂停+限速+急停+动态避障+8路RViz可视化通过 "
                f"(min_cone={min_cone_dist:.3f}m, min_dyn={min_dyn_dist:.3f}m, "
                f"peak_v={peak_speed:.2f}m/s, cmds={cmd_count})"
            )
        except Exception:
            log.flush()
            log.seek(0)
            print(log.read()[-5000:])
            raise
        finally:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
