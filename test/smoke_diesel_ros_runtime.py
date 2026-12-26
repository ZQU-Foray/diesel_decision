#!/usr/bin/env python3
"""Ubuntu ROS 安装环境中验证导航适配器的模拟话题闭环。"""

import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from diesel_decision.msg import PrototypeDecision, PrototypeWorld
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def main():
    # 固定隔离域并限制为本机，避免模拟速度话题进入实车网络。
    os.environ["ROS_DOMAIN_ID"] = "174"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

    env_nav = os.environ.get("DIESEL_NAV_SOURCE_DIR")
    candidates = [
        Path(env_nav) if env_nav else None,
        Path(__file__).resolve().parents[2] / "diesel_navigation",
        Path.home() / "ZQU-Foray" / "diesel_navigation",
    ]
    nav_root = next((p for p in candidates if p and p.is_dir()), None)
    if nav_root is None:
        raise RuntimeError(
            "未找到 diesel_navigation 源码目录，可设置 DIESEL_NAV_SOURCE_DIR"
        )
    files = [
        nav_root / "config/shared.yaml",
        nav_root / "config/rmul_2027.yaml",
        nav_root / "config/rmul_2027.regions.txt",
    ]
    if any(not path.is_file() for path in files):
        raise RuntimeError("导航 dev 的参数或区域表文件不存在")

    rclpy.init()
    node = Node("diesel_nav_runtime_smoke")
    map_qos = QoSProfile(depth=1)
    map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    map_qos.reliability = ReliabilityPolicy.RELIABLE
    map_pub = node.create_publisher(OccupancyGrid, "map", map_qos)
    odom_pub = node.create_publisher(Odometry, "odom", 10)
    world_pub = node.create_publisher(PrototypeWorld, "/decision/prototype_world", 10)
    velocities = []
    statuses = []
    node.create_subscription(Twist, "cmd_vel", velocities.append, 10)
    node.create_subscription(
        PrototypeDecision, "/decision/prototype_status", statuses.append, 10
    )

    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = 0.1
    grid.info.width = 80
    grid.info.height = 80
    grid.info.origin.position.x = -2.0
    grid.info.origin.position.y = -2.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * (80 * 80)

    command = [
        "ros2",
        "run",
        "diesel_decision",
        "diesel_decision_node",
        "--ros-args",
        "-p",
        "backend:=diesel",
        "-p",
        f"nav_params_file:={files[0]}",
        "-p",
        f"nav_robot_file:={files[1]}",
        "-p",
        f"nav_regions_file:={files[2]}",
    ]
    with tempfile.TemporaryFile(mode="w+t", encoding="utf-8") as log:
        process = subprocess.Popen(
            command,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        stopped = False
        stop_status_seen = False
        motion_seen = False
        zero_after_stop = 0
        deadline = time.monotonic() + 12.0
        try:
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError("决策节点提前退出")
                stamp = node.get_clock().now().to_msg()
                if grid.header.stamp.sec == 0 and grid.header.stamp.nanosec == 0:
                    grid.header.stamp = stamp
                    map_pub.publish(grid)

                odom = Odometry()
                odom.header.stamp = stamp
                odom.header.frame_id = "map"
                odom.pose.pose.position.x = 1.0
                odom.pose.pose.position.y = 1.0
                odom.pose.pose.orientation.w = 1.0
                odom_pub.publish(odom)

                world = PrototypeWorld()
                world.header.stamp = stamp
                world.valid = True
                world.match_phase = PrototypeWorld.MATCH_PHASE_RUNNING
                world.robot_life_state = PrototypeWorld.ROBOT_LIFE_ALIVE
                world.hp_ratio = 0.8
                world.ammo = 20
                world.navigation_available = True
                world.emergency_stop = stopped
                world_pub.publish(world)

                rclpy.spin_once(node, timeout_sec=0.05)
                if not stopped and any(
                    abs(item.linear.x) + abs(item.linear.y) > 0.05
                    for item in velocities
                ):
                    motion_seen = True
                    stopped = True
                    velocities.clear()
                if (
                    stopped
                    and not stop_status_seen
                    and any(item.reason == "EmergencyStop" for item in statuses)
                ):
                    stop_status_seen = True
                    velocities.clear()
                if stop_status_seen:
                    if velocities and all(
                        abs(item.linear.x) + abs(item.linear.y) + abs(item.angular.z)
                        < 1e-9
                        for item in velocities
                    ):
                        zero_after_stop += 1
                        velocities.clear()
                    if zero_after_stop >= 3:
                        print("PASS: 导航输出速度，急停后速度归零")
                        return
            raise RuntimeError(
                f"超时：motion_seen={motion_seen}, zero_after_stop={zero_after_stop}"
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
