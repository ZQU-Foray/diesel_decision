#!/usr/bin/env python3
"""2027.1.6 完整形态考核离线 ROS 2 仿真演练台（零真车硬件直出 RViz2 四要素录屏）。

支持三种场景：
- slalom：官方必做项 1（6 m x 1 m 四桩全自动绕桩），生成 12 m x 8 m 静态地图、
  4 个半径 0.15 m 转弯标志物及可选中途动态障碍；
- field：官方选做项 3（RMUL 2027 比赛场地综合展示），加载 diesel_navigation 官方
  rmul_2027.pgm 地图并投放周期移动动态障碍；
- tunnel：官方选做项 5（250 mm 隧道连续往返 3 次），加载 rmul_2027.pgm 并从红方隧道
  西入口 (2.40, 7.46) 出发。

节点订阅 /cmd_vel 做 50 Hz 全向运动学积分，发布 /map、/odom、map->odom->base_footprint TF
及 /decision/dynamic_obstacles_circles，配合 rviz2 -d config/rviz/sentry_nav_assessment.rviz
可脱离真车完整展示定位、避障、路径规划与自主移动。
"""

import argparse
import math
import os
from pathlib import Path

import rclpy
from diesel_decision.msg import PrototypeDecision
from geometry_msgs.msg import Pose, PoseArray, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster

# 官方必做项 1（横向 6 m、纵向 1 m 六点布局，偏移原点留足外侧绕桩余量）
SLALOM_START = (2.5, 1.5)
SLALOM_FINISH = (8.5, 6.5)
SLALOM_CONES = [
    (8.5, 2.5),
    (2.5, 3.5),
    (8.5, 4.5),
    (2.5, 5.5),
]
SLALOM_CONE_RADIUS_M = 0.15
# 2027 哨兵车体半宽 0.2965 m + 桩半径 0.15 m = 0.4465 m
SLALOM_SAFE_CLEARANCE_M = 0.45


def find_nav_root(explicit_nav_dir: str = "") -> Path:
    env_nav = os.environ.get("DIESEL_NAV_SOURCE_DIR")
    candidates = [
        Path(explicit_nav_dir) if explicit_nav_dir else None,
        Path(env_nav) if env_nav else None,
        Path(__file__).resolve().parents[2] / "diesel_navigation",
        Path.cwd() / "diesel_navigation",
        Path.cwd().parent / "diesel_navigation",
        Path.home() / "ZQU-Foray" / "diesel_navigation",
    ]
    found = next((p for p in candidates if p and p.is_dir()), None)
    if found is None:
        raise RuntimeError(
            "未找到 diesel_navigation 目录，请通过 --nav-dir 或环境变量 DIESEL_NAV_SOURCE_DIR 指定"
        )
    return found


def build_slalom_grid() -> OccupancyGrid:
    """构建 12 m x 8 m @ 0.05 m（240 x 160）考核绕桩静态地图。"""
    width = 240
    height = 160
    res = 0.05
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = res
    grid.info.width = width
    grid.info.height = height
    grid.info.origin.position.x = 0.0
    grid.info.origin.position.y = 0.0
    grid.info.origin.orientation.w = 1.0

    data = [0] * (width * height)
    for iy in range(height):
        wy = (iy + 0.5) * res
        row_offset = iy * width
        for ix in range(width):
            if ix == 0 or iy == 0 or ix == width - 1 or iy == height - 1:
                data[row_offset + ix] = 100
                continue
            wx = (ix + 0.5) * res
            for cx, cy in SLALOM_CONES:
                if math.hypot(wx - cx, wy - cy) <= SLALOM_CONE_RADIUS_M:
                    data[row_offset + ix] = 100
                    break
    grid.data = data
    return grid


def load_pgm_grid(yaml_path: Path) -> OccupancyGrid:
    """纯标准库加载 ROS 标准 PGM(P5) + YAML 地图，零外部依赖。"""
    meta = {}
    for raw in yaml_path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        key, val = line.split(":", 1)
        meta[key.strip()] = val.strip()

    image_path = yaml_path.parent / meta["image"]
    res = float(meta["resolution"])
    origin_str = meta["origin"].strip("[] ")
    origin = [float(x.strip()) for x in origin_str.split(",")]
    occ_thresh = float(meta.get("occupied_thresh", "0.65"))
    free_thresh = float(meta.get("free_thresh", "0.196"))
    negate = int(meta.get("negate", "0"))

    blob = image_path.read_bytes()
    idx = 0

    def next_token() -> bytes:
        nonlocal idx
        n = len(blob)
        while idx < n:
            if blob[idx] in b" \t\r\n":
                idx += 1
            elif blob[idx : idx + 1] == b"#":
                while idx < n and blob[idx : idx + 1] != b"\n":
                    idx += 1
            else:
                break
        start = idx
        while idx < n and blob[idx] not in b" \t\r\n":
            idx += 1
        return blob[start:idx]

    magic = next_token()
    if magic != b"P5":
        raise RuntimeError(f"仅支持 P5 二进制 PGM 地图，实际为 {magic!r}")
    width = int(next_token())
    height = int(next_token())
    maxval = int(next_token())
    # P5 头后跟单个空白分隔符。
    idx += 1
    pixels = blob[idx : idx + width * height]
    if len(pixels) != width * height:
        raise RuntimeError("PGM 像素长度与宽高不匹配")

    # ROS map_server 约定：PGM 顶部行对应地图最大 Y，需垂直翻转至栅格行序。
    data = [0] * (width * height)
    for row in range(height):
        src_row = (height - 1 - row) * width
        dst_row = row * width
        for col in range(width):
            pix = pixels[src_row + col]
            occ = (pix / maxval) if negate else ((maxval - pix) / maxval)
            if occ > occ_thresh:
                val = 100
            elif occ < free_thresh:
                val = 0
            else:
                val = -1
            data[dst_row + col] = val

    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = res
    grid.info.width = width
    grid.info.height = height
    grid.info.origin.position.x = origin[0]
    grid.info.origin.position.y = origin[1]
    grid.info.origin.orientation.w = 1.0
    grid.data = data
    return grid


class AssessmentSimHarness(Node):
    """50 Hz 全向底盘运动学 + 地图/TF/动态障碍仿真演示节点。"""

    def __init__(self, args: argparse.Namespace):
        super().__init__("diesel_assessment_sim")
        self._scenario = args.scenario
        self._cmd_vel_frame = args.cmd_vel_frame
        self._inject_dynamic = args.inject_dynamic

        if self._scenario == "slalom":
            self._grid = build_slalom_grid()
            self._x, self._y = SLALOM_START
        elif self._scenario == "tunnel":
            nav_root = find_nav_root(args.nav_dir)
            self._grid = load_pgm_grid(nav_root / "maps/rmul_2027/rmul_2027.yaml")
            # RMUL 2027 红方 820 mm x 250 mm 隧道西入口（实图净空 0.459 m）。
            self._x, self._y = (2.40, 7.46)
        else:
            nav_root = find_nav_root(args.nav_dir)
            self._grid = load_pgm_grid(nav_root / "maps/rmul_2027/rmul_2027.yaml")
            self._x, self._y = (1.25, 6.75)

        self._yaw = args.initial_yaw
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._last_phase = "Idle"
        self._last_wp = 0
        self._start_t = self.get_clock().now()
        self._travelled_m = 0.0
        self._min_cone_dist = float("inf")
        self._completed_logged = False
        self._tick_count = 0

        map_qos = QoSProfile(depth=1)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        self._map_pub = self.create_publisher(OccupancyGrid, "map", map_qos)
        self._odom_pub = self.create_publisher(Odometry, "odom", 10)
        self._obs_pub = self.create_publisher(
            PoseArray, "/decision/dynamic_obstacles_circles", 10
        )
        self._tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(
            PrototypeDecision, "/decision/prototype_status", self._on_status, 10
        )

        self._grid.header.stamp = self.get_clock().now().to_msg()
        self._map_pub.publish(self._grid)
        self._timer = self.create_timer(0.02, self._step)
        self.get_logger().info(
            f"考核仿真台已启动：scenario={self._scenario} "
            f"start=({self._x:.2f}, {self._y:.2f}, yaw={self._yaw:.2f}) "
            f"cmd_vel_frame={self._cmd_vel_frame} inject_dynamic={self._inject_dynamic}"
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._vx = msg.linear.x
        self._vy = msg.linear.y
        self._wz = msg.angular.z

    def _on_status(self, msg: PrototypeDecision) -> None:
        self._last_phase = msg.phase
        self._last_wp = msg.patrol_index
        if msg.phase == "Succeeded" and not self._completed_logged:
            self._completed_logged = True
            elapsed = (self.get_clock().now() - self._start_t).nanoseconds / 1e9
            self.get_logger().info(
                f"考核终点到达！总用时={elapsed:.2f}s，里程={self._travelled_m:.2f}m，"
                f"最小离桩距={self._min_cone_dist:.3f}m"
            )

    def _step(self) -> None:
        dt = 0.02
        self._tick_count += 1
        now_msg = self.get_clock().now().to_msg()

        if self._cmd_vel_frame == "base_footprint":
            c = math.cos(self._yaw)
            s = math.sin(self._yaw)
            vx_map = self._vx * c - self._vy * s
            vy_map = self._vx * s + self._vy * c
        else:
            vx_map = self._vx
            vy_map = self._vy

        dx = vx_map * dt
        dy = vy_map * dt
        self._x += dx
        self._y += dy
        self._yaw += self._wz * dt
        self._travelled_m += math.hypot(dx, dy)

        if self._scenario == "slalom":
            for cx, cy in SLALOM_CONES:
                self._min_cone_dist = min(
                    self._min_cone_dist, math.hypot(self._x - cx, self._y - cy)
                )

        # 发布 /odom（map 系）与 map -> odom -> base_footprint TF。
        qz = math.sin(self._yaw * 0.5)
        qw = math.cos(self._yaw * 0.5)

        odom = Odometry()
        odom.header.stamp = now_msg
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_footprint"
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self._vx
        odom.twist.twist.linear.y = self._vy
        odom.twist.twist.angular.z = self._wz
        self._odom_pub.publish(odom)

        tf_map_odom = TransformStamped()
        tf_map_odom.header.stamp = now_msg
        tf_map_odom.header.frame_id = "map"
        tf_map_odom.child_frame_id = "odom"
        tf_map_odom.transform.rotation.w = 1.0

        tf_odom_base = TransformStamped()
        tf_odom_base.header.stamp = now_msg
        tf_odom_base.header.frame_id = "odom"
        tf_odom_base.child_frame_id = "base_footprint"
        tf_odom_base.transform.translation.x = self._x
        tf_odom_base.transform.translation.y = self._y
        tf_odom_base.transform.rotation.z = qz
        tf_odom_base.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform([tf_map_odom, tf_odom_base])

        # 每 5 拍（10 Hz）发布动态障碍演示：slalom 在第 2 段投放临时障碍，field 投放往返移动障碍。
        if self._inject_dynamic and self._tick_count % 5 == 0:
            obs_msg = PoseArray()
            obs_msg.header.stamp = now_msg
            obs_msg.header.frame_id = "map"
            elapsed = (self.get_clock().now() - self._start_t).nanoseconds / 1e9
            if self._scenario == "slalom":
                if 3 <= self._last_wp <= 6:
                    p = Pose()
                    p.position.x = 5.5
                    p.position.y = 3.0
                    p.position.z = 0.25
                    obs_msg.poses.append(p)
            else:
                p = Pose()
                p.position.x = 6.0 + 1.2 * math.sin(elapsed * 0.6)
                p.position.y = 4.0 + 0.8 * math.cos(elapsed * 0.6)
                p.position.z = 0.28
                obs_msg.poses.append(p)
            self._obs_pub.publish(obs_msg)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="2027.1.6 考核导航离线仿真演示台")
    parser.add_argument(
        "--scenario",
        choices=["slalom", "field", "tunnel"],
        default="slalom",
        help="slalom: 6m x 1m 四桩绕桩；field: RMUL 2027 比赛场地避障；tunnel: 250mm 隧道往返 3 次",
    )
    parser.add_argument(
        "--nav-dir",
        default="",
        help="diesel_navigation 源码根目录（加载 field/tunnel 实图时优先使用）",
    )
    parser.add_argument(
        "--cmd-vel-frame",
        choices=["base_footprint", "map"],
        default="base_footprint",
        help="与 diesel_decision_node 的 cmd_vel_frame 参数保持一致",
    )
    parser.add_argument(
        "--initial-yaw",
        type=float,
        default=0.0,
        help="机器人初始朝向（弧度），可用于验证车体系速度旋转",
    )
    parser.add_argument(
        "--inject-dynamic",
        action="store_true",
        help="开启中途动态障碍投放，演示实时避障与重规划",
    )
    # ros2 launch 会自动附加 --ros-args 等参数，必须用 parse_known_args 忽略。
    args, _ = parser.parse_known_args()
    return args


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = AssessmentSimHarness(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
