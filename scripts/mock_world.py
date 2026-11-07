#!/usr/bin/env python3
"""发布循环演示状态，只有模拟输入；不是实际裁判系统数据源。"""

import time

import rclpy
from foray_decision.msg import PrototypeWorld
from rclpy.node import Node


class MockWorld(Node):
    def __init__(self):
        super().__init__("foray_mock_world")
        self.publisher = self.create_publisher(
            PrototypeWorld, "/decision/prototype_world", 10
        )
        self.started = time.monotonic()
        self.timer = self.create_timer(0.05, self.publish_world)

    def publish_world(self):
        # 每 20 秒依次演示巡逻、追击、撤退、恢复、补给和急停。
        elapsed = (time.monotonic() - self.started) % 20
        message = PrototypeWorld()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.valid = True
        message.match_phase = PrototypeWorld.MATCH_PHASE_RUNNING
        message.robot_life_state = PrototypeWorld.ROBOT_LIFE_ALIVE
        message.hp_ratio = (
            0.2 if 6 <= elapsed < 9 else (0.4 if 9 <= elapsed < 11 else 0.8)
        )
        message.ammo = 0 if 12 <= elapsed < 15 else 20
        message.navigation_available = True
        message.supply_available = True
        message.supply_complete = 15 <= elapsed < 17
        message.enemy_visible = message.enemy_confirmed = 3 <= elapsed < 6
        message.target_valid = message.enemy_visible
        message.target_stamp = message.header.stamp
        message.target_frame = "map"
        message.target_x = 3.0
        message.target_y = 2.0
        message.emergency_stop = 18 <= elapsed < 20
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = MockWorld()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
