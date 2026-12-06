#!/usr/bin/env python3
"""发布循环演示状态，只有模拟输入；不是实际裁判系统数据源。"""

import time

import rclpy
from diesel_decision.msg import PrototypeWorld
from rclpy.node import Node


class MockWorld(Node):
    def __init__(self):
        super().__init__("diesel_mock_world")
        self.publisher = self.create_publisher(
            PrototypeWorld, "/decision/prototype_world", 10
        )
        self.started = time.monotonic()
        self.timer = self.create_timer(0.05, self.publish_world)

    def publish_world(self):
        # 每 24 秒依次演示巡逻、追击、撤退、回满、虚弱解封、零弹量与急停。
        elapsed = (time.monotonic() - self.started) % 24
        now_stamp = self.get_clock().now().to_msg()
        message = PrototypeWorld()
        message.header.stamp = now_stamp
        message.header.frame_id = "map"
        message.valid = True
        message.robot_id = 7
        message.match_phase = PrototypeWorld.MATCH_PHASE_RUNNING
        message.robot_life_state = (
            PrototypeWorld.ROBOT_LIFE_WEAK
            if 12 <= elapsed < 15
            else PrototypeWorld.ROBOT_LIFE_ALIVE
        )
        if 6 <= elapsed < 9:
            message.hp_ratio = 0.2
        elif 9 <= elapsed < 11:
            message.hp_ratio = 0.6
        elif 11 <= elapsed < 12:
            message.hp_ratio = 1.0
        else:
            message.hp_ratio = 1.0
        message.ammo = 0 if 16 <= elapsed < 19 else 750
        message.navigation_available = True
        message.shooter_power_on = (
            message.robot_life_state == PrototypeWorld.ROBOT_LIFE_ALIVE
        )
        message.chassis_power_on = True
        message.enemy_visible = message.enemy_confirmed = 3 <= elapsed < 6
        message.target_valid = message.enemy_visible
        message.target_stamp = now_stamp
        message.target_frame = "map"
        message.target_x = 3.0
        message.target_y = 2.0
        message.emergency_stop = 21 <= elapsed < 24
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
