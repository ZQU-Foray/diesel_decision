"""在 Ubuntu 安装并 source 本仓后运行：验证实际 ROS 话题链路与 4 通道意图。"""

import os
import signal
import subprocess
import time
import unittest

import rclpy
from diesel_decision.msg import PrototypeDecision, PrototypeWorld
from rclpy.duration import Duration
from rclpy.node import Node


class RosRuntimeSmokeTest(unittest.TestCase):
    def test_runtime(self):
        # 在创建上下文前设置测试域，子进程继承；允许调用者显式覆盖。
        os.environ.setdefault("ROS_DOMAIN_ID", "173")
        rclpy.init()
        node = Node("diesel_decision_runtime_smoke")
        received = []
        publisher = node.create_publisher(
            PrototypeWorld, "/decision/prototype_world", 10
        )
        subscription = node.create_subscription(
            PrototypeDecision, "/decision/prototype_status", received.append, 10
        )
        process = subprocess.Popen(
            ["ros2", "run", "diesel_decision", "diesel_decision_node"],
            start_new_session=True,
        )

        def wait_for(predicate, mode=None):
            received.clear()
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline:
                self.assertIsNone(process.poll(), "decision node exited unexpectedly")
                if mode is not None:
                    message = PrototypeWorld()
                    message.header.stamp = node.get_clock().now().to_msg()
                    message.valid = True
                    message.robot_id = 7
                    message.match_phase = PrototypeWorld.MATCH_PHASE_RUNNING
                    message.robot_life_state = PrototypeWorld.ROBOT_LIFE_ALIVE
                    message.hp_ratio = 1.0
                    message.ammo = 750
                    message.navigation_available = True
                    if mode == "pursue":
                        message.enemy_visible = message.enemy_confirmed = True
                        message.target_valid = True
                        message.target_frame = "map"
                        message.target_x = 3.0
                        message.target_stamp = message.header.stamp
                    elif mode == "retreat":
                        message.hp_ratio = 0.2
                    elif mode == "weak":
                        message.robot_life_state = PrototypeWorld.ROBOT_LIFE_WEAK
                        message.hp_ratio = 0.2
                    elif mode == "stop":
                        message.emergency_stop = True
                    elif mode == "stale":
                        message.header.stamp = (
                            node.get_clock().now() - Duration(seconds=2)
                        ).to_msg()
                    publisher.publish(message)
                rclpy.spin_once(node, timeout_sec=0.03)
                if any(predicate(item) for item in received):
                    return
            self.fail("timed out waiting for prototype status")

        try:
            wait_for(lambda item: item.effective_skill == "Hold")
            wait_for(lambda item: item.skill == "Patrol", "patrol")
            wait_for(
                lambda item: (
                    item.skill == "Pursue"
                    and item.effective_skill == "Pursue"
                    and item.chassis_mode == "SpinVariable"
                ),
                "pursue",
            )
            wait_for(lambda item: item.skill == "Retreat", "retreat")
            wait_for(lambda item: item.skill == "Patrol", "recovered")
            wait_for(
                lambda item: (
                    item.skill == "RecoverWeakness"
                    and item.fire_policy == "HoldFire"
                    and item.aim_policy == "None"
                ),
                "weak",
            )
            wait_for(lambda item: item.skill == "Patrol", "recovered")
            wait_for(
                lambda item: (
                    item.reason == "EmergencyStop"
                    and item.chassis_mode == "Stop"
                    and item.fire_policy == "HoldFire"
                ),
                "stop",
            )
            wait_for(lambda item: item.skill == "Patrol", "recovered")
            # 持续发送过期源数据，不能因为持续接收而被视为新鲜数据。
            wait_for(
                lambda item: (
                    item.effective_skill == "Hold" and item.reason == "StaleWorld"
                ),
                "stale",
            )
            wait_for(lambda item: item.skill == "Patrol", "recovered")
            # 停止发布，接收年龄看门狗也必须生效。
            wait_for(lambda item: item.effective_skill == "Hold")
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
            node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
