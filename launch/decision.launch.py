"""启动原型决策节点，可选模拟状态输入，不连接真实机器人。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription


def generate_launch_description():
    share = get_package_share_directory("diesel_decision")
    return LaunchDescription(
        [
            DeclareLaunchArgument("mock_inputs", default_value="false"),
            Node(
                package="diesel_decision",
                executable="diesel_decision_node",
                output="screen",
                parameters=[os.path.join(share, "config", "decision.yaml")],
            ),
            Node(
                package="diesel_decision",
                executable="diesel_mock_world",
                output="screen",
                condition=IfCondition(LaunchConfiguration("mock_inputs")),
            ),
        ]
    )
