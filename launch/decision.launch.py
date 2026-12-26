"""启动原型决策节点，支持选择赛场战术包与可选模拟状态输入，不连接真实机器人。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription

VALID_PROFILES = (
    "default",
    "balanced",
    "aggressive",
    "no_tunnel",
    "assessment_slalom",
    "assessment_field_demo",
)


def _build_nodes(context):
    share = get_package_share_directory("diesel_decision")
    profile = LaunchConfiguration("profile").perform(context)
    if profile not in VALID_PROFILES:
        raise ValueError(
            f"unsupported profile '{profile}', expected one of {VALID_PROFILES}"
        )

    param_files = [os.path.join(share, "config", "decision.yaml")]
    if profile != "default":
        param_files.append(os.path.join(share, "config", "profiles", f"{profile}.yaml"))

    return [
        Node(
            package="diesel_decision",
            executable="diesel_decision_node",
            output="screen",
            parameters=param_files,
        ),
        Node(
            package="diesel_decision",
            executable="diesel_mock_world",
            output="screen",
            condition=IfCondition(LaunchConfiguration("mock_inputs")),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("mock_inputs", default_value="false"),
            DeclareLaunchArgument(
                "profile",
                default_value="default",
                description="Tactical YAML profile: default, balanced, aggressive, no_tunnel",
            ),
            OpaqueFunction(function=_build_nodes),
        ]
    )
