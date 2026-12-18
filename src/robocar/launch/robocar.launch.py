from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution


def generate_launch_description():
    launch_group = LaunchConfiguration("launch_group")
    nodes = []

    nodes.append(
        Node(
            package="robocar",
            executable="robocar",
            parameters=["src/robocar/config/robocar.yaml",
                        {"launch_group": launch_group}]
        )
    )

    nodes.append(
        Node(
            package="robocar_detector",
            prefix=['/venv/bin/python3'],
            executable="robocar_detector",
            condition=IfCondition(
                EqualsSubstitution(launch_group, "default")
            )
        )
    )

    nodes.append(
        Node(
            package="robocar_ai",
            prefix=['/venv/bin/python3'],
            executable="robocar_ai",
            condition=IfCondition(
                EqualsSubstitution(launch_group, "ai")
            )
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "launch_group",
            default_value="sim"
        ),
        *nodes
    ])
