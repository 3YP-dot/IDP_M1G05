import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_directory = get_package_share_directory(
        "roboflow_vision"
    )

    parameter_file = os.path.join(
        package_directory,
        "config",
        "roboflow.yaml",
    )

    return LaunchDescription([
        Node(
            package="roboflow_vision",
            executable="live_detector",
            name="roboflow_detector",
            output="screen",
            parameters=[parameter_file],
        )
    ])
