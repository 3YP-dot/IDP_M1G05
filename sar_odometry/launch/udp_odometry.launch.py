from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(get_package_share_directory("sar_odometry"))
    params_file = package_share / "config" / "odometry.yaml"

    return LaunchDescription(
        [
            Node(
                package="sar_odometry",
                executable="udp_odometry_node",
                name="udp_odometry_node",
                output="screen",
                parameters=[str(params_file)],
            )
        ]
    )
