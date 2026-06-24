import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    esp32_ip = LaunchConfiguration("esp32_ip")

    sar_cmd_bridge_dir = get_package_share_directory(
        "sar_cmd_bridge"
    )

    config_file = os.path.join(
        sar_cmd_bridge_dir,
        "config",
        "cmd_vel_bridge.yaml"
    )

    bridge_node = Node(
        package="sar_cmd_bridge",
        executable="cmd_vel_udp_bridge",
        name="cmd_vel_udp_bridge",
        output="screen",
        parameters=[
            config_file,
            {
                "esp32_ip": esp32_ip,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "esp32_ip",
            default_value="10.221.48.100"
        ),

        bridge_node,
    ])
