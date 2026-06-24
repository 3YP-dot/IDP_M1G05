import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("sar_slam_toolbox")

    slam_params_file = os.path.join(
        package_share,
        "config",
        "sar_mapper.yaml",
    )

    slam_launch_file = os.path.join(
        get_package_share_directory("slam_toolbox"),
        "launch",
        "online_async_launch.py",
    )

    # Temporary values assume the LiDAR is at the robot centre.
    # Change x, y, z later to the real LiDAR mounting position.
    base_to_laser = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_link_to_laser",
        output="screen",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.0",
            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", "0.0",
            "--frame-id", "base_link",
            "--child-frame-id", "laser",
        ],
    )

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch_file),
        launch_arguments={
            "slam_params_file": slam_params_file,
            "use_sim_time": "false",
        }.items(),
    )

    return LaunchDescription([
        base_to_laser,
        slam_toolbox,
    ])
