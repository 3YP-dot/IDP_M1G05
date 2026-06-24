import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    serial_port = LaunchConfiguration("serial_port")
    serial_baudrate = LaunchConfiguration("serial_baudrate")

    laser_x = LaunchConfiguration("laser_x")
    laser_y = LaunchConfiguration("laser_y")
    laser_z = LaunchConfiguration("laser_z")
    laser_yaw = LaunchConfiguration("laser_yaw")

    sar_odom_dir = get_package_share_directory("sar_odometry")
    sllidar_dir = get_package_share_directory("sllidar_ros2")

    odom_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                sar_odom_dir,
                "launch",
                "udp_odometry.launch.py"
            )
        )
    )

    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                sllidar_dir,
                "launch",
                "sllidar_s1_launch.py"
            )
        ),
        launch_arguments={
            "serial_port": serial_port,
            "serial_baudrate": serial_baudrate,
            "frame_id": "laser",
            "inverted": "false",
            "angle_compensate": "true",
        }.items()
    )

    base_to_laser_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_link_to_laser",
        output="screen",
        arguments=[
            "--x", laser_x,
            "--y", laser_y,
            "--z", laser_z,
            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", laser_yaw,
            "--frame-id", "base_link",
            "--child-frame-id", "laser",
        ],
    )

    base_link_to_base_footprint_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_link_to_base_footprint",
        output="screen",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.0",
            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", "0.0",
            "--frame-id", "base_link",
            "--child-frame-id", "base_footprint",
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/ttyUSB0"
        ),

        DeclareLaunchArgument(
            "serial_baudrate",
            default_value="256000"
        ),

        DeclareLaunchArgument(
            "laser_x",
            default_value="0.0"
        ),

        DeclareLaunchArgument(
            "laser_y",
            default_value="0.0"
        ),

        DeclareLaunchArgument(
            "laser_z",
            default_value="0.0"
        ),

        DeclareLaunchArgument(
            "laser_yaw",
            default_value="3.14159265"
        ),

        odom_launch,
        lidar_launch,
        base_to_laser_tf,
        base_link_to_base_footprint_tf,
    ])
