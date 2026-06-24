import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    slam_params_file = LaunchConfiguration("slam_params_file")

    serial_port = LaunchConfiguration("serial_port")
    laser_yaw = LaunchConfiguration("laser_yaw")

    sar_bringup_dir = get_package_share_directory("sar_bringup")
    slam_toolbox_dir = get_package_share_directory("slam_toolbox")

    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                sar_bringup_dir,
                "launch",
                "robot.launch.py"
            )
        ),
        launch_arguments={
            "serial_port": serial_port,
            "laser_yaw": laser_yaw,
        }.items()
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                slam_toolbox_dir,
                "launch",
                "online_async_launch.py"
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "slam_params_file": slam_params_file,
        }.items()
    )

    default_slam_params = os.path.join(
        sar_bringup_dir,
        "config",
        "sar_mapper.yaml"
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false"
        ),

        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/ttyUSB0"
        ),

        DeclareLaunchArgument(
            "laser_yaw",
            default_value="3.14159265"
        ),

        DeclareLaunchArgument(
            "slam_params_file",
            default_value=default_slam_params
        ),

        robot_launch,
        slam_launch,
    ])
