import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    map_file = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")

    serial_port = LaunchConfiguration("serial_port")
    laser_yaw = LaunchConfiguration("laser_yaw")

    sar_bringup_dir = get_package_share_directory("sar_bringup")
    nav2_dir = get_package_share_directory("nav2_bringup")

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

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                nav2_dir,
                "launch",
                "bringup_launch.py"
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "map": map_file,
            "params_file": params_file,
            "autostart": "true",
        }.items()
    )

    default_params_file = os.path.join(
        sar_bringup_dir,
        "config",
        "sar_nav2_params.yaml"
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false"
        ),

        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/rplidar"
        ),

        DeclareLaunchArgument(
            "laser_yaw",
            default_value="3.14159265"
        ),

        DeclareLaunchArgument(
            "map",
            default_value="/home/robin/robot_pi_ws/maps/sar_map.yaml"
        ),

        DeclareLaunchArgument(
            "params_file",
            default_value=default_params_file
        ),

        robot_launch,
        nav2_launch,
    ])
