import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_dir = os.path.join(
        get_package_share_directory('articubot_one'),
        'launch',
    )
    base_serial_port = LaunchConfiguration('base_serial_port')
    lidar_serial_port = LaunchConfiguration('lidar_serial_port')

    robot_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'launch_robot.launch.py')
        ),
        launch_arguments={
            'base_serial_port': base_serial_port,
        }.items(),
    )

    lidar_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'rplidar.launch.py')
        ),
        launch_arguments={
            'serial_port': lidar_serial_port,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'base_serial_port',
            description='Serial device connected to the robot drive controller',
        ),
        DeclareLaunchArgument(
            'lidar_serial_port',
            description='Serial device connected to the RPLIDAR A1M8',
        ),
        robot_bringup,
        lidar_bringup,
    ])
