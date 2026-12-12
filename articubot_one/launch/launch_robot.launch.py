import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node

def generate_launch_description():
    package_name = 'articubot_one'
    package_share = get_package_share_directory(package_name)
    base_serial_port = LaunchConfiguration('base_serial_port')

    xacro_file = os.path.join(package_share, 'description', 'robot.urdf.xacro')
    robot_description = Command([
        'xacro ', xacro_file, ' use_ros2_control:=true sim_mode:=false base_serial_port:=',
        base_serial_port,
    ])
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
    )

    twist_mux_params = os.path.join(package_share, 'config', 'twist_mux.yaml')
    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        parameters=[twist_mux_params, {'use_stamped': True}],
        remappings=[('/cmd_vel_out', '/diff_cont/cmd_vel')],
    )

    controller_params_file = os.path.join(
        package_share,
        'config',
        'my_controllers_hardware.yaml',
    )
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controller_params_file],
    )

    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_broad',
            'diff_cont',
            '--controller-ros-args=-r /diff_cont/odom:=/odom',
        ],
    )

    delayed_rsp = TimerAction(period=2.0, actions=[rsp])
    start_spawner_after_description = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=rsp,
            on_start=[controller_spawner],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'base_serial_port',
            default_value='/dev/ttyUSB0',
            description='Serial device connected to the robot drive controller',
        ),
        controller_manager,
        delayed_rsp,
        twist_mux,
        start_spawner_after_description,
    ])
