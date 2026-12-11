import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess
from launch.actions import LogInfo, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    package_share = get_package_share_directory('articubot_one')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_keyboard_teleop = LaunchConfiguration('start_keyboard_teleop')
    teleop_speed = LaunchConfiguration('teleop_speed')
    teleop_turn = LaunchConfiguration('teleop_turn')

    slam_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            params_file,
            {
                'use_lifecycle_manager': False,
                'use_sim_time': use_sim_time,
            },
        ],
    )

    configure_slam = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ),
    )

    activate_slam = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                LogInfo(msg='SLAM configured; activating mapping.'),
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(slam_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ),
                ),
            ],
        ),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(package_share, 'config', 'map.rviz')],
        output='screen',
    )

    keyboard_teleop = ExecuteProcess(
        cmd=[
            'gnome-terminal',
            '--wait',
            '--',
            'ros2',
            'run',
            'teleop_twist_keyboard',
            'teleop_twist_keyboard',
            '--ros-args',
            '-p', 'stamped:=true',
            '-p', 'frame_id:=base_link',
            '-p', ['speed:=', teleop_speed],
            '-p', ['turn:=', teleop_turn],
        ],
        output='screen',
        condition=IfCondition(start_keyboard_teleop),
    )

    start_desktop_tools = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_node,
            start_state='activating',
            goal_state='active',
            entities=[
                LogInfo(msg='SLAM active; starting RViz and keyboard teleop.'),
                rviz,
                keyboard_teleop,
            ],
        ),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock; keep false for the physical robot',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                package_share,
                'config',
                'mapper_params_online_async.yaml',
            ),
            description='Parameters file for SLAM Toolbox',
        ),
        DeclareLaunchArgument(
            'start_keyboard_teleop',
            default_value='true',
            description='Open keyboard teleop in a GNOME Terminal after SLAM activates',
        ),
        DeclareLaunchArgument(
            'teleop_speed',
            default_value='0.15',
            description='Maximum keyboard teleop linear speed in metres per second',
        ),
        DeclareLaunchArgument(
            'teleop_turn',
            default_value='0.5',
            description='Maximum keyboard teleop angular speed in radians per second',
        ),
        slam_node,
        activate_slam,
        start_desktop_tools,
        configure_slam,
    ])
