from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='py_actions',
            executable='reach_goal_client',
            name='reach_goal_client',
            output='screen',
        ),
        Node(
            package='py_actions',
            executable='reach_goal_server',
            name='reach_goal_server',
            output='screen',
        ),
    ])