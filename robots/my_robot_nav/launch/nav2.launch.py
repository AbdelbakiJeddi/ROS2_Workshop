import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav2_params = PathJoinSubstitution(
        [FindPackageShare('my_robot_nav'), 'config', 'nav2_params.yaml'])

    urdf_path = PathJoinSubstitution(
        [FindPackageShare('my_robot_description'), 'urdf', 'my_robot.urdf'])

    rviz_config = PathJoinSubstitution(
        [FindPackageShare('my_robot_description'), 'config', 'urdf.rviz'])

    map_yaml = PathJoinSubstitution(
        [FindPackageShare('my_robot_nav'), 'map', 'map.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),

        # --- Robot Description ---
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': PathJoinSubstitution([urdf_path])
            }]
        ),

        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen'
        ),

        # --- Map Server ---
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'yaml_filename': PathJoinSubstitution([map_yaml]),
                'topic_name': 'map',
                'frame_id': 'map'
            }]
        ),

        # --- AMCL (localization) ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare('nav2_amcl'), 'launch', 'localization_launch.py'])
            ),
            launch_arguments={
                'params_file': PathJoinSubstitution([nav2_params]),
                'use_remappings': 'false',
            }.items()
        ),

        # --- Navigation (controllers, planner, behaviors, bt_navigator) ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])
            ),
            launch_arguments={
                'params_file': PathJoinSubstitution([nav2_params]),
                'autostart': 'true',
                'use_remappings': 'false',
            }.items()
        ),

        # --- RViz ---
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', PathJoinSubstitution([rviz_config])],
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_rviz'))
        ),
    ])