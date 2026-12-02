import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('nav2_collision_monitor_editor')
    return LaunchDescription([
        DeclareLaunchArgument('run_monitor', default_value='false'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        DeclareLaunchArgument('publish_demo_velocity', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            share, 'config', 'examples', 'differential.yaml')),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'demo_odom', '--child-frame-id', 'demo_base'],
             output='screen'),
        Node(package='nav2_collision_monitor_editor', executable='demo_environment',
             parameters=[{'publish_demo_velocity': ParameterValue(
                 LaunchConfiguration('publish_demo_velocity'), value_type=bool)}],
             output='screen'),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', namespace='collision_editor_demo',
             parameters=[LaunchConfiguration('params_file')],
             condition=IfCondition(LaunchConfiguration('run_monitor')), output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='demo_collision_lifecycle_manager', namespace='collision_editor_demo',
             parameters=[{'autostart': True, 'node_names': ['collision_monitor']}],
             condition=IfCondition(LaunchConfiguration('run_monitor')), output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=[
            '-d', os.path.join(share, 'config', 'collision_monitor_demo.rviz')],
             condition=IfCondition(LaunchConfiguration('start_rviz')), output='screen'),
    ])
