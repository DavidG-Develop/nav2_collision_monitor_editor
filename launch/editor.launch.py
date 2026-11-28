import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('nav2_collision_monitor_editor')
    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(
                share, 'config', 'collision_monitor_editor.rviz')),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', LaunchConfiguration('rviz_config')], output='screen'),
    ])
