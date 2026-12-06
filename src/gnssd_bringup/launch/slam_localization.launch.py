"""
Коригувальний шар у режимі локалізації на збереженій карті: localization_slam_toolbox_node.

Запускається (і зупиняється) вузлом керування картою (map_manager_node) як дочірній процес з
  map_file:=<тека карт>/<name>     (без розширення; читаються .posegraph/.data)
  x:= y:= yaw:=                    початкова поза робота у фреймі map
Конфіг: config/slam_toolbox_localization.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def localization_node(context):
    config = os.path.join(get_package_share_directory('gnssd_bringup'),
                          'config', 'slam_toolbox_localization.yaml')
    start_pose = [float(LaunchConfiguration(name).perform(context)) for name in ('x', 'y', 'yaw')]
    return [Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[config, {
            'use_sim_time': True,
            'map_file_name': LaunchConfiguration('map_file').perform(context),
            'map_start_pose': start_pose,
        }],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_file', description='saved map without extension'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=localization_node),
    ])
