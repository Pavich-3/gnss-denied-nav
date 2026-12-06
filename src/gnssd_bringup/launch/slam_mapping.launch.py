"""
Коригувальний шар у режимі картографування: slam_toolbox async_slam_toolbox_node.

Запускається (і зупиняється) вузлом керування картою (map_manager_node) як дочірній
процес, а не вручну. Конфіг: config/slam_toolbox.yaml.

Без аргументів починається нова карта. З
  map_file:=<тека карт>/<name>     (без розширення; читаються .posegraph/.data)
  x:= y:= yaw:=                    поза робота у фреймі map
збережений граф поз завантажується, і картографування продовжується на ньому від цієї
пози (START_AT_GIVEN_POSE).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def mapping_node(context):
    config = os.path.join(get_package_share_directory('gnssd_bringup'),
                          'config', 'slam_toolbox.yaml')
    overrides = {'use_sim_time': True}
    map_file = LaunchConfiguration('map_file').perform(context)
    if map_file:
        overrides['map_file_name'] = map_file
        overrides['map_start_pose'] = [float(LaunchConfiguration(name).perform(context))
                                       for name in ('x', 'y', 'yaw')]
    return [Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[config, overrides],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_file', default_value='',
                              description='saved map to continue (empty = new map)'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=mapping_node),
    ])
