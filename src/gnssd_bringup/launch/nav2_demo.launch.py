"""
Nav2 як зовнішній споживач системи локалізації (NFR-9).

Запускає в одному записаному запуску:
  sim.launch.py      систему і стенд; система в режимі локалізації на збереженій карті,
                     без водія маршруту (Nav2 керує через /cmd_vel)
  record.launch.py   rosbag2 + run_info.yaml тощо (сценарій nav2_<world>)
  navigation_launch.py з nav2_bringup (config/nav2_params.yaml), без amcl і map_server
  rviz2              rviz/nav2_<world>.rviz, заголовок вікна gnssd_nav2_rviz (для знімків)
  nav2_goal_sender_node (стенд)  надсилає цілі з config/nav2_goals_<world>.yaml по черзі
                     і пише docs/nav2_demo/goals_<world>.yaml та знімки RViz; після нього
                     зупиняється все.

Як і run.launch.py, не стартує з незакоміченими змінами (allow_dirty:=true скасовує це).

Використання:
  ros2 launch gnssd_bringup nav2_demo.launch.py world:=room
  ros2 launch gnssd_bringup nav2_demo.launch.py world:=warehouse
"""

import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_MAP = {'room': 'final_room_s1', 'warehouse': 'final_wh_s1'}  # збережені на кроці 7
NAV2_START_DELAY = 15.0   # с (реальний час): slam_toolbox завантажив карту і публікує map -> odom


def repository_root():
    """Повернути корінь git-репозиторію цього launch-файлу."""
    launch_dir = os.path.dirname(os.path.realpath(__file__))
    result = subprocess.run(['git', 'rev-parse', '--show-toplevel'], cwd=launch_dir,
                            capture_output=True, text=True)
    return result.stdout.strip() if result.returncode == 0 else os.getcwd()


def uncommitted_changes(repo_dir):
    """Повернути незакомічені зміни репозиторію (git status)."""
    result = subprocess.run(['git', 'status', '--porcelain'], cwd=repo_dir,
                            capture_output=True, text=True)
    return result.stdout.strip()


def launch_setup(context):
    world = LaunchConfiguration('world').perform(context)
    seed = LaunchConfiguration('seed').perform(context)
    slam_map = LaunchConfiguration('map').perform(context) or DEFAULT_MAP[world]
    allow_dirty = LaunchConfiguration('allow_dirty').perform(context).lower() == 'true'
    repo = repository_root()

    changes = uncommitted_changes(repo)
    if changes and not allow_dirty:
        get_logger('nav2_demo.launch').error(
            'The repository has uncommitted changes; refusing to record a run that '
            'cannot be traced to a commit. Commit first, or pass allow_dirty:=true.\n' + changes)
        return [Shutdown(reason='uncommitted changes')]

    bringup = get_package_share_directory('gnssd_bringup')
    nav2 = get_package_share_directory('nav2_bringup')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'sim.launch.py')),
        launch_arguments={'world': world, 'seed': seed, 'gui': 'false', 'rviz': 'false',
                          'drive': 'false', 'slam_mode': 'localization',
                          'slam_map': slam_map}.items())
    recording = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'record.launch.py')),
        launch_arguments={'scenario': f'nav2_{world}', 'seed': seed, 'world': world,
                          'out_dir': LaunchConfiguration('out_dir').perform(context)
                          or os.path.join(repo, 'bags'),
                          'allow_dirty': str(allow_dirty).lower()}.items())
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': 'true', 'autostart': 'true',
                          'params_file': os.path.join(bringup, 'config', 'nav2_params.yaml')
                          }.items())
    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(bringup, 'rviz', f'nav2_{world}.rviz'),
                           '-t', 'gnssd_nav2_rviz'],
                parameters=[{'use_sim_time': True}])
    out_dir = LaunchConfiguration('results_dir').perform(context) or \
        os.path.join(repo, 'docs', 'nav2_demo')
    goal_sender = Node(
        package='gnssd_tools', executable='nav2_goal_sender_node', output='screen',
        parameters=[os.path.join(bringup, 'config', f'nav2_goals_{world}.yaml'),
                    {'use_sim_time': True,
                     'output_file': os.path.join(out_dir, f'goals_{world}.yaml'),
                     'screenshot_prefix': os.path.join(out_dir, f'rviz_{world}')}])
    stop = RegisterEventHandler(OnProcessExit(target_action=goal_sender, on_exit=[
        LogInfo(msg='All goals done, shutting the demonstration down'),
        Shutdown(reason='goals done')]))

    return [simulation, recording,
            TimerAction(period=NAV2_START_DELAY, actions=[navigation, rviz, goal_sender]),
            stop]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='room', description='room or warehouse'),
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('map', default_value='',
                              description='saved map (default: final_room_s1 / final_wh_s1)'),
        DeclareLaunchArgument('allow_dirty', default_value='false'),
        DeclareLaunchArgument('out_dir', default_value='',
                              description='bags folder (default: bags/)'),
        DeclareLaunchArgument('results_dir', default_value='',
                              description='goal table + screenshots (default: docs/nav2_demo/)'),
        OpaqueFunction(function=launch_setup),
    ])
