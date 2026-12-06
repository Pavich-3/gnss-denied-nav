"""
Записати один запуск експерименту за допомогою rosbag2.

Використання:
  ros2 launch gnssd_bringup record.launch.py scenario:=loop seed:=1
  ros2 launch gnssd_bringup record.launch.py scenario:=loop seed:=1 out_dir:=/tmp/bags

Створює <out_dir>/<scenario>_seed<seed>_<YYYYmmdd_HHMMSS>/ з
  - записом rosbag2 (sqlite3, читається `evo_* bag2`);
  - run_info.yaml (сценарій, seed, параметри шуму, git-коміт, версія Gazebo);
  - loop_closures.yaml (замикання циклу), resources.csv (CPU / RSS вузлів системи),
    nodes.csv (запущені вузли ROS кожні 5 с).

seed тут лише мітка запису (шум задає seed у sim.launch.py). Топіки, що з'являються
пізніше (напр. /map), записуються, щойно з'являться.
"""

from datetime import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOPICS = [  # усе для оцінювання; пізніші топіки записуються, щойно з'являться
    '/clock', '/tf', '/tf_static',
    '/scan_raw', '/scan', '/imu_raw', '/imu', '/joint_states',
    '/odom_raw', '/odom', '/cmd_vel',
    '/ground_truth',
    '/odometry/filtered',
    '/map', '/pose', '/slam_toolbox/graph_visualization',
    '/diagnostics', '/correction_valid', '/map_manager/events',
]

STORAGE = 'sqlite3'  # типове для rosbag2 у Humble, читається командою `bag2` в evo


def repository_root():
    """Повернути теку репозиторію, що містить src/."""
    launch_dir = os.path.dirname(os.path.realpath(__file__))
    package_dir = os.path.dirname(launch_dir)
    src_dir = os.path.dirname(package_dir)
    if os.path.basename(src_dir) == 'src':  # --symlink-install: realpath веде назад у src/
        return os.path.dirname(src_dir)
    return os.getcwd()


def start_recording(context):
    scenario = LaunchConfiguration('scenario').perform(context)
    seed = LaunchConfiguration('seed').perform(context)
    out_dir = LaunchConfiguration('out_dir').perform(context)
    allow_dirty = LaunchConfiguration('allow_dirty').perform(context).lower() == 'true'
    world = LaunchConfiguration('world').perform(context)

    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    bag_path = os.path.join(out_dir, f'{scenario}_seed{seed}_{timestamp}')
    os.makedirs(out_dir, exist_ok=True)

    recorder = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '--storage', STORAGE, '-o', bag_path] + TOPICS,
        output='screen',
    )

    run_info_writer = Node(
        package='gnssd_tools',
        executable='run_info_writer_node',
        parameters=[{
            'output_file': os.path.join(bag_path, 'run_info.yaml'),
            'scenario': scenario,
            'seed': int(seed),
            'repo_dir': repository_root(),
            'allow_dirty': allow_dirty,
            'world': world,
        }],
        output='screen',
    )

    loop_closure_monitor = Node(
        package='gnssd_tools',
        executable='loop_closure_monitor_node',
        parameters=[{
            'output_file': os.path.join(bag_path, 'loop_closures.yaml'),
            'use_sim_time': True,
        }],
        output='screen',
    )

    resource_logger = Node(
        package='gnssd_tools',
        executable='resource_logger_node',
        parameters=[
            os.path.join(get_package_share_directory('gnssd_bringup'),
                         'config', 'resource_logger.yaml'),
            {'output_file': os.path.join(bag_path, 'resources.csv'), 'use_sim_time': True},
        ],
        output='screen',
    )

    node_census = Node(
        package='gnssd_tools',
        executable='node_census_node',
        parameters=[{
            'output_file': os.path.join(bag_path, 'nodes.csv'),
            'use_sim_time': True,
        }],
        output='screen',
    )

    return [LogInfo(msg=f'Recording to {bag_path}'), recorder, run_info_writer,
            loop_closure_monitor, resource_logger, node_census]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='test',
                              description='Name of the experiment scenario'),
        DeclareLaunchArgument('seed', default_value='0',
                              description='Noise seed of this run (used in the bag name)'),
        DeclareLaunchArgument('out_dir', default_value=os.path.join(repository_root(), 'bags'),
                              description='Folder where bag folders are created'),
        DeclareLaunchArgument('world', default_value='room',
                              description='World name, stored in run_info.yaml'),
        DeclareLaunchArgument('allow_dirty', default_value='false',
                              description='Stored in run_info.yaml (set by run.launch.py)'),
        OpaqueFunction(function=start_recording),
    ])
