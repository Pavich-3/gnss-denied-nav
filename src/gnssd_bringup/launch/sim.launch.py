"""
Запуск стенда симуляції: світ Gazebo, робот, міст ROS-Gazebo, шум одометрії.

Використання:
  ros2 launch gnssd_bringup sim.launch.py                    # симуляція з GUI Gazebo
  ros2 launch gnssd_bringup sim.launch.py rviz:=true         # ... плюс RViz
  ros2 launch gnssd_bringup sim.launch.py drive:=true        # ... і проїзд маршруту
  ros2 launch gnssd_bringup sim.launch.py odom_noise:=false  # /odom == /odom_raw (еталон)
  ros2 launch gnssd_bringup sim.launch.py gui:=false         # без вікна Gazebo (пакетні запуски)
  ros2 launch gnssd_bringup sim.launch.py world:=warehouse   # склад 30 x 20 м
  ros2 launch gnssd_bringup sim.launch.py scan_dropout:="[[140,200]]"   # лідар вимкн. 140-200 с
  ros2 launch gnssd_bringup sim.launch.py ekf:=false         # без базового шару EKF (і SLAM)
  ros2 launch gnssd_bringup sim.launch.py slam:=false        # лише базовий шар, без коригувального
  ros2 launch gnssd_bringup sim.launch.py slam_mode:=localization slam_map:=room_s1
                                                             # локалізація на maps/room_s1

Що запускається:
  gz sim                 worlds/<world>.sdf (сервер, плюс GUI, якщо не gui:=false)
  robot_state_publisher  URDF -> /robot_description і TF власних ланок робота
  create                 додає робота в Gazebo з /robot_description
  parameter_bridge       топіки з config/bridge.yaml
  odom_noise_node        стенд: /odom_raw -> /odom (зашумлена колісна одометрія)
  imu_covariance_node    стенд: /imu_raw -> /imu (додає коваріації IMU)
  scan_gate_node         стенд: /scan_raw -> /scan, відкидає скани у вікнах scan_dropout
  sensor_monitor_node    система: стан потоків датчиків у /diagnostics
  ekf_filter_node        базовий шар: /odom + /imu -> /odometry/filtered і TF odom -> base_link
  map_manager_node       система: запускає slam_toolbox (коригувальний шар, TF map -> odom)
                         у режимі slam_mode, зберігає / завантажує карти; стартує після EKF
  route_driver_node      лише з drive:=true (маршрут з config/route_<world>.yaml)
  rviz2                  лише з rviz:=true

Аргумент `seed` задає всю випадковість запуску: шум одометрії і, через
`gz sim --seed`, шум датчиків Gazebo (напр. зміщення нуля гіроскопа).
"""

import math
import os
import subprocess
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.logging import get_logger
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def default_noise_seed(odom_noise_config):
    """Прочитати типовий seed шуму з odom_noise.yaml."""
    with open(odom_noise_config) as f:
        return str(yaml.safe_load(f)['odom_noise_node']['ros__parameters']['seed'])


def xacro_property(xacro_file, name):
    """Прочитати значення <xacro:property> з xacro-файлу."""
    xacro_ns = '{http://www.ros.org/wiki/xacro}'
    for element in ElementTree.parse(xacro_file).getroot().iter(xacro_ns + 'property'):
        if element.get('name') == name:
            return float(element.get('value'))
    raise KeyError(f'xacro property {name} not found in {xacro_file}')


def repository_root():
    """Повернути корінь git-репозиторію цього launch-файлу."""
    launch_dir = os.path.dirname(os.path.realpath(__file__))
    result = subprocess.run(['git', 'rev-parse', '--show-toplevel'], cwd=launch_dir,
                            capture_output=True, text=True)
    return result.stdout.strip() if result.returncode == 0 else os.getcwd()


def warn_if_not_at_origin(context):
    """Попередити, якщо робот стартує не в початку світу."""
    spawn = [float(LaunchConfiguration(name).perform(context))
             for name in ('spawn_x', 'spawn_y', 'spawn_yaw')]
    mapping = LaunchConfiguration('slam_mode').perform(context) == 'mapping'
    if mapping and any(value != 0.0 for value in spawn):
        get_logger('sim.launch').warning(
            f'Robot spawned at x={spawn[0]}, y={spawn[1]}, yaw={spawn[2]}, not at the origin. '
            'ATE without alignment requires start at origin for mapping runs.')
    return []


def world_file(world_name):
    """Повернути шлях до файлу світу worlds/<world_name>.sdf."""
    path = os.path.join(get_package_share_directory('gnssd_description'),
                        'worlds', f'{world_name}.sdf')
    if not os.path.isfile(path):
        raise ValueError(f'Unknown world "{world_name}": {path} does not exist '
                         '(use world:=room or world:=warehouse)')
    return path


def gazebo_command(context):
    """Зібрати команду запуску gz sim."""
    world = world_file(LaunchConfiguration('world').perform(context))
    with_gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    seed = LaunchConfiguration('seed').perform(context)

    command = ['gz', 'sim', '-r', '--seed', seed]  # -r: без паузи; seed задає весь шум датчиків
    if not with_gui:  # лише сервер; --headless-rendering: gpu_lidar рендерить без вікна (EGL)
        command += ['-s', '--headless-rendering']
    command.append(world)

    return [ExecuteProcess(cmd=command, output='screen', on_exit=Shutdown())]  # без shell


def rviz_node(context, rviz_config):
    """Запустити RViz з фіксованим фреймом map або odom."""
    with_slam = LaunchConfiguration('slam').perform(context).lower() == 'true'
    fixed_frame = 'map' if with_slam else 'odom'  # без SLAM фрейму map немає
    return [Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config, '-f', fixed_frame],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )]


def map_manager_node(context):
    """Створити вузол map_manager з аргументів launch."""
    if LaunchConfiguration('slam').perform(context).lower() != 'true':
        return []
    value = lambda name: LaunchConfiguration(name).perform(context)   # noqa: E731
    return [Node(
        package='gnssd_tools',
        executable='map_manager_node',
        parameters=[os.path.join(get_package_share_directory('gnssd_bringup'),
                                 'config', 'map_manager.yaml'), {
            'maps_dir': value('maps_dir'),
            'startup_mode': value('slam_mode'),
            'startup_map': value('slam_map'),
            'startup_pose': [float(value(name)) for name in ('slam_x', 'slam_y', 'slam_yaw')],
            'checkpoint_on_scan_lost': value('checkpoint_on_scan_lost').lower() == 'true',
        }],
        output='screen',
    )]


def generate_launch_description():
    description_dir = get_package_share_directory('gnssd_description')
    bringup_dir = get_package_share_directory('gnssd_bringup')

    robot_xacro = os.path.join(description_dir, 'urdf', 'robot.urdf.xacro')
    robot_params = os.path.join(description_dir, 'urdf', 'robot_params.xacro')
    bridge_config = os.path.join(bringup_dir, 'config', 'bridge.yaml')
    odom_noise_config = os.path.join(bringup_dir, 'config', 'odom_noise.yaml')
    route_config = [os.path.join(bringup_dir, 'config', 'route_'),  # свій маршрут для світу
                    LaunchConfiguration('world'), '.yaml']
    ekf_config = os.path.join(bringup_dir, 'config', 'ekf.yaml')
    sensor_monitor_config = os.path.join(bringup_dir, 'config', 'sensor_monitor.yaml')
    rviz_config = os.path.join(bringup_dir, 'rviz', 'sim.rviz')

    arguments = [
        DeclareLaunchArgument(
            'world', default_value='room',
            description='World name: room or warehouse (worlds/<world>.sdf, '
                        'config/route_<world>.yaml)'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Show the Gazebo window (false = server only, for batch runs)'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Start RViz with config rviz/sim.rviz'),
        DeclareLaunchArgument(
            'drive', default_value='false',
            description='Start route_driver_node (drives config/route_<world>.yaml)'),
        DeclareLaunchArgument(
            'ekf', default_value='true',
            description='Start the EKF base layer (robot_localization)'),
        DeclareLaunchArgument(
            'slam', default_value='true',
            description='Start the correction layer (map_manager_node + slam_toolbox; needs ekf)'),
        DeclareLaunchArgument(
            'slam_mode', default_value='mapping',
            description='Start-up mode of the correction layer: mapping or localization'),
        DeclareLaunchArgument(
            'slam_map', default_value='',
            description='localization: saved map name in maps/ (FR-12)'),
        DeclareLaunchArgument('slam_x', default_value='0.0',
                              description='localization: initial pose in the map frame'),
        DeclareLaunchArgument('slam_y', default_value='0.0'),
        DeclareLaunchArgument('slam_yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'checkpoint_on_scan_lost', default_value='false',
            description='Serialize the pose graph when the lidar is lost (safety checkpoint)'),
        DeclareLaunchArgument('maps_dir', default_value=os.path.join(repository_root(), 'maps'),
                              description='Folder of saved maps'),
        DeclareLaunchArgument(
            'sensor_monitor', default_value='true',
            description='Start sensor_monitor_node (system)'),
        DeclareLaunchArgument(
            'scan_dropout', default_value='[]',
            description='Lidar dropout windows, sim time: "[[t_start,t_end], ...]", '
                        't_end -1 = until the end'),
        DeclareLaunchArgument(
            'odom_noise', default_value='true',
            description='Add noise to wheel odometry (false = /odom equals /odom_raw)'),
        DeclareLaunchArgument(
            'seed', default_value=default_noise_seed(odom_noise_config),
            description='Seed of the odometry noise and of the Gazebo sensor noise '
                        '(default: value in odom_noise.yaml)'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),  # картографування: лише (0, 0, 0)
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
    ]

    robot_description = ParameterValue(Command(['xacro ', robot_xacro]), value_type=str)  # з xacro

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'gnssd_robot',
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', '0.05',  # трохи над підлогою; робот опускається на колеса
            '-Y', LaunchConfiguration('spawn_yaw'),
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen',
    )

    odom_noise = Node(
        package='gnssd_tools',
        executable='odom_noise_node',
        parameters=[
            odom_noise_config,
            {  # аргументи launch перекривають `enabled` і `seed` з YAML
                'use_sim_time': True,
                'enabled': ParameterValue(LaunchConfiguration('odom_noise'), value_type=bool),
                'seed': ParameterValue(LaunchConfiguration('seed'), value_type=int),
            },
        ],
        output='screen',
    )

    imu_covariance = Node(
        package='gnssd_tools',
        executable='imu_covariance_node',
        parameters=[{  # ті самі сигми, що й у моделі IMU в Gazebo
            'use_sim_time': True,
            'gyro_noise_stddev': xacro_property(robot_params, 'imu_gyro_noise_stddev'),
            'accel_noise_stddev': xacro_property(robot_params, 'imu_accel_noise_stddev'),
        }],
        output='screen',
    )

    scan_gate = Node(
        package='gnssd_tools',
        executable='scan_gate_node',
        parameters=[{
            'use_sim_time': False,  # виняток: час симуляції зі штампів сканів, без /clock 1 кГц
            'dropout_windows': ParameterValue(LaunchConfiguration('scan_dropout'),
                                              value_type=str),
        }],
        output='screen',
    )

    sensor_monitor = Node(
        package='gnssd_tools',
        executable='sensor_monitor_node',
        parameters=[sensor_monitor_config, {
            'use_sim_time': False,  # монотонний годинник: use_sim_time = обробка /clock 1 кГц
            'correction_check.drift_sigma': math.hypot(  # дрейф курсу: зміщення нуля гіроскопа
                xacro_property(robot_params, 'imu_gyro_bias_stddev'),
                xacro_property(robot_params, 'imu_gyro_dynamic_bias_stddev')),
        }],
        condition=IfCondition(LaunchConfiguration('sensor_monitor')),
        output='screen',
    )

    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config, {'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('ekf')),
        output='screen',
    )

    map_manager = OpaqueFunction(function=map_manager_node)
    start_slam_after_ekf = RegisterEventHandler(
        OnProcessStart(target_action=ekf, on_start=[map_manager]))  # потрібен odom -> base_link

    route_driver = Node(
        package='gnssd_tools',
        executable='route_driver_node',
        parameters=[route_config, {'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('drive')),
        output='screen',
    )

    rviz = OpaqueFunction(function=rviz_node, args=[rviz_config])

    return LaunchDescription(arguments + [
        OpaqueFunction(function=warn_if_not_at_origin),
        OpaqueFunction(function=gazebo_command),
        robot_state_publisher,
        spawn_robot,
        bridge,
        odom_noise,
        imu_covariance,
        scan_gate,
        ekf,
        sensor_monitor,
        start_slam_after_ekf,
        route_driver,
        rviz,
    ])
