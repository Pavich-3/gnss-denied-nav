"""
Вузол керування картою: перетворює команди оператора на дії коригувального шару (частина системи).

map_manager_node запускає slam_toolbox у потрібному режимі та викликає його
сервіси, щоб зберегти граф поз разом з картою у файл і завантажити їх пізніше.

Вимоги:
  FR-10  вибір режиму: картографування чи локалізація на збереженій карті (~/set_mode)
  FR-11  збереження карти у файл за командою оператора (~/save_map)
  FR-12  завантаження збереженої карти під час старту (startup_mode / startup_map)
  FR-13  локалізація без зміни карти (у режимі локалізації карта не зберігається)

Режими (~/set_mode):
  mapping                       нова карта від заданої пози
  mapping + map_name            продовження картографування на збереженому графі поз
                                від заданої пози (START_AT_GIVEN_POSE)
  localization + map_name       локалізація на збереженому графі без його зміни

Режим slam_toolbox фіксується під час старту вузла, тому перемикання означає
зупинити один вузол і запустити інший. map_manager запускає його як дочірній
процес (`ros2 launch gnssd_bringup slam_<mode>.launch.py`) у власній групі
процесів і зупиняє всю групу через SIGINT, SIGTERM, SIGKILL
(map_manager_core.ChildProcess). Після перемикання перевірка узгодженості
корекції в sensor_monitor скидається.

checkpoint_on_scan_lost (типово вимкнено): при втраті даних лідара під час
картографування граф поз зберігається в maps/checkpoint_<time>, поки скани
після втрати його не зіпсували; на ньому можна локалізуватися (map_name
"last_checkpoint").

Початкова поза з use_base_pose: map -> odom останнього дійсного оновлення,
скомпоноване з поточною позою EKF. Поки корекція INVALID, воно береться з
діагностики sensor_monitor (last_valid_map_to_odom_*). /tf та
/odometry/filtered зчитуються лише в момент такого перемикання, тимчасовою
підпискою на одне повідомлення.

Сервіси:   ~/save_map (gnssd_interfaces/SaveMap), ~/set_mode (SetMode), ~/status (GetStatus)
Публікує:  /map_manager/events (std_msgs/String), рядок на перемикання / збереження / завантаження
Підписки:  /correction_valid, /diagnostics; /tf та /odometry/filtered раз на перемикання
Викликає:  /slam_toolbox/serialize_map, /sensor_monitor_node/reset_correction_check
Запускає:  nav2_map_server map_saver_cli для сітки зайнятості (.pgm/.yaml); сервіс
           /slam_toolbox/save_map має тайм-аут 2 с, якого тут не вистачає
"""

import math
import os
import subprocess
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from gnssd_interfaces.srv import GetStatus, SaveMap, SetMode
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from gnssd_tools.map_manager_core import (ChildProcess, MapStore, MAPPING,
                                          validate_mode_command)
from gnssd_tools.node_runner import run_node

SAMPLE_TIMEOUT = 2.0      # с, очікування одного повідомлення /tf чи /odometry/filtered


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Композиція a (+) b 2D-поз (x, y, yaw)."""
    ax, ay, ayaw = a
    bx, by, byaw = b
    return (ax + math.cos(ayaw) * bx - math.sin(ayaw) * by,
            ay + math.sin(ayaw) * bx + math.cos(ayaw) * by,
            math.atan2(math.sin(ayaw + byaw), math.cos(ayaw + byaw)))


def map_to_odom_from_tf(msg):
    """Повернути (x, y, yaw) map -> odom з повідомлення /tf або None."""
    for transform in msg.transforms:
        if transform.header.frame_id == 'map' and transform.child_frame_id == 'odom':
            t = transform.transform
            return (t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation))
    return None


def pose_from_odometry(msg):
    """Повернути (x, y, yaw) з повідомлення Odometry."""
    p = msg.pose.pose
    return (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))


class MapManagerNode(Node):
    """Контролює slam_toolbox і обслуговує команди оператора."""

    def __init__(self):
        super().__init__('map_manager_node')
        self.store = MapStore(self.declare_parameter('maps_dir', 'maps').value)
        self.startup_mode = self.declare_parameter('startup_mode', MAPPING).value
        self.startup_map = self.declare_parameter('startup_map', '').value
        self.startup_pose = list(self.declare_parameter('startup_pose', [0.0, 0.0, 0.0]).value)
        self.checkpoint_on_scan_lost = self.declare_parameter(
            'checkpoint_on_scan_lost', False).value
        self.service_timeout = self.declare_parameter('service_timeout', 30.0).value
        self.grid_save_timeout = self.declare_parameter('grid_save_timeout', 10.0).value
        log_dir = self.declare_parameter('child_log_dir', os.path.expanduser('~/.ros/log')).value
        self.child_log = os.path.join(log_dir, f'map_manager_slam_{int(time.time())}.log')

        self.child = ChildProcess(self.declare_parameter('stop_timeout', 10.0).value)
        self.mode = 'stopped'
        self.map_name = ''
        self.switch_lock = threading.Lock()

        self.correction_valid = True  # входи для use_base_pose і контрольної копії карти
        self.last_valid_map_to_odom = None   # від sensor_monitor, поки INVALID
        self.scan_lost = False
        self.scan_state_lock = threading.Lock()  # перехід у LOST бачить лише один callback

        group = ReentrantCallbackGroup()
        self.events = self.create_publisher(
            String, '/map_manager/events', QoSProfile(depth=50,
                                                      durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.serialize_client = self.create_client(
            SerializePoseGraph, '/slam_toolbox/serialize_map', callback_group=group)
        self.reset_client = self.create_client(
            Trigger, '/sensor_monitor_node/reset_correction_check', callback_group=group)

        self.create_service(SaveMap, '~/save_map', self.on_save_map, callback_group=group)
        self.create_service(SetMode, '~/set_mode', self.on_set_mode, callback_group=group)
        self.create_service(GetStatus, '~/status', self.on_status, callback_group=group)

        self.group = group
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/correction_valid', self.on_correction_valid, latched,
                                 callback_group=group)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, 10,
                                 callback_group=group)

        self.startup_timer = self.create_timer(0.5, self.start_up, callback_group=group)  # FR-12

    def start_up(self):
        """Після старту вузла один раз перейти в налаштований режим."""
        self.startup_timer.cancel()
        x, y, yaw = self.startup_pose
        ok, message = self.switch_mode(self.startup_mode, self.startup_map, (x, y, yaw),
                                       'start-up')
        if not ok:
            self.get_logger().error(f'Start-up failed: {message}')

    def switch_mode(self, mode, map_name, pose, reason):
        """Зупинити slam_toolbox і запустити потрібний; повернути (ok, message)."""
        ok, message, resolved_map = validate_mode_command(
            mode, map_name, False, True, self.store)  # перевірка команди та назви карти
        if not ok:
            return False, message
        with self.switch_lock:  # лише одне перемикання одночасно
            stopped_by = self.child.stop()  # SIGINT -> SIGTERM -> SIGKILL
            launch_file = 'slam_mapping.launch.py' if mode == MAPPING else \
                'slam_localization.launch.py'
            command = ['ros2', 'launch', 'gnssd_bringup', launch_file]
            if resolved_map:  # завантажити граф, почати з `pose` (mapping: продовжити граф)
                command += [f'map_file:={self.store.base_path(resolved_map)}',
                            f'x:={pose[0]:.4f}', f'y:={pose[1]:.4f}', f'yaw:={pose[2]:.5f}']
            pid = self.child.start(command, log_file=self.child_log)  # новий slam_toolbox
            previous = self.mode
            self.mode, self.map_name = mode, resolved_map
            if resolved_map:
                self.event(f'load map={resolved_map} for {mode} pose=({pose[0]:.3f}, '
                           f'{pose[1]:.3f}, {math.degrees(pose[2]):.2f} deg)')
            self.event(f'mode {previous} -> {mode} ({reason}); previous slam stopped by '
                       f'{stopped_by}; new pid {pid}')  # запис у журнал подій
        self.reset_correction_check()  # новий процес: нова історія map -> odom
        return True, message

    def reset_correction_check(self):
        """Повідомити sensor_monitor, що новий slam_toolbox починає нове map -> odom."""
        if self.reset_client.wait_for_service(timeout_sec=2.0):
            self.call(self.reset_client, Trigger.Request(), timeout=5.0)
        self.correction_valid, self.last_valid_map_to_odom = True, None

    def on_set_mode(self, request, response):
        pose = (request.x, request.y, request.yaw)
        if request.use_base_pose and request.map_name:
            pose = self.last_valid_corrected_pose()
            if pose is None:
                response.success = False
                response.message = 'No valid corrected pose known yet, give x/y/yaw explicitly'
                return response
        response.success, response.message = self.switch_mode(
            request.mode, request.map_name, pose,
            'operator' + (' (initial pose from the base layer)' if request.use_base_pose else ''))
        return response

    def on_save_map(self, request, response):
        if self.mode != MAPPING:
            response.success = False
            response.message = f'Saving is only possible in mapping mode (now: {self.mode})'
            return response
        if not self.store.is_valid_name(request.name):
            response.success = False
            response.message = f'Invalid map name "{request.name}"'
            return response
        ok, files = self.save(request.name, with_grid=True)
        response.success = ok
        response.files = files
        response.message = 'saved' if ok else 'saving failed, see the log'
        return response

    def save(self, name, with_grid):
        """Зберегти граф поз (і за потреби сітку); повернути (ok, files)."""
        os.makedirs(self.store.folder, exist_ok=True)
        base = self.store.base_path(name)
        ok = True
        result = self.call(self.serialize_client, SerializePoseGraph.Request(filename=base))
        ok &= result is not None and result.result == SerializePoseGraph.Response.RESULT_SUCCESS
        files = self.store.pose_graph_files(name)
        if with_grid:
            ok &= self.save_grid(base)
            files += self.store.grid_files(name)
        present = [f for f in files if os.path.isfile(f)]
        ok &= len(present) == len(files)
        file_names = ','.join(os.path.basename(f) for f in present)
        self.event(f'save map={name} ok={ok} files={file_names}')
        return ok, present

    def save_grid(self, base):
        """Записати latched /map у .pgm/.yaml через map_saver_cli."""
        command = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
                   '--ros-args', '-p', f'save_map_timeout:={self.grid_save_timeout}',
                   '-p', 'map_subscribe_transient_local:=true']
        try:
            result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    timeout=self.grid_save_timeout + 20.0, text=True)
        except subprocess.TimeoutExpired:
            self.get_logger().error('map_saver_cli did not finish')
            return False
        if result.returncode != 0:
            self.get_logger().error(f'map_saver_cli failed:\n{result.stdout}')
        return result.returncode == 0

    def on_status(self, _request, response):
        response.mode = self.mode
        response.map_name = self.map_name
        response.pid = self.child.pid
        response.uptime = self.child.uptime()
        response.message = 'running' if self.child.is_running() else 'slam_toolbox not running'
        return response

    def on_correction_valid(self, msg):
        self.correction_valid = msg.data

    def on_diagnostics(self, msg):
        for status in msg.status:
            if status.name == 'sensor_monitor: correction consistency':
                values = {kv.key: kv.value for kv in status.values}
                if 'last_valid_map_to_odom_x' in values:
                    self.last_valid_map_to_odom = tuple(
                        float(values[f'last_valid_map_to_odom_{key}'])
                        for key in ('x', 'y', 'yaw'))
            elif status.name == 'sensor_monitor: scan':
                lost = status.level == DiagnosticStatus.ERROR
                with self.scan_state_lock:
                    just_lost = lost and not self.scan_lost
                    self.scan_lost = lost
                if just_lost:
                    self.on_scan_lost()

    def on_scan_lost(self):
        if not self.checkpoint_on_scan_lost or self.mode != MAPPING:
            return
        name = f'checkpoint_{int(time.time())}'
        threading.Thread(target=self.save, args=(name, False), daemon=True).start()
        self.event(f'checkpoint requested map={name} (lidar LOST)')

    def last_valid_corrected_pose(self):
        """Повернути скориговану позу з останнього дійсного map -> odom."""
        if not self.correction_valid:
            map_to_odom = self.last_valid_map_to_odom   # оновлення до тривоги
        else:
            map_to_odom = self.read_one(TFMessage, '/tf', map_to_odom_from_tf)
        base_pose = self.read_one(Odometry, '/odometry/filtered', pose_from_odometry)
        if map_to_odom is None or base_pose is None:
            return None
        return compose(map_to_odom, base_pose)

    def read_one(self, message_type, topic, extract):
        """Дочекатися одного придатного повідомлення з топіка або None."""
        result = []
        done = threading.Event()

        def callback(msg):
            value = extract(msg)
            if value is not None and not done.is_set():
                result.append(value)
                done.set()

        subscription = self.create_subscription(message_type, topic, callback, 100,
                                                callback_group=self.group)
        done.wait(SAMPLE_TIMEOUT)
        self.destroy_subscription(subscription)  # підписка лише на час перемикання
        if not result:
            self.get_logger().error(f'No usable message on {topic} within {SAMPLE_TIMEOUT} s')
        return result[0] if result else None

    def call(self, client, request, timeout=None):
        """Викликати сервіс із callback-а; повернути відповідь або None."""
        timeout = self.service_timeout if timeout is None else timeout
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(f'Service {client.srv_name} not available')
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _future: done.set())
        if not done.wait(timeout):
            self.get_logger().error(f'Service {client.srv_name} did not answer in {timeout} s')
            return None
        return future.result()

    def event(self, text):
        self.get_logger().info(f'[event] {text}')
        self.events.publish(String(data=text))

    def shutdown(self):
        stopped_by = self.child.stop()
        self.get_logger().info(f'slam_toolbox stopped by {stopped_by}')


def main():
    run_node(MapManagerNode, on_shutdown=MapManagerNode.shutdown, threads=4)


if __name__ == '__main__':
    main()
