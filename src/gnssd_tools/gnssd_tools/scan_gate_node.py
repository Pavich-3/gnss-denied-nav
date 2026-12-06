"""
Затвор сканів: вимикає лідар у вибрані часові вікна (частина стенда).

Використовується для сценаріїв втрати даних лідара (FR-14, NFR-8). Вузол
передає кожне повідомлення з /scan_raw без змін у /scan, окрім моментів,
коли симуляційний час потрапляє у вікно втрати даних - тоді повідомлення
відкидаються. Затвор завжди стоїть у ланцюжку (без вікон пропускає все), тож
кожен запуск має однакову топологію. На справжньому роботі /scan публікує
драйвер лідара.

Параметр `dropout_windows` - рядок YAML зі списком пар [t_start, t_end]
у секундах симуляційного часу; t_end = -1 означає «до кінця», наприклад
    "[]"                      пропускання без змін (за замовчуванням)
    "[[140, 200]]"            лідар вимкнено з 140 с до 200 с
    "[[50, 60], [300, -1]]"   два вікна, друге ніколи не закінчується
Закриття і відкриття затвора записуються в журнал (із симуляційним часом).

Час береться зі штампа заголовка скану, тому вузол працює без use_sim_time і
не обробляє /clock.

Підписка:    /scan_raw (sensor_msgs/LaserScan, з мосту)
Публікація:  /scan     (sensor_msgs/LaserScan)
"""

import math

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
import yaml

from gnssd_tools.node_runner import run_node


def parse_windows(text):
    """Розібрати вікна втрати даних у пари (start, end); -1 = нескінченність."""
    windows = []
    for pair in yaml.safe_load(text) or []:
        start, end = float(pair[0]), float(pair[1])
        windows.append((start, math.inf if end < 0 else end))
    return windows


class ScanGateNode(Node):
    """Передає /scan_raw у /scan, крім моментів усередині вікон втрати даних."""

    def __init__(self):
        super().__init__('scan_gate_node')
        self.windows = parse_windows(self.declare_parameter('dropout_windows', '[]').value)
        self.is_open = True

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)  # як у мосту
        self.publisher = self.create_publisher(LaserScan, 'scan', qos)
        self.create_subscription(LaserScan, 'scan_raw', self.on_scan, qos)

        if self.windows:
            self.get_logger().info(f'Lidar dropout windows (sim time, s): {self.windows}')
        else:
            self.get_logger().info('No dropout windows: pass-through')

    def inside_window(self, t):
        return any(start <= t < end for start, end in self.windows)

    def on_scan(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9  # симуляційний час скану
        should_be_open = not self.inside_window(t)

        if should_be_open != self.is_open:
            self.is_open = should_be_open
            state = 'OPEN (lidar back)' if should_be_open else 'CLOSED (lidar dropout)'
            self.get_logger().info(f'Scan gate {state} at t = {t:.2f} s')

        if self.is_open:
            self.publisher.publish(msg)


def main():
    run_node(ScanGateNode)


if __name__ == '__main__':
    main()
