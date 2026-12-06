"""
Вузол шуму одометрії: робить ідеальну одометрію симулятора схожою на справжню колісну одометрію.

/odom_raw з Gazebo не має похибки. Вузол додає до швидкостей похибки справжньої
колісної одометрії:

* систематичну: радіус колеса і колія відрізняються від номінальних (сталий множник);
* випадкову: квантування енкодера, проковзування, вібрації.

Потім швидкості інтегруються в позу, тому поза в /odom з часом дрейфує. Вузол
належить до стенда: на справжньому роботі /odom надходить від енкодерів.

Підписка:    /odom_raw  (nav_msgs/Odometry)
Публікація:  /odom      (nav_msgs/Odometry, кадр odom, дочірній base_link)
TF:          немає (odom -> base_link належить EKF)
"""

import math
import random

from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.time import Time

from gnssd_tools.geometry import normalize_angle, yaw_from_quaternion
from gnssd_tools.node_runner import run_node

UNUSED_AXIS_VARIANCE = 1e-9  # осі, вздовж яких диф. робот не рухається: «точно нуль»


def diagonal_covariance(variances):
    """Побудувати матрицю коваріацій 6x6 (по рядках) із заданою діагоналлю."""
    matrix = [0.0] * 36
    for i, variance in enumerate(variances):
        matrix[i * 6 + i] = variance
    return matrix


class OdomNoiseNode(Node):
    """Спотворює швидкості з /odom_raw та інтегрує їх у /odom."""

    def __init__(self):
        super().__init__('odom_noise_node')

        self.enabled = self.declare_parameter('enabled', True).value
        linear_scale_error = self.declare_parameter('linear_scale_error', 0.02).value
        angular_scale_error = self.declare_parameter('angular_scale_error', 0.03).value
        random_scale = self.declare_parameter('random_scale', False).value
        self.linear_noise_stddev = self.declare_parameter('linear_noise_stddev', 0.02).value
        self.angular_noise_stddev = self.declare_parameter('angular_noise_stddev', 0.02).value
        self.standstill_linear_speed = self.declare_parameter(
            'standstill_linear_speed', 0.001).value
        self.standstill_angular_speed = self.declare_parameter(
            'standstill_angular_speed', 0.001).value
        seed = self.declare_parameter('seed', 42).value

        self.rng = random.Random(seed)  # власний генератор, фіксований seed: запуск відтворюваний

        if random_scale:  # параметри - межі; фактичні похибки вибираються один раз
            linear_scale_error = self.rng.uniform(-linear_scale_error, linear_scale_error)
            angular_scale_error = self.rng.uniform(-angular_scale_error, angular_scale_error)
        self.linear_scale_error = linear_scale_error
        self.angular_scale_error = angular_scale_error

        read_only = ParameterDescriptor(read_only=True)  # для run_info_writer_node
        self.declare_parameter('applied_linear_scale_error',
                               linear_scale_error if self.enabled else 0.0, read_only)
        self.declare_parameter('applied_angular_scale_error',
                               angular_scale_error if self.enabled else 0.0, read_only)

        self.x = 0.0  # стан числення шляху; задається з першого /odom_raw
        self.y = 0.0
        self.yaw = 0.0
        self.last_stamp = None

        self.publisher = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(Odometry, 'odom_raw', self.on_raw_odometry, 10)

        if self.enabled:
            self.get_logger().info(
                f'Odometry noise ON: linear scale error {self.linear_scale_error:+.4f}, '
                f'angular scale error {self.angular_scale_error:+.4f}, '
                f'noise stddev {self.linear_noise_stddev} m/s, '
                f'{self.angular_noise_stddev} rad/s, seed {seed}')
        else:
            self.get_logger().info('Odometry noise OFF: velocities pass through unchanged')

    def on_raw_odometry(self, raw):
        """Спотворити, проінтегрувати й опублікувати одне повідомлення /odom_raw."""
        stamp = Time.from_msg(raw.header.stamp)

        if self.last_stamp is None or stamp < self.last_stamp:  # початок або скидання світу
            self.reset_pose(raw)
            self.last_stamp = stamp
            return

        dt = (stamp - self.last_stamp).nanoseconds * 1e-9
        self.last_stamp = stamp

        true_linear = raw.twist.twist.linear.x
        true_angular = raw.twist.twist.angular.z
        linear, angular = self.measured_velocities(true_linear, true_angular)  # зі спотворенням

        self.x += linear * math.cos(self.yaw) * dt  # модель уніцикла, крок Ейлера
        self.y += linear * math.sin(self.yaw) * dt
        self.yaw = normalize_angle(self.yaw + angular * dt)

        self.publish(raw.header.stamp, linear, angular)

    def reset_pose(self, raw):
        """Скопіювати позу з /odom_raw у стан числення шляху."""
        self.x = raw.pose.pose.position.x
        self.y = raw.pose.pose.position.y
        self.yaw = yaw_from_quaternion(raw.pose.pose.orientation)

    def measured_velocities(self, true_linear, true_angular):
        """Повернути спотворені швидкості колісної одометрії (v, w)."""
        if not self.enabled:
            return true_linear, true_angular

        linear = true_linear * (1.0 + self.linear_scale_error)  # похибка масштабу
        angular = true_angular * (1.0 + self.angular_scale_error)

        robot_is_moving = (abs(true_linear) > self.standstill_linear_speed or
                           abs(true_angular) > self.standstill_angular_speed)
        if robot_is_moving:  # у спокої шуму немає: стоячий робот не дрейфує
            linear += self.rng.gauss(0.0, self.linear_noise_stddev)  # випадковий шум
            angular += self.rng.gauss(0.0, self.angular_noise_stddev)

        return linear, angular

    def publish(self, stamp, linear, angular):
        """Опублікувати позу числення шляху і виміряні швидкості."""
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)

        msg.twist.twist.linear.x = linear
        msg.twist.twist.angular.z = angular

        linear_variance = max(self.linear_noise_stddev ** 2, UNUSED_AXIS_VARIANCE)
        angular_variance = max(self.angular_noise_stddev ** 2, UNUSED_AXIS_VARIANCE)
        small = UNUSED_AXIS_VARIANCE
        msg.twist.covariance = diagonal_covariance(
            [linear_variance, small, small, small, small, angular_variance])
        msg.pose.covariance = diagonal_covariance(  # EKF бере лише twist; поза для повноти
            [linear_variance, linear_variance, small, small, small, angular_variance])

        self.publisher.publish(msg)


def main():
    run_node(OdomNoiseNode)


if __name__ == '__main__':
    main()
