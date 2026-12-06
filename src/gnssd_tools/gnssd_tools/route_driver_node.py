"""
Водій маршруту: у кожному запуску веде робота тим самим замкненим маршрутом.

Запуски з різними початковими значеннями генератора шуму порівнювані, лише якщо
робот щоразу проїжджає той самий шлях. Вузол належить до стенда і керує за
/ground_truth: якби він керувався оцінкою, гірший оцінювач проїжджав би ще й
інший маршрут.

Регулятор: pure pursuit. Маршрут - ламана; вузол знаходить положення робота
на ній, бере цільову точку на `lookahead_distance` далі і повертає до неї по дузі:

    curvature = 2 * sin(alpha) / L
    w = v * curvature

де alpha - кут на цільову точку в системі координат робота, L - відстань до неї.

Після останнього кола вузол публікує нульову швидкість, записує в журнал
довжину шляху і тривалість та завершується; run.launch.py при цьому зупиняє
весь експеримент.

Підписка:    /ground_truth (nav_msgs/Odometry)
Публікація:  /cmd_vel      (geometry_msgs/Twist)
Параметри:   gnssd_bringup/config/route.yaml
"""

import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from gnssd_tools.geometry import yaw_from_quaternion
from gnssd_tools.node_runner import init_with_stop_flag, SPIN_TIMEOUT


class Route:
    """Ламана з доступом до точок за довжиною дуги."""

    def __init__(self, points):
        self.points = points
        self.cumulative = [0.0]  # cumulative[i] = відстань по маршруту від points[0] до points[i]
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            self.cumulative.append(self.cumulative[-1] + math.hypot(x1 - x0, y1 - y0))
        self.length = self.cumulative[-1]

    @classmethod
    def closed_loop(cls, waypoints, laps):
        """Повторити замкнений контур `laps` разів і повернутися в першу точку."""
        points = []
        for _ in range(laps):
            points.extend(waypoints)
        points.append(waypoints[0])
        return cls(points)

    def point_at(self, s):
        """Повернути точку (x, y), що лежить на `s` метрів уздовж маршруту."""
        s = min(max(s, 0.0), self.length)
        for i in range(len(self.points) - 1):
            if s <= self.cumulative[i + 1]:
                segment_length = self.cumulative[i + 1] - self.cumulative[i]
                t = 0.0 if segment_length == 0.0 else (s - self.cumulative[i]) / segment_length
                (x0, y0), (x1, y1) = self.points[i], self.points[i + 1]
                return x0 + t * (x1 - x0), y0 + t * (y1 - y0)
        return self.points[-1]

    def project(self, x, y, first_segment, progress, search_distance):
        """Знайти найближчу до (x, y) точку маршруту; повернути (i, s, відстань)."""
        best = (first_segment, progress, math.inf)
        limit = progress + search_distance  # лише попереду, щоб не перескочити на інше коло
        for i in range(first_segment, len(self.points) - 1):
            if self.cumulative[i] > limit:
                break
            (x0, y0), (x1, y1) = self.points[i], self.points[i + 1]
            dx, dy = x1 - x0, y1 - y0
            segment_length_sq = dx * dx + dy * dy
            if segment_length_sq == 0.0:
                continue
            t = ((x - x0) * dx + (y - y0) * dy) / segment_length_sq  # основа перпендикуляра
            t = min(max(t, 0.0), 1.0)
            distance = math.hypot(x - (x0 + t * dx), y - (y0 + t * dy))
            if distance < best[2]:
                s = self.cumulative[i] + t * math.sqrt(segment_length_sq)
                best = (i, s, distance)
        return best


class RouteDriverNode(Node):
    """Слідує заданим маршрутом за pure pursuit і завершується після проходження."""

    def __init__(self):
        super().__init__('route_driver_node')

        flat_waypoints = self.declare_parameter('waypoints', [0.0, 0.0]).value
        laps = self.declare_parameter('laps', 2).value
        self.linear_speed = self.declare_parameter('linear_speed', 0.2).value
        self.max_angular_speed = self.declare_parameter('max_angular_speed', 0.6).value
        self.lookahead = self.declare_parameter('lookahead_distance', 0.5).value
        self.goal_tolerance = self.declare_parameter('goal_tolerance', 0.05).value
        control_rate = self.declare_parameter('control_rate', 20.0).value
        self.start_delay = self.declare_parameter('start_delay', 3.0).value

        if len(flat_waypoints) % 2 != 0 or len(flat_waypoints) < 6:
            raise ValueError('waypoints must be a flat list x0, y0, x1, y1, ... '
                             'with at least 3 points')
        waypoints = list(zip(flat_waypoints[0::2], flat_waypoints[1::2]))
        self.route = Route.closed_loop(waypoints, laps)

        self.pose = None  # остання поза з еталонної траєкторії; None до першого повідомлення
        self.first_pose_time = None

        self.segment = 0  # поступ уздовж маршруту
        self.progress = 0.0

        self.start_time = None  # статистика для підсумкового повідомлення в журналі
        self.driven_length = 0.0
        self.last_position = None
        self.max_cross_track_error = 0.0

        self.done = False

        self.cmd_publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'ground_truth', self.on_ground_truth, 10)
        self.timer = self.create_timer(1.0 / control_rate, self.control_step)

        self.get_logger().info(
            f'Route: {len(waypoints)} waypoints, {laps} laps, '
            f'{self.route.length:.2f} m planned, speed {self.linear_speed} m/s')

    def now_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_ground_truth(self, msg):
        position = msg.pose.pose.position
        self.pose = (position.x, position.y, yaw_from_quaternion(msg.pose.pose.orientation))
        if self.first_pose_time is None:
            self.first_pose_time = self.now_seconds()

        if self.start_time is not None and not self.done:  # фактичний шлях за еталоном
            if self.last_position is not None:
                self.driven_length += math.hypot(position.x - self.last_position[0],
                                                 position.y - self.last_position[1])
            self.last_position = (position.x, position.y)

    def control_step(self):
        if self.done or self.pose is None:
            return

        if self.start_time is None:
            if self.now_seconds() - self.first_pose_time < self.start_delay:
                return
            self.start_time = self.now_seconds()
            self.get_logger().info('Starting the route')

        x, y, yaw = self.pose

        self.segment, self.progress, cross_track = self.route.project(  # 1. де ми на маршруті?
            x, y, self.segment, self.progress, search_distance=2.0 * self.lookahead + 1.0)
        self.max_cross_track_error = max(self.max_cross_track_error, cross_track)

        goal_x, goal_y = self.route.points[-1]
        distance_to_goal = math.hypot(goal_x - x, goal_y - y)
        on_last_stretch = self.progress > self.route.length - self.lookahead
        if on_last_stretch and (distance_to_goal < self.goal_tolerance or
                                self.progress >= self.route.length - 1e-6):
            self.finish()
            return

        target_x, target_y = self.route.point_at(self.progress + self.lookahead)  # 2. ціль

        dx, dy = target_x - x, target_y - y  # 3. кут на ціль з боку робота і дуга до неї
        alpha = math.atan2(dy, dx) - yaw
        distance = max(math.hypot(dx, dy), 1e-3)
        curvature = 2.0 * math.sin(alpha) / distance

        speed = self.linear_speed
        if on_last_stretch:  # гальмування наприкінці, щоб зупинитися на цілі, а не проскочити
            speed = max(0.05, min(speed, distance_to_goal))

        angular = max(-self.max_angular_speed,
                      min(self.max_angular_speed, speed * curvature))
        self.publish_velocity(speed, angular)

    def finish(self):
        self.publish_velocity(0.0, 0.0)
        self.done = True
        self.timer.cancel()
        duration = self.now_seconds() - self.start_time
        x, y, _ = self.pose
        self.get_logger().info(
            f'Route finished: driven {self.driven_length:.2f} m '
            f'(planned {self.route.length:.2f} m) in {duration:.1f} s, '
            f'final position ({x:.3f}, {y:.3f}), '
            f'max distance from the route {self.max_cross_track_error:.3f} m')

    def publish_velocity(self, linear, angular):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.cmd_publisher.publish(msg)


def main():
    """Проїхати маршрут і завершитися."""
    stop = init_with_stop_flag()
    node = RouteDriverNode()
    try:
        while rclpy.ok() and not node.done and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=SPIN_TIMEOUT)
        time.sleep(0.5)  # дати останньому нульовому повідомленню швидкості вийти з процесу
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
