"""
Монітор замикань циклу: підраховує замикання циклу slam_toolbox під час запуску.

slam_toolbox не повідомляє про замикання циклу, але лише оптимізація після
замикання зсуває старі вершини графа. Тому вузол стежить за графом поз для RViz
(/slam_toolbox/graph_visualization) і зараховує подію, щойно відома вершина
зсунулася більше ніж на `move_threshold` (не більше однієї на повідомлення графа).

За кожної події і при завершенні записує <output_file> (YAML):
    loop_closures: <кількість>
    times: [<симуляційний час кожної події, с>, ...]
    max_vertex_shift: [<найбільший зсув вершини в кожній події, м>, ...]

Запускається з record.launch.py; належить до засобів оцінювання, а не до системи.
"""

import math

from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from gnssd_tools.node_runner import run_node

VERTEX_NAMESPACE = 'slam_toolbox'  # ребра мають простір імен 'slam_toolbox_edges'


class LoopClosureMonitorNode(Node):
    """Виявляє оптимізації графа (= замикання циклу) за зсувом його вершин."""

    def __init__(self):
        super().__init__('loop_closure_monitor_node')
        self.output_file = self.declare_parameter('output_file', '').value
        self.move_threshold = self.declare_parameter('move_threshold', 0.005).value

        self.vertices = {}  # id вершини -> (x, y) в останньому повідомленні графа
        self.event_times = []
        self.event_shifts = []

        self.create_subscription(MarkerArray, '/slam_toolbox/graph_visualization',
                                 self.on_graph, 10)
        self.get_logger().info(f'Watching the slam_toolbox graph, writing {self.output_file}')

    def on_graph(self, msg):
        current = {}
        stamp = None
        for marker in msg.markers:
            if marker.ns == VERTEX_NAMESPACE and marker.action == Marker.ADD:
                current[marker.id] = (marker.pose.position.x, marker.pose.position.y)
                stamp = marker.header.stamp

        largest_shift = 0.0  # найбільший зсув серед вершин, що існували раніше
        for vertex_id, (x, y) in current.items():
            if vertex_id in self.vertices:
                old_x, old_y = self.vertices[vertex_id]
                largest_shift = max(largest_shift, math.hypot(x - old_x, y - old_y))

        if largest_shift > self.move_threshold and stamp is not None:
            t = stamp.sec + stamp.nanosec * 1e-9
            self.event_times.append(round(t, 3))
            self.event_shifts.append(round(largest_shift, 4))
            self.get_logger().info(
                f'Loop closure #{len(self.event_times)} at t = {t:.1f} s '
                f'(old vertices moved up to {largest_shift:.3f} m)')
            self.write()

        if current:
            self.vertices = current

    def write(self):
        if not self.output_file:
            return
        with open(self.output_file, 'w') as f:
            yaml.safe_dump({'loop_closures': len(self.event_times),
                            'times': self.event_times,
                            'max_vertex_shift': self.event_shifts}, f, sort_keys=False)


def main():
    run_node(LoopClosureMonitorNode, on_shutdown=LoopClosureMonitorNode.write)


if __name__ == '__main__':
    main()
