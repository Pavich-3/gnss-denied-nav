"""
Перепис вузлів: кожні кілька секунд записує список запущених вузлів ROS (засіб оцінювання).

Перевіряє живучість вузлів (FR-14, NFR-8): під час втрати даних сенсора жоден
вузол системи не повинен завершитися чи перезапуститися. Кожні `period` секунд
симуляційного часу до <output_file> (CSV) дописується рядок:
    sim_time, node_count, nodes (відсортовані, розділені ';')
Порівняння першого і останнього рядків показує, чи зник або з'явився вузол.

Запускається з record.launch.py; належить до засобів оцінювання, а не до системи.
"""

import csv
import os

from rclpy.node import Node

from gnssd_tools.node_runner import run_node


class NodeCensusNode(Node):
    """Періодично дописує поточний список вузлів у CSV-файл."""

    def __init__(self):
        super().__init__('node_census_node')
        self.output_file = self.declare_parameter('output_file', '').value
        period = self.declare_parameter('period', 5.0).value
        self.writer = None
        self.file = None
        self.create_timer(period, self.write_census)

    def write_census(self):
        if self.writer is None:
            if not os.path.isdir(os.path.dirname(self.output_file)):
                return  # теки бега (її створює ros2 bag record) ще немає
            self.file = open(self.output_file, 'w', newline='')
            self.writer = csv.writer(self.file)
            self.writer.writerow(['sim_time', 'node_count', 'nodes'])

        names = sorted(f'{namespace.rstrip("/")}/{name}'
                       for name, namespace in self.get_node_names_and_namespaces())
        t = self.get_clock().now().nanoseconds * 1e-9
        self.writer.writerow([f'{t:.1f}', len(names), ';'.join(names)])
        self.file.flush()

    def close(self):
        if self.file is not None:
            self.file.close()


def main():
    run_node(NodeCensusNode, on_shutdown=NodeCensusNode.close)


if __name__ == '__main__':
    main()
