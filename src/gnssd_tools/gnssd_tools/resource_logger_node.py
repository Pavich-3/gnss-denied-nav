"""
Журнал ресурсів: використання процесора і пам'яті процесами системи (для NFR-6, NFR-7).

Раз на секунду (за настінним годинником) для кожного процесу з параметра
`processes` знімає:

* cpu_core_pct  завантаження відносно одного ядра (100 % = одне ядро повністю)
* cpu_total_pct частка всіх ядер (cpu_core_pct / кількість ядер)
* rss_mb        резидентна пам'ять (RSS), МіБ

Вимірюється лише система локалізації; стенд (gz sim, міст, вузли стенда,
recorder, RViz) не враховується, бо на роботі його не було б.

Процес відповідає імені, якщо його командний рядок містить `__node:=<name>`
або його виконуваний файл (скрипт Python) називається <name>. Процеси, що
стартують пізніше, підхоплюються, щойно з'являться.

Вихід: <output_file> (CSV), один рядок на процес і вимір:
    wall_time, sim_time, process, pid, cpu_core_pct, cpu_total_pct, rss_mb

Запускається з record.launch.py; належить до засобів оцінювання, а не до системи.
"""

import csv
import os
import time

import psutil
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from gnssd_tools.node_runner import run_node

FIELDS = ['wall_time', 'sim_time', 'process', 'pid', 'cpu_core_pct', 'cpu_total_pct', 'rss_mb']


def matches(process, name):
    """Перевірити, чи процес виконує вузол або програму `name`."""
    try:
        command_line = process.cmdline()
    except (psutil.NoSuchProcess, psutil.AccessDenied):
        return False
    if f'__node:={name}' in command_line:
        return True
    return any(os.path.basename(part) == name for part in command_line[:2])  # C++ / python3


class ResourceLoggerNode(Node):
    """
    Знімає завантаження процесора і RSS заданих процесів (1 Гц).

    Таймер працює за настінним годинником: CPU % - у реальному часі.
    """

    def __init__(self):
        super().__init__('resource_logger_node')
        self.names = self.declare_parameter(
            'processes', ['ekf_filter_node', 'async_slam_toolbox_node']).value
        self.output_file = self.declare_parameter('output_file', '').value
        period = self.declare_parameter('period', 1.0).value

        self.core_count = psutil.cpu_count()
        self.tracked = {}  # ім'я -> psutil.Process

        self.file = None  # відкривається, коли з'явиться тека бега
        self.writer = None

        self.create_timer(period, self.sample, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Logging {self.names} ({self.core_count} cores) to '
                               f'{self.output_file}')

    def find_processes(self):
        """Під'єднатися до заданих процесів, які ще не відстежуються."""
        missing = [name for name in self.names if name not in self.tracked]
        if not missing:
            return
        for process in psutil.process_iter():
            for name in missing:
                if name not in self.tracked and matches(process, name):
                    process.cpu_percent(None)  # перший виклик лише починає вимірювання
                    self.tracked[name] = process

    def open_output(self):
        """Відкрити CSV, коли тека бега існує; інакше повернути False."""
        if self.writer is not None:
            return True
        if not os.path.isdir(os.path.dirname(self.output_file)):
            return False
        self.file = open(self.output_file, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(FIELDS)
        return True

    def sample(self):
        self.find_processes()
        if not self.open_output():
            return

        wall_time = time.time()
        sim_time = self.get_clock().now().nanoseconds * 1e-9
        for name, process in list(self.tracked.items()):
            try:
                cpu = process.cpu_percent(None)  # % одного ядра від попереднього виклику
                rss = process.memory_info().rss / (1024 * 1024)
            except psutil.NoSuchProcess:
                del self.tracked[name]  # процес завершився (напр. при зупинці)
                continue
            self.writer.writerow([f'{wall_time:.3f}', f'{sim_time:.3f}', name, process.pid,
                                  f'{cpu:.1f}', f'{cpu / self.core_count:.2f}', f'{rss:.1f}'])
        self.file.flush()

    def close(self):
        if self.file is not None:
            self.file.close()


def main():
    run_node(ResourceLoggerNode, on_shutdown=ResourceLoggerNode.close)


if __name__ == '__main__':
    main()
