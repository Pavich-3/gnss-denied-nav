"""
Єдиний спосіб коректно запускати й зупиняти кожен вузол проєкту.

Зі стандартним обробником SIGINT rclpy контекст завершується негайно, іноді
посеред callback-функції, і вузол друкує RuntimeError. Стандартний обробник
Python теж не допомагає: KeyboardInterrupt може виникнути всередині C++-коду
rclpy і дати ту саму помилку.

Тому:
  * обробник rclpy вимкнено (SignalHandlerOptions.NO);
  * власний обробник SIGINT/SIGTERM лише встановлює прапорець зупинки;
  * вузол обертається через spin_once(timeout) і перевіряє прапорець між
    callback-ами, тож зупиняється протягом SPIN_TIMEOUT навіть без повідомлень.
"""

import signal
import threading

import rclpy
from rclpy.executors import (ExternalShutdownException, MultiThreadedExecutor,
                             SingleThreadedExecutor)
from rclpy.signals import SignalHandlerOptions

SPIN_TIMEOUT = 0.1  # с, найдовший інтервал між двома перевірками прапорця зупинки


def init_with_stop_flag():
    """Ініціалізувати rclpy без обробника сигналів; повернути подію зупинки."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()

    def request_stop(_signal_number, _frame):
        stop.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    return stop


def run_node(node_class, on_shutdown=None, threads=1):
    """Обертати вузол до SIGINT/SIGTERM і коректно завершити його."""
    stop = init_with_stop_flag()
    node = node_class()
    executor = (MultiThreadedExecutor(num_threads=threads) if threads > 1
                else SingleThreadedExecutor())  # потоки > 1: сервіси чекають інші сервіси
    executor.add_node(node)
    try:
        while not stop.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=SPIN_TIMEOUT)
    except ExternalShutdownException:
        pass
    finally:
        if on_shutdown is not None:  # виконується й після сигналу
            on_shutdown(node)
        executor.remove_node(node)
        node.destroy_node()
        rclpy.try_shutdown()
