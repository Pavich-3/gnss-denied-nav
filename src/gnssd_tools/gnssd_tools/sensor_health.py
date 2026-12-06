"""
Скінченний автомат, що вирішує, чи живий потік даних одного сенсора (без ROS).

Використовує sensor_monitor_node, один `SensorWatch` на сенсор; без ROS, щоб
його можна було перевіряти модульними тестами (test/test_sensor_health.py).

Стани:
    WAITING  від старту (або скидання годинника) ще не було повідомлень
    OK       останнє повідомлення молодше за тайм-аут
    LOST     повідомлень немає довше за тайм-аут

Переходи:
    WAITING -> OK    перше повідомлення
    OK      -> LOST  check(now): now - останнє повідомлення > timeout
    LOST    -> OK    повідомлення знову надходить
    будь-який -> WAITING  годинник стрибнув назад (скидання симуляції)

Кожен перехід повертається один раз як `Transition`. Час - float у секундах
(монотонний годинник). RealTimeFactorCheck порівнює час симуляції з монотонним.
"""

from collections import deque
from dataclasses import dataclass

WAITING = 'WAITING'
OK = 'OK'
LOST = 'LOST'


@dataclass
class Transition:
    """
    Зміна стану, про яку повідомляють один раз.

    duration: тривалість тиші (для LOST) або втрати даних (для OK).
    """

    sensor: str
    old_state: str
    new_state: str
    time: float
    duration: float = 0.0  # с, див. docstring класу


class SensorWatch:
    """Відстежує надходження повідомлень одного сенсора та його стан."""

    def __init__(self, name, timeout, expected_rate, rate_window=2.0):
        self.name = name
        self.timeout = timeout
        self.expected_rate = expected_rate
        self.rate_window = rate_window

        self.state = WAITING
        self.last_time = None
        self.ok_since = None      # час останнього переходу в OK
        self.arrivals = deque()   # моменти надходження у вікні оцінки частоти

    def on_message(self, now):
        """Зареєструвати повідомлення; повернути Transition або None."""
        self._reset_if_clock_went_back(now)  # перехід у WAITING тут не повідомляється

        previous_time = self.last_time
        self.last_time = now
        self.arrivals.append(now)
        self._forget_old_arrivals(now)  # вікно для оцінки частоти

        if self.state == WAITING:
            return self._change(OK, now)  # перше повідомлення: WAITING -> OK
        if self.state == LOST:
            return self._change(OK, now, duration=now - previous_time)  # тривалість перерви
        return None  # стан не змінився

    def check(self, now):
        """Переоцінити стан у момент `now`; повернути Transition або None."""
        transition = self._reset_if_clock_went_back(now)
        if transition is not None:
            return transition

        self._forget_old_arrivals(now)
        if self.state == OK and now - self.last_time > self.timeout:  # тиша довша за тайм-аут
            return self._change(LOST, now, duration=now - self.last_time)  # OK -> LOST
        return None

    def age(self, now):
        """Секунди від останнього повідомлення або None, якщо його ще не було."""
        return None if self.last_time is None else now - self.last_time

    def rate_known(self, now):
        """Перевірити, чи сенсор пробув в OK ціле вікно оцінки частоти."""
        return self.state == OK and now - self.ok_since >= self.rate_window

    def measured_rate(self):
        """Повернути частоту повідомлень за `rate_window` с (Гц) або 0."""
        if len(self.arrivals) < 2:
            return 0.0
        span = self.arrivals[-1] - self.arrivals[0]
        return (len(self.arrivals) - 1) / span if span > 0 else 0.0

    def _forget_old_arrivals(self, now):
        while self.arrivals and now - self.arrivals[0] > self.rate_window:
            self.arrivals.popleft()

    def _reset_if_clock_went_back(self, now):
        """Почати історію заново, якщо годинник стрибнув назад."""
        if self.last_time is not None and now < self.last_time:
            self.last_time = None
            self.arrivals.clear()
            if self.state != WAITING:
                return self._change(WAITING, now)
        return None

    def _change(self, new_state, now, duration=0.0):
        transition = Transition(self.name, self.state, new_state, now, duration)
        self.state = new_state
        if new_state == OK:
            self.ok_since = now
        return transition


class RealTimeFactorCheck:
    """Порівнює час симуляції з монотонним часом за зразками /clock."""

    def __init__(self, tolerance):
        self.tolerance = tolerance
        self.previous = None
        self.rtf = None
        self.deviating = False

    def add_sample(self, steady, sim):
        """Додати зразок; повернути 'deviation', 'back to normal' або None."""
        change = None
        if self.previous is not None:
            steady_elapsed = steady - self.previous[0]
            sim_elapsed = sim - self.previous[1]
            if steady_elapsed > 0.0 and sim_elapsed >= 0.0:
                self.rtf = sim_elapsed / steady_elapsed
                deviating = abs(self.rtf - 1.0) > self.tolerance
                if deviating != self.deviating:
                    change = 'deviation' if deviating else 'back to normal'
                self.deviating = deviating
        self.previous = (steady, sim)
        return change
