"""Модульні тести автомата станів сенсора (gnssd_tools.sensor_health), ROS не потрібен."""

import pytest

from gnssd_tools.sensor_health import LOST, OK, RealTimeFactorCheck, SensorWatch, WAITING


def feed(watch, start, end, period):
    """Подати повідомлення з кроком `period` на [start, end); повернути переходи."""
    transitions = []
    t = start
    while t < end - 1e-9:
        result = watch.on_message(t)
        if result is not None:
            transitions.append(result)
        t += period
    return transitions


def test_starts_waiting_and_first_message_makes_it_ok():
    watch = SensorWatch('scan', timeout=0.5, expected_rate=10.0)
    assert watch.state == WAITING
    assert watch.check(1.0) is None          # досі нічого: ні переходу, ні повторних попереджень

    transition = watch.on_message(1.2)
    assert transition.old_state == WAITING and transition.new_state == OK
    assert watch.state == OK


def test_no_message_ever_stays_waiting():
    watch = SensorWatch('imu', timeout=0.05, expected_rate=100.0)
    for i in range(100):
        assert watch.check(i * 0.1) is None
    assert watch.state == WAITING
    assert watch.age(10.0) is None


def test_timeout_reports_lost_once():
    watch = SensorWatch('odom', timeout=0.1, expected_rate=50.0)
    feed(watch, 0.0, 1.0, 0.02)             # останнє повідомлення в 0.98 с
    assert watch.check(1.05) is None         # тиша 0.07 с < тайм-ауту

    transition = watch.check(1.10)           # тиша 0.12 с > тайм-ауту
    assert transition.new_state == LOST
    assert transition.duration == pytest.approx(0.12)

    for t in (1.2, 1.5, 3.0):                # під час втрати даних без повторних повідомлень
        assert watch.check(t) is None
    assert watch.state == LOST


def test_recovery_reports_outage_duration():
    watch = SensorWatch('scan', timeout=0.5, expected_rate=10.0)
    feed(watch, 0.0, 10.0, 0.1)              # останнє повідомлення в 9.9 с
    assert watch.check(10.5).new_state == LOST

    transition = watch.on_message(70.0)      # лідар повернувся після перерви 60 с
    assert transition.old_state == LOST and transition.new_state == OK
    assert transition.duration == pytest.approx(60.1)
    assert watch.state == OK


def test_measured_rate():
    watch = SensorWatch('imu', timeout=0.05, expected_rate=100.0, rate_window=2.0)
    feed(watch, 0.0, 3.0, 0.01)
    assert watch.measured_rate() == pytest.approx(100.0, rel=0.01)


def test_rate_is_known_only_after_a_full_window():
    watch = SensorWatch('scan', timeout=0.5, expected_rate=10.0, rate_window=2.0)
    feed(watch, 0.0, 1.0, 0.1)
    assert not watch.rate_known(1.0)          # лише 1 с даних від переходу в OK
    feed(watch, 1.0, 3.0, 0.1)
    assert watch.rate_known(3.0)

    watch.check(4.0)                          # втрата даних ...
    watch.on_message(10.0)                    # ... і повернення: вікно починається заново
    assert not watch.rate_known(10.5)


def test_clock_jump_back_resets_to_waiting():
    watch = SensorWatch('odom', timeout=0.1, expected_rate=50.0)
    feed(watch, 100.0, 101.0, 0.02)
    assert watch.state == OK

    transition = watch.check(5.0)            # симуляцію скинуто
    assert transition.new_state == WAITING
    assert watch.age(5.0) is None and watch.measured_rate() == 0.0

    assert watch.on_message(5.1).new_state == OK   # і відновлюється як звичайно


def test_real_time_factor_check_reports_deviation_once():
    check = RealTimeFactorCheck(tolerance=0.05)
    assert check.add_sample(100.0, 50.0) is None          # перший зразок: RTF ще немає
    assert check.add_sample(110.0, 59.9) is None          # RTF 0.99: у нормі
    assert check.rtf == pytest.approx(0.99)
    assert check.add_sample(120.0, 68.9) == 'deviation'   # RTF 0.90
    assert check.add_sample(130.0, 77.9) is None          # відхилення триває: повідомлено один раз
    assert check.add_sample(140.0, 87.9) == 'back to normal'
