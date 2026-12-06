"""Модульні тести перевірки узгодженості корекції (gnssd_tools.correction_consistency), без ROS."""

import math

from gnssd_tools.correction_consistency import CorrectionConsistencyCheck, INVALID, VALID

DRIFT = 1.0e-4   # рад/с, сигма зміщення нуля гіроскопа в моделі сенсора


def make_check():
    return CorrectionConsistencyCheck(k=3.0, floor_deg=3.0, drift_sigma=DRIFT, window=1.0)


def feed(check, yaws_deg, start=0.0, period=0.1):
    """Подати оновлення map->odom з кроком `period`; повернути тривоги."""
    alarms = []
    for i, yaw in enumerate(yaws_deg):
        alarm = check.add_update(start + i * period, math.radians(yaw))
        if alarm is not None:
            alarms.append(alarm)
    return alarms


def test_valid_run_with_quantised_scan_matching():
    check = make_check()
    yaws = [0.2 * ((i // 7) % 3 - 1) for i in range(2000)]  # кроки map->odom по 0.2 град
    assert feed(check, yaws) == []
    assert check.state == VALID


def test_slow_drift_correction_is_accepted():
    check = make_check()
    assert feed(check, [0.02 * i for i in range(500)]) == []  # 0.2 град/с, корекція неперервна
    assert check.state == VALID


def test_legitimate_loop_closure_is_accepted():
    check = make_check()
    yaws = [0.0] * 100 + [0.6] * 100      # один крок 0.6 град (найбільший у записах)
    assert feed(check, yaws) == []


def test_jump_after_outage_is_detected():
    """Перевірити виявлення стрибка курсу після 120 с тиші."""
    check = make_check()
    feed(check, [0.0] * 100)              # 10 с звичайних оновлень, останнє в 9.9 с
    alarm = check.add_update(9.9 + 120.0, math.radians(24.0))   # перше оновлення через 120 с
    assert alarm is not None and check.state == INVALID
    assert alarm['heading_change_deg'] > alarm['allowed_deg']
    assert abs(alarm['allowed_deg'] - (3.0 + math.degrees(3 * DRIFT * 120.0))) < 0.1  # 5.06 град


def test_invalid_is_latched_until_reset():
    check = make_check()
    feed(check, [0.0] * 50)
    assert check.add_update(10.0, math.radians(40.0)) is not None
    for i in range(100):  # наступні оновлення узгоджені з хибною картою: досі INVALID
        assert check.add_update(10.1 + 0.1 * i, math.radians(40.0)) is None
    assert check.state == INVALID

    check.reset()                          # оператор
    assert check.state == VALID
    assert feed(check, [40.0] * 50, start=30.0) == []   # нова опорна точка: тривоги немає
    assert check.state == VALID


def test_repeated_stamp_is_ignored():
    check = make_check()
    feed(check, [0.0] * 20)
    t = check.last_update_time
    assert check.add_update(t, math.radians(30.0)) is None   # повторно надіслана та сама мітка
    assert check.state == VALID
