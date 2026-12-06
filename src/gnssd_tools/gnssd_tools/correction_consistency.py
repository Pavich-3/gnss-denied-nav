"""
Перевірка узгодженості корекції коригувального шару (без ROS; використовує sensor_monitor_node).

Що виявляє. slam_toolbox коригує базовий шар через перетворення map -> odom.
Правомірна корекція (зіставлення сканів, замикання циклу) лише усуває дрейф
базового шару, тому map -> odom змінюється мало. Хибна корекція - наприклад,
перший скан після тривалої втрати даних лідара, зареєстрований під хибним
кутом - повертає map -> odom одразу на десятки градусів, і вся скоригована
оцінка стає хибною.

Критерій (лише курс):
    change   = |yaw(map->odom зараз) - yaw(reference)|
    allowed  = floor + k * sigma_drift * dt
    INVALID, якщо change > allowed
де `reference` - останній прийнятий стан map->odom, старший щонайменше за
`window` секунд (або останній прийнятий, якщо оновлення припинилися), dt - час
між ними, sigma_drift - можлива швидкість дрейфу курсу базового шару (зміщення
нуля гіроскопа, рад/с), `floor` покриває квантування зіставлення сканів і
замикання циклів.

Коваріація EKF для цього не підходить: сигма курсу зростає набагато швидше за
будь-яку реальну корекцію. Зсув позиції теж не перевіряється, бо він
перекривається з правомірними корекціями; його лише повідомляють.

Стани: VALID -> INVALID (фіксується). Хибна корекція вже потрапила в граф
slam_toolbox, тож оцінка сама не виправиться; стан скидає лише оператор через reset().
"""

import math

VALID = 'VALID'
INVALID = 'INVALID'


def wrap_angle(angle):
    """Звести кут до інтервалу (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class CorrectionConsistencyCheck:
    """Вирішує, чи потік оновлень map -> odom досі правдоподібний."""

    def __init__(self, k, floor_deg, drift_sigma, window):
        self.k = k
        self.floor = math.radians(floor_deg)
        self.drift_sigma = drift_sigma      # рад/с
        self.window = window                # с

        self.state = VALID
        self.accepted = []                  # (t, yaw) прийнятих оновлень, найновіше останнє
        self.last_update_time = None
        self.alarm = None                   # деталі оновлення, що зробило корекцію INVALID
        self.largest_ratio = 0.0            # найбільше change / allowed, поки VALID

    def allowed_change(self, dt):
        """Повернути допустиму зміну курсу (рад) за dt секунд."""
        return self.floor + self.k * self.drift_sigma * dt

    def add_update(self, t, yaw):
        """Зареєструвати нове оновлення map -> odom; повернути тривогу або None."""
        if self.last_update_time is not None:
            if t == self.last_update_time:
                return None                 # те саме оновлення надіслано повторно
            if t < self.last_update_time:
                self.accepted.clear()       # годинник пішов назад (скидання симуляції)
        gap = None if self.last_update_time is None else t - self.last_update_time
        self.last_update_time = t

        if self.state == INVALID:
            return None  # INVALID не знімається сам, лише скиданням
        if not self.accepted:               # перше оновлення (або після скидання)
            self.accepted.append((t, yaw))
            return None

        reference_time, reference_yaw = self.reference(t)  # прийнята щонайменше window с тому
        dt = t - reference_time
        change = abs(wrap_angle(yaw - reference_yaw))  # зміна курсу map -> odom
        allowed = self.allowed_change(dt)  # поріг + k·σ·dt

        if change > allowed:
            self.state = INVALID  # хибна корекція
            self.alarm = {
                'time': t,
                'heading_change_deg': math.degrees(change),
                'allowed_deg': math.degrees(allowed),
                'dt': dt,
                'gap_before_update': gap,
            }
            return self.alarm

        self.largest_ratio = max(self.largest_ratio, change / allowed)
        self.accepted.append((t, yaw))  # корекцію прийнято
        while len(self.accepted) > 2 and t - self.accepted[1][0] >= self.window:
            self.accepted.pop(0)  # лишити потрібне вікну (+ одну старішу опорну точку)
        return None

    def reference(self, t):
        """Повернути опорний стан: найновіший прийнятий, старший за window."""
        candidates = [entry for entry in self.accepted if t - entry[0] >= self.window]
        return candidates[-1] if candidates else self.accepted[0]

    def reset(self):
        """Прийняти поточне map -> odom як нову опорну точку."""
        self.state = VALID
        self.alarm = None
        self.accepted.clear()
