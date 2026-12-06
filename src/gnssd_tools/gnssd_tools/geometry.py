"""Невеликі допоміжні функції 2D-геометрії, спільні для вузлів проєкту."""

import math


def yaw_from_quaternion(q):
    """Повернути кут курсу (поворот навколо осі z) кватерніона, у радіанах."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def normalize_angle(angle):
    """Звести кут до інтервалу (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
