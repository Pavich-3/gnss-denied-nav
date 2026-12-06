#!/usr/bin/env python3
"""
NFR-3: похибка замикання циклу оцінки (поріг у дипломній роботі: < 0.1 м).

Похибка - різниця між оцінкою при поверненні у відвідану точку та оцінкою в ній
під час першого проходу. Повторне відвідування - зразок t2, справжнє положення якого
ближче за REVISIT_RADIUS до справжнього положення в ранішій момент t1, де
t2 - t1 >= MIN_GAP. Момент t1 береться з першого проходу біля цієї точки (найраніша
група кандидатів), у зразку, найближчому до справжнього положення в t2:

    e(t2) = | (p_est(t2) - p_est(t1)) - (p_true(t2) - p_true(t1)) |

Стале зміщення оцінки скорочується, враховується лише дрейф між проходами;
справжнє зміщення віднімається, тож точно потрапляти в точку не потрібно.

Для кожного запуску виводиться e при фінальному поверненні на старт (t2 - останній
зразок), а також максимум і середнє e за всіма повторними відвідуваннями.
Положення передискретизуються з частотою SAMPLE_RATE у моменти еталона, оцінка
інтерполюється до них (без вирівнювання).

Використання як бібліотеки (final_metrics.py):  loop_errors(true_txy, est_txy) -> dict
Командний рядок, з TUM-файлами (наприклад, з tf_to_tum.py / evo_traj --save_as_tum):
  ~/.venvs/evo/bin/python src/gnssd_tools/scripts/loop_closure_error.py ground_truth.tum est.tum
"""

import argparse

import numpy as np
from scipy.spatial import cKDTree

REVISIT_RADIUS = 0.10   # м
MIN_GAP = 30.0          # с
SAMPLE_RATE = 5.0       # Гц


def resample(true_txy, est_txy):
    """Передискретизувати траєкторії на спільні моменти 5 Гц."""
    start = max(true_txy[0, 0], est_txy[0, 0])
    end = min(true_txy[-1, 0], est_txy[-1, 0])
    t = np.arange(start, end, 1.0 / SAMPLE_RATE)
    true = np.column_stack([np.interp(t, true_txy[:, 0], true_txy[:, k]) for k in (1, 2)])
    est = np.column_stack([np.interp(t, est_txy[:, 0], est_txy[:, k]) for k in (1, 2)])
    return t, true, est


def first_pass_partner(t, true, i2, candidates):
    """Знайти відповідну точку першого проходу для зразка."""
    candidates = np.sort(candidates)
    split = np.nonzero(np.diff(t[candidates]) > MIN_GAP)[0]
    first = candidates[:split[0] + 1] if len(split) else candidates
    distances = np.hypot(*(true[first] - true[i2]).T)
    return first[np.argmin(distances)]


def loop_errors(true_txy, est_txy):
    """Обчислити похибки замикання циклу однієї оцінки."""
    t, true, est = resample(true_txy, est_txy)  # спільні моменти часу, 5 Гц
    tree = cKDTree(true)
    t2_list, e_list = [], []
    for i2, neighbours in enumerate(tree.query_ball_point(true, REVISIT_RADIUS)):  # до 0,1 м
        earlier = [i1 for i1 in neighbours if t[i2] - t[i1] >= MIN_GAP]  # ≥ 30 с тому
        if not earlier:
            continue
        i1 = first_pass_partner(t, true, i2, np.array(earlier))  # точка першого проходження
        error = (est[i2] - est[i1]) - (true[i2] - true[i1])  # оцінене - справжнє переміщення
        t2_list.append(t[i2])
        e_list.append(float(np.hypot(*error)))
    e = np.array(e_list)
    t2 = np.array(t2_list)
    e_final = float(e[-1]) if len(e) and t2[-1] == t[-1] else None  # повернення на старт
    return {'e_final': e_final,
            'e_max': float(e.max()) if len(e) else None,
            'e_mean': float(e.mean()) if len(e) else None,
            'revisits': int(len(e)), 't2': t2, 'e': e}


def main():
    parser = argparse.ArgumentParser(description='NFR-3 loop-closure error from TUM files')
    parser.add_argument('ground_truth', help='TUM file of the true trajectory')
    parser.add_argument('estimate', help='TUM file of the estimate')
    args = parser.parse_args()
    true = np.loadtxt(args.ground_truth)[:, :3]
    est = np.loadtxt(args.estimate)[:, :3]
    result = loop_errors(true, est)
    final = 'n/a' if result['e_final'] is None else f'{result["e_final"]:.3f} m'
    print(f'revisit samples {result["revisits"]}: e at the final return {final}, '
          f'max {result["e_max"]:.3f} m, mean {result["e_mean"]:.3f} m')


if __name__ == '__main__':
    main()
