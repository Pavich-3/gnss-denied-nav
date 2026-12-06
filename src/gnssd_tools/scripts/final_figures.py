#!/usr/bin/env python3
"""
Рисунки дипломної роботи -> results/final/fig/ (PNG 300 dpi + PDF).

Єдиний стиль: підписи українською, одиниці SI, без заголовків на зображенні;
кольори всюди однакові (еталон чорний, одометрія сіра, базовий шар синій,
скоригована оцінка помаранчева); терміни в LABEL - як у тексті роботи.

Вхід: results/final/runs.csv, results/final_work/runs/, maps/final_room_s1.*,
maps/final_wh_s1.* і останній /map одного bag warehouse_dropout (рисунок 6).
Перелік рисунків - у results/final/summary.md.

Запуск Python із venv evo:
  ~/.venvs/evo/bin/python src/gnssd_tools/scripts/final_figures.py
"""

from collections import defaultdict
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402  (лише після matplotlib.use)
from matplotlib.ticker import FuncFormatter  # noqa: E402
import numpy as np  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402
from rosbags.typesys import get_typestore, Stores  # noqa: E402
from scipy import stats  # noqa: E402
import yaml  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
RUNS_CSV = REPO / 'results' / 'final' / 'runs.csv'
EXTRACTS = REPO / 'results' / 'final_work' / 'runs'
FIG = REPO / 'results' / 'final' / 'fig'

COLOR = {'gt': '#1A1A1A', 'odom': '#9AA0A6', 'base': '#2F6DB5', 'corr': '#E07A1F'}
LABEL = {'gt': 'еталонна траєкторія', 'odom': 'колісна одометрія', 'base': 'базовий шар',
         'corr': 'скоригована оцінка'}
SCENARIO_LABEL = {
    'room_loop': 'Кімната,\n2 кола', 'room_long': 'Кімната,\n10 кіл',
    'room_loc': 'Кімната,\nлокалізація', 'room_dropout': 'Кімната,\nвтрата даних\nлідара',
    'warehouse_loop': 'Склад,\n1 коло', 'warehouse_loc': 'Склад,\nлокалізація',
    'warehouse_dropout': 'Склад,\nвтрата даних\nлідара',
    'warehouse_recovery': 'Склад,\nвідновлення'}
OUTAGE_LABEL = 'втрата даних лідара'
PROCESS_LABEL = {'ekf_filter_node': 'EKF\n(базовий шар)',
                 'async_slam_toolbox_node': 'SLAM\n(картографування)',
                 'localization_slam_toolbox_node': 'SLAM\n(локалізація)',
                 'sensor_monitor_node': 'Вузол\nконтролю даних',
                 'map_manager_node': 'Вузол керування\nкартою'}
NFR1_LABEL = 'межа NFR-1 (0,2 м)'

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.labelsize': 10,
    'legend.fontsize': 9, 'xtick.labelsize': 9, 'ytick.labelsize': 9,
    'axes.grid': True, 'grid.alpha': 0.3, 'axes.spines.top': False,
    'axes.spines.right': False, 'savefig.bbox': 'tight', 'pdf.fonttype': 42})


def decimal_comma(value, _position):
    """Відформатувати підпис поділки з десятковою комою."""
    return f'{value:g}'.replace('.', ',').replace('-', '\u2212')


def capitalize(text):
    """Зробити першу літеру підпису великою."""
    if not text or not text[0].isalpha() or not text[0].islower():
        return text
    if len(text) > 1 and text[1] == ',':
        return text
    return text[0].upper() + text[1:]


def save(figure, name, keep_x=False, keep_y=False):
    """Зберегти рисунок у png і pdf з оформленими підписами."""
    for legend in figure.legends:
        for text in legend.get_texts():
            text.set_text(capitalize(text.get_text()))
    for axes in figure.axes:
        axes.set_xlabel(capitalize(axes.get_xlabel()))
        axes.set_ylabel(capitalize(axes.get_ylabel()))
        legend = axes.get_legend()
        if legend is not None:
            for text in legend.get_texts():
                text.set_text(capitalize(text.get_text()))
        pairs = [] if keep_y else [(axes.yaxis, axes.get_yscale())]  # keep: підписи вручну
        if not keep_x:
            pairs.append((axes.xaxis, axes.get_xscale()))
        for axis, scale in pairs:
            if scale == 'linear':
                axis.set_major_formatter(FuncFormatter(decimal_comma))
    FIG.mkdir(parents=True, exist_ok=True)
    figure.savefig(FIG / f'{name}.png', dpi=300)
    figure.savefig(FIG / f'{name}.pdf', metadata={'CreationDate': None})  # відтворюваний файл
    plt.close(figure)
    print(f'{name}: png + pdf')


def load_runs():
    with open(RUNS_CSV) as f:
        rows = list(csv.DictReader(f))
    by = defaultdict(list)
    for r in rows:
        by[r['scenario']].append(r)
    for s in by:
        by[s].sort(key=lambda r: int(r['seed']))
    return [r for r in rows if r['scenario'] in SCENARIO_LABEL], by  # рис. 9, 10: основна серія


def extract(row):
    return np.load(EXTRACTS / f'{row["bag"]}.npz')


def position_error(est, gt):
    """Обчислити похибку положення оцінки в часі."""
    i = np.clip(np.searchsorted(gt[:, 0], est[:, 0]), 1, len(gt) - 1)
    i = i - ((est[:, 0] - gt[i - 1, 0]) < (gt[i, 0] - est[:, 0]))
    ok = np.abs(gt[i, 0] - est[:, 0]) <= 0.01
    return est[ok, 0], np.hypot(est[ok, 1] - gt[i[ok], 1], est[ok, 2] - gt[i[ok], 2])


def median_run(rows, key='corr_ate_rmse'):
    ordered = sorted(rows, key=lambda r: float(r[key]))
    return ordered[len(ordered) // 2]


def shade_outage(axes, start, end, label=True):
    axes.axvspan(start, end, color='#D9534F', alpha=0.12, lw=0,
                 label=OUTAGE_LABEL if label else None)


def fig01(by):
    scenarios = list(SCENARIO_LABEL)
    figure, axes = plt.subplots(figsize=(10, 4.2))
    width = 0.26
    for k, est in enumerate(('odom', 'base', 'corr')):
        data = [[float(r[f'{est}_ate_rmse']) for r in by[s]] for s in scenarios]
        positions = np.arange(len(scenarios)) + (k - 1) * width
        parts = axes.boxplot(data, positions=positions, widths=width * 0.85, patch_artist=True,
                             showfliers=True, flierprops={'markersize': 3})
        for box in parts['boxes']:
            box.set(facecolor=COLOR[est], alpha=0.75, edgecolor='#333333', linewidth=0.6)
        for element in ('whiskers', 'caps', 'medians'):
            for line in parts[element]:
                line.set(color='#333333', linewidth=0.8)
        axes.plot([], [], 's', color=COLOR[est], alpha=0.75, label=LABEL[est])
    axes.axhline(0.2, color='#D9534F', linestyle='--', linewidth=1, label=NFR1_LABEL)
    axes.set_yscale('log')
    axes.set_xticks(np.arange(len(scenarios)))
    axes.set_xticklabels([SCENARIO_LABEL[s] for s in scenarios])
    axes.set_ylabel('ATE, м')  # далі: прості числа (0,01 / 0,1 / 1) замість 10^n
    axes.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f'{v:g}'.replace('.', ',')))
    axes.legend(ncol=4, loc='lower center', bbox_to_anchor=(0.5, 1.0), frameon=False)
    save(figure, 'fig01_ate_boxplots', keep_x=True)


def fig02(by):
    figure, panels = plt.subplots(1, 2, figsize=(11, 4.6),
                                  gridspec_kw={'width_ratios': [1, 1.6]})
    for axes, scenario, title in zip(panels, ('room_loop', 'warehouse_loop'),
                                     ('Кімната', 'Склад')):
        d = extract(median_run(by[scenario]))
        axes.set_title(title, fontsize=10)
        for est in ('odom', 'base', 'corr', 'gt'):
            a = d[est]
            axes.plot(a[:, 1], a[:, 2], color=COLOR[est], label=LABEL[est],
                      linewidth=1.6 if est == 'gt' else 1.0,
                      linestyle='--' if est == 'gt' else '-')
        axes.plot(0, 0, 'o', color=COLOR['gt'], markersize=4)
        axes.set_aspect('equal')
        axes.set_xlabel('x, м')
        axes.set_ylabel('y, м')
    handles, labels = panels[0].get_legend_handles_labels()  # спільна легенда під панелями
    figure.legend(handles, labels, ncol=4, loc='upper center', bbox_to_anchor=(0.5, 0.07),
                  frameon=False)
    save(figure, 'fig02_trajectories')


def fig03(by):
    row = next(r for r in by['room_long'] if r['seed'] == '1')
    d = extract(row)
    figure, axes = plt.subplots(figsize=(9, 3.4))
    for est in ('base', 'corr'):
        t, err = position_error(d[est], d['gt'])
        axes.plot(t, err, color=COLOR[est], linewidth=0.9, label=LABEL[est])
    axes.axhline(0.2, color='#D9534F', linestyle='--', linewidth=1, label=NFR1_LABEL)
    axes.set_xlabel('час, с')
    axes.set_ylabel('похибка положення, м')
    axes.set_ylim(bottom=0)
    axes.legend(loc='upper left')
    save(figure, 'fig03_room_long_error')


def error_curves(rows):
    """Обчислити похибки від пройденої відстані для кожного запуску."""
    curves = []
    for row in rows:
        d = extract(row)
        gt = d['gt']
        steps = np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2]))
        travelled = np.concatenate([[0], np.cumsum(steps)])
        from_start = np.hypot(gt[:, 1], gt[:, 2])
        errors = {}
        for est in ('base', 'corr'):
            a = d[est]
            inside = (gt[:, 0] >= a[0, 0]) & (gt[:, 0] <= a[-1, 0])
            x = np.interp(gt[:, 0], a[:, 0], a[:, 1])
            y = np.interp(gt[:, 0], a[:, 0], a[:, 2])
            errors[est] = np.where(inside, np.hypot(x - gt[:, 1], y - gt[:, 2]), np.nan)
        curves.append((travelled, from_start, errors))
    return curves


def fig04(by):
    curves = error_curves(by['warehouse_loop'])
    figure, (left, right) = plt.subplots(1, 2, figsize=(11, 3.8))
    grid = np.arange(0, 178, 1.0)
    bins = np.arange(0, 31, 1.5)
    centres = (bins[:-1] + bins[1:]) / 2
    for est in ('base', 'corr'):
        along = np.array([np.interp(grid, trav[~np.isnan(e[est])], e[est][~np.isnan(e[est])])
                          for trav, _, e in curves])
        mean, std = along.mean(axis=0), along.std(axis=0, ddof=1)
        left.plot(grid, mean, color=COLOR[est], label=LABEL[est])
        left.fill_between(grid, mean - std, mean + std, color=COLOR[est], alpha=0.2, lw=0)
        per_run = []
        for _, start_dist, e in curves:
            ok = ~np.isnan(e[est])
            index = np.digitize(start_dist[ok], bins) - 1
            per_run.append([np.mean(e[est][ok][index == b]) if np.any(index == b) else np.nan
                            for b in range(len(centres))])
        per_run = np.array(per_run)
        mean, std = np.nanmean(per_run, axis=0), np.nanstd(per_run, axis=0, ddof=1)
        right.plot(centres, mean, color=COLOR[est], marker='o', markersize=3, label=LABEL[est])
        right.fill_between(centres, mean - std, mean + std, color=COLOR[est], alpha=0.2, lw=0)
    left.set_xlabel('пройдена відстань, м')
    right.set_xlabel('відстань від точки старту, м')
    for axes, title in ((left, 'Залежно від пройденої відстані'),
                        (right, 'Залежно від відстані до точки старту')):
        axes.set_title(title, fontsize=10)
        axes.set_ylabel('похибка положення, м')
        axes.set_ylim(bottom=0)
    left.legend(loc='upper left')
    save(figure, 'fig04_error_vs_distance')


def fig05(by):
    room = next(r for r in by['room_dropout'] if r['seed'] == '1')
    warehouse = next(r for r in by['warehouse_dropout'] if r['seed'] == '1')
    figure, panels = plt.subplots(2, 1, figsize=(9, 6.6))
    for axes, row, title in zip(panels, (room, warehouse), ('Кімната', 'Склад')):
        d = extract(row)
        axes.set_title(title, fontsize=10)
        for est in ('base', 'corr'):
            t, err = position_error(d[est], d['gt'])
            axes.plot(t, err, color=COLOR[est], linewidth=0.9, label=LABEL[est])
        shade_outage(axes, float(row['drop_start']), float(row['drop_end']))
        axes.set_ylabel('похибка положення, м')
        axes.set_xlabel('час, с')
    panels[0].set_ylim(bottom=0)
    panels[1].set_yscale('log')
    panels[1].set_ylim(0.005, 30)  # далі: прості числа (0,01 ... 10) замість 10^n
    panels[1].yaxis.set_major_formatter(FuncFormatter(lambda v, _: f'{v:g}'.replace('.', ',')))
    handles, labels = panels[0].get_legend_handles_labels()  # легенда над панелями
    figure.legend(handles, labels, ncol=3, loc='lower center', bbox_to_anchor=(0.5, 0.98),
                  frameon=False)
    figure.tight_layout()
    save(figure, 'fig05_dropout')


def occupied_points(grid):
    """Повернути координати зайнятих комірок карти."""
    info = grid.info
    cells = np.array(grid.data, dtype=np.int16).reshape(info.height, info.width)
    rows, cols = np.nonzero(cells >= 65)
    return (info.origin.position.x + (cols + 0.5) * info.resolution,
            info.origin.position.y + (rows + 0.5) * info.resolution)


def maps_before_and_end(bag, before_time):
    """Прочитати карту до заданого часу, кінцеву карту й маршрут."""
    before = last = None
    xs, ys = [], []
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    with AnyReader([bag], default_typestore=typestore) as reader:
        connections = [c for c in reader.connections if c.topic in ('/map', '/ground_truth')]
        for connection, _, raw in reader.messages(connections=connections):
            msg = reader.deserialize(raw, connection.msgtype)
            if connection.topic == '/map':
                last = msg
                if msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 < before_time:
                    before = msg
            else:
                xs.append(msg.pose.pose.position.x)
                ys.append(msg.pose.pose.position.y)
    return before, last, xs, ys


def fig06(by):
    row = next(r for r in by['warehouse_dropout'] if r['seed'] == '1')
    before, end, xs, ys = maps_before_and_end(REPO / 'bags' / row['bag'],
                                              float(row['drop_start']))
    figure, axes = plt.subplots(figsize=(9, 6.5))
    axes.scatter(*occupied_points(end), s=0.4, color='#D9534F', marker='s', linewidths=0,
                 label='карта, додана після втрати даних')  # червона знизу: лише нові стіни
    axes.scatter(*occupied_points(before), s=0.4, color='black', marker='s', linewidths=0,
                 label='карта до втрати даних')
    axes.plot(xs, ys, color=COLOR['gt'], linewidth=0.8, linestyle='--', alpha=0.6,
              label=LABEL['gt'])
    axes.set_aspect('equal')
    axes.set_xlabel('x, м')
    axes.set_ylabel('y, м')
    handles, labels = axes.get_legend_handles_labels()
    order = [1, 0, 2]   # спершу чорна (до втрати)
    legend = axes.legend([handles[k] for k in order], [labels[k] for k in order], ncol=3,
                         loc='upper center', bbox_to_anchor=(0.5, -0.11), frameon=False)
    for handle in legend.legend_handles[:2]:
        handle.set_sizes([30])
    save(figure, 'fig06_rotated_map')


def fig07(by):
    figure, axes = plt.subplots(figsize=(9, 3.6))
    switched = [r for r in by['warehouse_recovery'] if r['switch_t']]
    shades = ['#E07B1F', '#2F6DB5', '#3A9A4B', '#8E44AD', '#555555']  # свій колір на запуск
    for k, row in enumerate(switched):
        d = extract(row)
        t, err = position_error(d['corr'], d['gt'])
        switch = float(row['switch_t'])
        after = t >= switch
        axes.plot(t[after] - switch, err[after], linewidth=1.1, color=shades[k % len(shades)],
                  label=f'запуск {row["seed"]}')
    axes.axhline(0.1, color=COLOR['gt'], linestyle=(0, (1, 2)), linewidth=1,
                 label='поріг відновлення (0,1 м)')
    axes.set_xlabel('час після перемикання, с')
    axes.set_ylabel('похибка скоригованої оцінки, м')
    axes.set_ylim(bottom=0)
    axes.legend(ncol=5, loc='lower center', bbox_to_anchor=(0.5, 1.0), frameon=False)
    save(figure, 'fig07_recovery')


def read_pgm_map(name):
    meta = yaml.safe_load((REPO / 'maps' / f'{name}.yaml').read_text())
    image = plt.imread(REPO / 'maps' / meta['image']) if (REPO / 'maps' / meta['image']).exists() \
        else plt.imread(REPO / 'maps' / f'{name}.pgm')
    height, width = image.shape[:2]
    x0, y0 = meta['origin'][:2]
    r = meta['resolution']
    return image, [x0, x0 + width * r, y0, y0 + height * r]


def fig08():
    figure, panels = plt.subplots(1, 2, figsize=(11, 4.4),
                                  gridspec_kw={'width_ratios': [1, 2.4]})
    for axes, name, title in zip(panels, ('final_room_s1', 'final_wh_s1'), ('Кімната', 'Склад')):
        image, extent = read_pgm_map(name)
        axes.imshow(image, cmap='gray', extent=extent)
        axes.plot(0, 0, 'o', color=COLOR['corr'], markersize=4, label='точка старту')
        axes.set_title(title, fontsize=10)
        axes.set_xlabel('x, м')
        axes.set_ylabel('y, м')
        axes.grid(False)
    for colour, text in (('white', 'вільний простір'), ('black', 'перешкоди'),  # легенда сітки
                         ('#cccccc', 'невідома область')):
        panels[0].add_patch(plt.Rectangle((0, 0), 0, 0, facecolor=colour, edgecolor='#666666',
                                          linewidth=0.6, label=text))
    handles, labels = panels[0].get_legend_handles_labels()
    figure.legend(handles, labels, ncol=4, loc='upper center', bbox_to_anchor=(0.5, -0.01),
                  frameon=False)
    save(figure, 'fig08_maps')


def fig09(rows):
    """Побудувати рисунок 9: CPU і пам'ять процесів системи."""
    processes = ['ekf_filter_node', 'async_slam_toolbox_node', 'localization_slam_toolbox_node',
                 'sensor_monitor_node', 'map_manager_node']
    cpu, rss = defaultdict(list), defaultdict(list)
    for row in rows:
        per = defaultdict(list)
        with open(REPO / 'bags' / row['bag'] / 'resources.csv') as f:
            samples = list(csv.DictReader(f))
        first = samples[0]['wall_time'] if samples else None
        for s in samples:
            if s['process'] in processes and s['wall_time'] != first:
                per[s['process']].append((float(s['cpu_core_pct']), float(s['rss_mb'])))
        for p, values in per.items():
            cpu[p].append(np.mean([v[0] for v in values]))
            rss[p].append(np.max([v[1] for v in values]))
    present = [p for p in processes if cpu[p]]
    names = [PROCESS_LABEL[p] for p in present]
    core = np.array([np.mean(cpu[p]) for p in present])
    figure, (a1, a3) = plt.subplots(1, 2, figsize=(9, 3.6), sharey=True)
    rows_y = np.arange(len(present))
    for axes, values, label in ((a1, core, 'навантаження на процесор,\n% одного ядра'),
                                (a3, np.array([np.mean(rss[p]) for p in present]),
                                 "використання пам'яті (RSS), МіБ")):
        axes.barh(rows_y, values, color=COLOR['base'], alpha=0.8)
        axes.set_xlabel(label)
        axes.set_xlim(0, values.max() * 1.25)
        axes.grid(axis='y', visible=False)
        for k, v in enumerate(values):
            axes.text(v, k, ' ' + f'{v:.1f}'.replace('.', ','), ha='left', va='center',
                      fontsize=8)
    a1.set_yticks(rows_y)
    a1.set_yticklabels(names)
    a1.invert_yaxis()
    for axes in (a1, a3):
        axes.xaxis.set_major_formatter(FuncFormatter(decimal_comma))
    save(figure, 'fig09_resources', keep_x=True, keep_y=True)


def fig10(rows):
    per_seed = defaultdict(list)
    for r in rows:
        per_seed[int(r['seed'])].append(float(r['gyro_bias']))
    bias = np.array([np.mean(v) for v in per_seed.values()]) * 1e5
    figure, axes = plt.subplots(figsize=(7, 3.6))
    bins = np.arange(-25, 26, 5)
    axes.hist(bias, bins=bins, color=COLOR['base'], alpha=0.75, edgecolor='white',
              label='симуляція')
    x = np.linspace(-30, 30, 300)
    axes.plot(x, stats.norm.pdf(x, 0, 10) * len(bias) * 5, color=COLOR['corr'],
              label='модель (σ = 10⁻⁴ рад/с)')
    axes.set_xlabel('зміщення гіроскопа, 10⁻⁵ рад/с')
    axes.set_ylabel('кількість значень')
    axes.legend(loc='upper left')
    save(figure, 'fig10_gyro_bias')


def fig11(by):
    """Побудувати рисунок 11: ATE при 0.2 і 0.5 м/с."""
    slow = {r['seed']: r for r in by['room_loop']}
    fast = {r['seed']: r for r in by['room_loop_fast']}
    seeds = sorted(set(fast), key=int)
    if not seeds:
        return
    figure, axes = plt.subplots(figsize=(8, 4))
    for k, est in enumerate(('odom', 'base', 'corr')):
        x = np.array([3 * k, 3 * k + 1])
        for seed in seeds:
            pair = [float(slow[seed][f'{est}_ate_rmse']), float(fast[seed][f'{est}_ate_rmse'])]
            axes.plot(x, pair, color=COLOR[est], marker='o', markersize=4, linewidth=0.9,
                      alpha=0.85)
        axes.text(3 * k + 0.5, 0.97, capitalize(LABEL[est]), color=COLOR[est], ha='center',
                  va='top', transform=axes.get_xaxis_transform(), fontsize=10)
    axes.set_xticks([0, 1, 3, 4, 6, 7])
    axes.set_xticklabels(['0,2 м/с', '0,5 м/с'] * 3)
    axes.set_yscale('log')
    ticks = [0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0]
    axes.set_yticks(ticks)
    axes.set_yticklabels([decimal_comma(t, None) for t in ticks])
    axes.yaxis.set_minor_formatter(FuncFormatter(lambda *_: ''))
    axes.set_ylabel('ATE, м')
    axes.set_xlabel('швидкість руху')
    axes.set_ylim(0.01, 2.5)
    axes.set_xlim(-0.9, 7.9)
    save(figure, 'fig11_speed_ate', keep_x=True)


def main():
    rows, by = load_runs()
    fig01(by)
    fig02(by)
    fig03(by)
    fig04(by)
    fig05(by)
    fig06(by)
    fig07(by)
    fig08()
    fig09(rows)
    fig10(rows)
    fig11(by)


if __name__ == '__main__':
    main()
