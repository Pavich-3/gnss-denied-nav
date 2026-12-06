#!/usr/bin/env python3
"""
Витягти траєкторію parent -> child з TF-повідомлень bag у файл формату TUM.

Деякі оцінки існують лише як TF (напр. map -> odom від slam_toolbox разом з
odom -> base_link від EKF). evo читає TF з bag лише через tf2_py з ROS, якого немає
у venv evo; цьому скрипту потрібні лише rosbags, numpy і scipy.

Як це працює:
  1. прочитати /tf і /tf_static, згрупувавши перетворення за ребрами parent -> child;
  2. знайти ланцюжок ребер від заданого батьківського кадру до дочірнього;
  3. для кожної мітки найактивнішого динамічного ребра взяти кожне ребро на цей
     момент (динамічні інтерполюються: зсув лінійно, поворот через slerp, без
     екстраполяції) і перемножити перетворення; у розриві, довшому за
     MAX_INTERPOLATION_GAP, утримується останнє значення (поки лідар вимкнено,
     корекція заморожена, а інтерполяція розмазала б наступну зміну на весь розрив);
  4. записати рядки "t x y z qx qy qz qw" (мітки в секундах).

Запуск інтерпретатором Python з venv evo:
  ~/.venvs/evo/bin/python src/gnssd_tools/scripts/tf_to_tum.py <bag> odom base_link out.tum
Далі, наприклад:
  ~/.venvs/evo/bin/evo_ape tum ground_truth.tum out.tum
"""

import argparse
from collections import defaultdict
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import get_typestore, Stores
from scipy.spatial.transform import Rotation, Slerp

MAX_INTERPOLATION_GAP = 1.0  # с; довші розриви утримуються, а не інтерполюються


class Edge:
    """Записані перетворення одного TF-ребра, відсортовані за часом."""

    def __init__(self, parent, child, static):
        self.parent = parent
        self.child = child
        self.static = static
        self.samples = []  # (час, зсув[3], кватерніон xyzw[4])

    def finish(self):
        """Відсортувати зразки й підготувати їх до інтерполяції."""
        latest_per_stamp = {}  # slam_toolbox повторює мітку map -> odom; лишається останній
        for sample in self.samples:
            latest_per_stamp[sample[0]] = sample
        self.samples = sorted(latest_per_stamp.values(), key=lambda sample: sample[0])
        self.times = np.array([s[0] for s in self.samples])
        self.translations = np.array([s[1] for s in self.samples])
        self.rotations = Rotation.from_quat([s[2] for s in self.samples])
        if not self.static and len(self.samples) > 1:
            self.slerp = Slerp(self.times, self.rotations)

    def lookup(self, t):
        """Повернути перетворення 4x4 на момент t або None поза записом."""
        if self.static:
            return to_matrix(self.translations[-1], self.rotations[-1])
        if t < self.times[0] or t > self.times[-1]:
            return None
        i = np.searchsorted(self.times, t, side='right') - 1
        if i + 1 < len(self.times) and self.times[i + 1] - self.times[i] > MAX_INTERPOLATION_GAP:
            return to_matrix(self.translations[i], self.rotations[i])  # заморожене: утримати
        translation = np.array([np.interp(t, self.times, self.translations[:, axis])
                                for axis in range(3)])
        return to_matrix(translation, self.slerp([t])[0])


def to_matrix(translation, rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation.as_matrix()
    matrix[:3, 3] = translation
    return matrix


def read_edges(bag_path):
    """Прочитати /tf і /tf_static у словник ребер."""
    edges = {}
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    with AnyReader([Path(bag_path)], default_typestore=typestore) as reader:
        connections = [c for c in reader.connections if c.topic in ('/tf', '/tf_static')]
        for connection, _, raw in reader.messages(connections=connections):
            message = reader.deserialize(raw, connection.msgtype)
            static = connection.topic == '/tf_static'
            for transform in message.transforms:
                key = (transform.header.frame_id, transform.child_frame_id)
                if key not in edges:
                    edges[key] = Edge(key[0], key[1], static)
                stamp = transform.header.stamp
                t = transform.transform.translation
                q = transform.transform.rotation
                edges[key].samples.append((stamp.sec + stamp.nanosec * 1e-9,
                                           (t.x, t.y, t.z), (q.x, q.y, q.z, q.w)))
    for edge in edges.values():
        edge.finish()
    return edges


def find_chain(edges, parent, child):
    """Знайти ланцюжок ребер від parent до child."""
    parent_of = defaultdict(list)
    for edge in edges.values():
        parent_of[edge.child].append(edge)

    chain = []
    frame = child
    while frame != parent:
        if not parent_of[frame]:
            raise SystemExit(f'No TF path from {parent} to {child} (stuck at {frame})')
        edge = parent_of[frame][0]
        chain.append(edge)
        frame = edge.parent
    chain.reverse()
    return chain


def main():
    parser = argparse.ArgumentParser(description='TF trajectory from a rosbag2 bag -> TUM file')
    parser.add_argument('bag', help='rosbag2 folder')
    parser.add_argument('parent', help='parent frame, e.g. odom or map')
    parser.add_argument('child', help='child frame, e.g. base_link')
    parser.add_argument('output', help='TUM file to write')
    args = parser.parse_args()

    edges = read_edges(args.bag)
    chain = find_chain(edges, args.parent, args.child)
    dynamic = [edge for edge in chain if not edge.static]
    if not dynamic:
        raise SystemExit('The chain has only static transforms; there is no trajectory')

    clock = max(dynamic, key=lambda edge: len(edge.times))  # вихідні часи: найчастіше ребро

    lines = []
    for t in clock.times:
        pose = np.eye(4)
        for edge in chain:
            transform = edge.lookup(t)
            if transform is None:  # якесь ребро ще не має даних на цей момент
                break
            pose = pose @ transform
        else:
            x, y, z = pose[:3, 3]
            qx, qy, qz, qw = Rotation.from_matrix(pose[:3, :3]).as_quat()
            lines.append(f'{t:.9f} {x:.9f} {y:.9f} {z:.9f} {qx:.9f} {qy:.9f} {qz:.9f} {qw:.9f}')

    with open(args.output, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    chain_text = ' -> '.join([chain[0].parent] + [edge.child for edge in chain])
    print(f'{chain_text}: {len(lines)} poses written to {args.output} '
          f'(time base: {clock.parent} -> {clock.child}, {len(clock.times)} stamps)')


if __name__ == '__main__':
    main()
