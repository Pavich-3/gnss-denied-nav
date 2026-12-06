#!/usr/bin/env python3
"""
Перетворити дампи вікон X (xwd, наприклад знімки RViz) у PNG.

xwd знімає одне вікно за заголовком (`xwd -name gnssd_nav2_rviz -out shot.xwd`), але
на цій машині немає чим конвертувати його формат. Формат простий (заголовок
big-endian, назва вікна, таблиця кольорів, пікселі); обробляється лише TrueColor 24/32 біт.

Запуск інтерпретатором Python з venv evo (numpy + matplotlib):
  ~/.venvs/evo/bin/python src/gnssd_tools/scripts/xwd_to_png.py docs/nav2_demo/*.xwd
Записує <file>.png поряд з кожним <file>.xwd.
"""

import argparse
from pathlib import Path
import struct

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402  (лише після matplotlib.use)
import numpy as np  # noqa: E402

FIELDS = ('header_size', 'file_version', 'pixmap_format', 'pixmap_depth', 'width', 'height',
          'xoffset', 'byte_order', 'bitmap_unit', 'bitmap_bit_order', 'bitmap_pad',
          'bits_per_pixel', 'bytes_per_line', 'visual_class', 'red_mask', 'green_mask',
          'blue_mask', 'bits_per_rgb', 'colormap_entries', 'ncolors', 'window_width',
          'window_height', 'window_x', 'window_y', 'window_border_width')
COLOR_ENTRY = 12   # байтів на один XWDColor


def channel(pixels, mask):
    """Виділити один 8-бітний канал кольору за маскою."""
    shift = (mask & -mask).bit_length() - 1
    return ((pixels & mask) >> shift).astype(np.uint8)


def convert(path):
    data = Path(path).read_bytes()
    header = dict(zip(FIELDS, struct.unpack('>25I', data[:100])))
    if header['bits_per_pixel'] not in (24, 32):
        raise SystemExit(f'{path}: {header["bits_per_pixel"]} bits per pixel not supported')
    start = header['header_size'] + header['ncolors'] * COLOR_ENTRY
    width, height = header['width'], header['height']
    rows = np.frombuffer(data[start:start + height * header['bytes_per_line']], dtype=np.uint8)
    rows = rows.reshape(height, header['bytes_per_line'])
    step = header['bits_per_pixel'] // 8
    raw = rows[:, :width * step].reshape(height, width, step).astype(np.uint32)
    if header['byte_order'] == 0:         # LSBFirst (молодший байт першим)
        pixels = sum(raw[:, :, k] << (8 * k) for k in range(step))
    else:
        pixels = sum(raw[:, :, k] << (8 * (step - 1 - k)) for k in range(step))
    image = np.dstack([channel(pixels, header[f'{c}_mask']) for c in ('red', 'green', 'blue')])
    out = Path(path).with_suffix('.png')
    plt.imsave(out, image)
    return out, width, height


def main():
    parser = argparse.ArgumentParser(description='xwd window dumps -> PNG')
    parser.add_argument('files', nargs='+')
    for path in parser.parse_args().files:
        out, width, height = convert(path)
        print(f'{path} -> {out} ({width} x {height})')


if __name__ == '__main__':
    main()
