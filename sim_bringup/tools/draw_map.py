#!/usr/bin/env python3
"""把阿克曼仿真规划地图画成带坐标网格的图片，用于选起终点、看路线、安排测试障碍物位置。

用法（容器内，需要 numpy、matplotlib；宿主机上用 docker exec，见 doc/使用手册.md）：
  python3 sim_bringup/tools/draw_map.py [--route 路线.csv] [--point=x,y,名字 ...] [--xlim=-19,17 --ylim=-6,10] [--out map.png]
  （负数开头的值要用"="连写，例如 --point=-15,1,终点）

  --route   plan_test --out 输出的 CSV（x,y,z,yaw），画成蓝线，每 5 m 标一次路程
  --point   标记点，可重复，例如 --point 12,4,起点 --point -15,1,终点
  --xlim/--ylim  只画这一块（默认整张地图）
图例：浅绿 可通行地面，灰 墙/障碍/过不去，白 未知，红点 高度在车身范围内的障碍点；细网格 1 m，粗网格 5 m。
"""
import argparse
import csv
import math
import os
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

MAPS = Path(__file__).resolve().parents[2] / 'resource/simulation/pa001'
plt.rcParams['font.family'] = ['Noto Serif CJK SC', 'Noto Serif CJK JP', 'DejaVu Sans']


def pair(text):
    a, b = (float(v) for v in text.split(','))
    return a, b


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--route')
    ap.add_argument('--point', action='append', default=[])
    ap.add_argument('--xlim', type=pair)
    ap.add_argument('--ylim', type=pair)
    ap.add_argument('--out', default='map.png')
    args = ap.parse_args()

    m = yaml.safe_load(open(MAPS / 'map.yaml'))
    res, (cx, cy) = m['resolution'], m['center']
    nx, ny, layers = m['size']['nx'], m['size']['ny'], m['size']['layers']
    data = np.fromfile(MAPS / 'map.bin', '<f4')
    grid = data[:4 * layers * nx * ny].reshape(4, layers, nx, ny)
    trav, ground = grid[3, 0], grid[1, 0]
    obstacles = data[4 * layers * nx * ny:].reshape(-1, 3)
    x0, y0 = cx - (nx // 2) * res, cy - (ny // 2) * res

    img = np.full((ny, nx, 3), 1.0)
    img[(trav < 49.9).T] = (0.86, 0.95, 0.86)
    img[(trav >= 49.9).T] = (0.55, 0.55, 0.55)
    xlim = args.xlim or (x0, x0 + nx * res)
    ylim = args.ylim or (y0, y0 + ny * res)
    aspect = (ylim[1] - ylim[0]) / (xlim[1] - xlim[0])
    fig, ax = plt.subplots(figsize=(24, min(max(24 * aspect, 6), 30) + 1.5), dpi=90)
    ax.imshow(img, origin='lower', extent=[x0 - res / 2, x0 + (nx - .5) * res, y0 - res / 2, y0 + (ny - .5) * res], interpolation='nearest')
    g = np.nanmedian(ground)
    sel = (obstacles[:, 2] > g + 0.1) & (obstacles[:, 2] < g + 1.7)
    ax.scatter(obstacles[sel, 0], obstacles[sel, 1], s=0.3, c='#c0392b', linewidths=0)

    if args.route:
        route = [(float(r[0]), float(r[1])) for r in list(csv.reader(open(args.route)))[1:]]
        xs, ys = zip(*route)
        arc = [0.0]
        for a, b in zip(route, route[1:]):
            arc.append(arc[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        ax.plot(xs, ys, color='#1565c0', lw=3, label=f'路线 {arc[-1]:.1f} m')
        for s in range(0, int(arc[-1]) + 1, 5):
            i = min(range(len(arc)), key=lambda k: abs(arc[k] - s))
            ax.annotate(f'{s} m', (xs[i], ys[i]), fontsize=12, color='#1565c0', xytext=(4, 6), textcoords='offset points')
        ax.legend(loc='upper left', fontsize=13)
    for p in args.point:
        x, y, *name = p.split(',')
        ax.plot(float(x), float(y), 'o', ms=12, color='#d81b60')
        ax.annotate(name[0] if name else f'({x}, {y})', (float(x), float(y)), fontsize=14, xytext=(8, 8), textcoords='offset points')

    ax.set_xticks(np.arange(math.floor(xlim[0] / 5) * 5, xlim[1] + 1, 5))
    ax.set_yticks(np.arange(math.floor(ylim[0] / 5) * 5, ylim[1] + 1, 5))
    ax.set_xticks(np.arange(math.floor(xlim[0]), xlim[1] + 1, 1), minor=True)
    ax.set_yticks(np.arange(math.floor(ylim[0]), ylim[1] + 1, 1), minor=True)
    ax.grid(which='major', color='#1f4e9a', lw=0.8, alpha=0.6)
    ax.grid(which='minor', color='#1f4e9a', lw=0.3, alpha=0.25)
    ax.tick_params(labelsize=13, top=True, labeltop=True, right=True, labelright=True)
    ax.set_xlim(*xlim)   # 放在设刻度之后：刻度超出范围时 matplotlib 会扩大坐标范围
    ax.set_ylim(*ylim)
    ax.set_aspect('equal')
    ax.set_title('规划地图（world 坐标）：浅绿 可通行，灰 墙/障碍，红点 障碍点；细线 1 m，粗线 5 m', fontsize=15)
    plt.tight_layout()
    plt.savefig(args.out)
    try:   # 容器以 root 运行：图片改回工程目录的属主
        st = MAPS.stat()
        os.chown(args.out, st.st_uid, st.st_gid)
    except OSError:
        pass
    print(f'图片：{Path(args.out).resolve()}')


if __name__ == '__main__':
    main()
