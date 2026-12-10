#!/usr/bin/env python3
"""查看实录 bag 里的动态障碍物轨迹（/map_builder/dynamic_obstacles），用来挑选测试用的轨迹。

用法（容器内）：python3 bag_tracks.py <bag目录> [--out 图片路径] [--min-length 0.5]
宿主机上用 sim_bringup/tools/bag_tracks.sh，会自动进入容器执行。

输出：
  1. 终端表格：每条轨迹（cluster_id）的出现时刻、持续时间、帧数、起点、终点、走过的路程、尺寸、感知给的速度；
  2. 一张图：把轨迹画在我们的规划地图上（编号标在起点，箭头为行走方向）；
  3. 坐标检查：轨迹点落在我们地图可通行区域的比例。比例很低说明 bag 的坐标和我们的地图对不上，
     这时轨迹放进仿真会出现在墙里或地图外，需要在场景里用 shift 平移，或换一个包。
"""
import argparse
import math
import os
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rosbag2_py  # noqa: E402
import yaml  # noqa: E402
from mapping_interfaces.msg import ObstacleArray  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402

TOPIC = '/map_builder/dynamic_obstacles'
MAPS_DIR = Path(os.environ.get('SIM_MAPS_DIR', Path(__file__).resolve().parents[2] / 'resource/simulation/pa001'))
MAP_YAML = MAPS_DIR / 'map.yaml'
plt.rcParams['font.family'] = ['Noto Serif CJK SC', 'Noto Serif CJK JP', 'DejaVu Sans']


def read_tracks(bag):
    meta = rosbag2_py.Info().read_metadata(str(bag), '')
    topics = {t.topic_metadata.name for t in meta.topics_with_message_count}
    if TOPIC not in topics:
        raise SystemExit(f'{bag} 里没有 {TOPIC}')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=meta.storage_identifier), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
    tracks, frames, t0 = {}, 0, None
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, ObstacleArray)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t <= 0:
            continue
        t0 = t if t0 is None else t0
        frames += 1
        if not msg.observation_valid:
            continue
        for o in msg.obstacles:
            tracks.setdefault(o.cluster_id, []).append(
                (t - t0, o.bbox_center.x, o.bbox_center.y, o.dimensions.x, o.dimensions.y, o.dimensions.z,
                 math.hypot(o.velocity.x, o.velocity.y) if o.velocity_known else float('nan')))
    return tracks, frames


def load_map():
    m = yaml.safe_load(open(MAP_YAML))
    res, (cx, cy), nx, ny = m['resolution'], m['center'], m['size']['nx'], m['size']['ny']
    layers = m['size']['layers']
    trav = np.fromfile(MAP_YAML.with_suffix('.bin'), '<f4')[:4 * layers * nx * ny].reshape(4, layers, nx, ny)[3, 0]
    return trav, res, cx - (nx // 2) * res, cy - (ny // 2) * res, nx, ny


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--out', help='图片路径，默认为 bag 目录旁边的 <bag名>_tracks.png')
    ap.add_argument('--min-length', type=float, default=0.5, help='路程短于此值（m）的轨迹视为噪声，图上画成灰点')
    args = ap.parse_args()
    bag = Path(args.bag).resolve()
    out = Path(args.out) if args.out else bag.parent / f'{bag.name}_tracks.png'
    tracks, frames = read_tracks(bag)
    trav, res, x0, y0, nx, ny = load_map()

    def drivable(x, y):
        ix, iy = int(round((x - x0) / res)), int(round((y - y0) / res))
        return 0 <= ix < nx and 0 <= iy < ny and trav[ix, iy] < 49.9

    print(f'bag：{bag}\n障碍物消息 {frames} 帧，轨迹 {len(tracks)} 条（路程 ≥ {args.min_length} m 的标 ★，适合用来测试）\n')
    print(f'  {"编号":>6}  {"出现(s)":>7}  {"持续(s)":>7}  {"帧数":>4}  {"起点 (x, y)":>16}  {"终点 (x, y)":>16}  {"路程(m)":>7}  {"尺寸 长×宽×高(m)":>16}  {"速度(m/s)":>8}')
    on_map = total = 0
    for cid, tr in sorted(tracks.items(), key=lambda kv: kv[1][0][0]):
        length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(tr, tr[1:]))
        med = lambda k: sorted(p[k] for p in tr)[len(tr) // 2]  # noqa: E731
        speeds = sorted(p[6] for p in tr if p[6] == p[6])
        speed = f'{speeds[len(speeds) // 2]:.2f}' if speeds else '—'
        star = '★' if length >= args.min_length else ' '
        print(f'{star} {cid:>6}  {tr[0][0]:7.1f}  {tr[-1][0] - tr[0][0]:7.1f}  {len(tr):4d}  ({tr[0][1]:6.2f},{tr[0][2]:6.2f})  '
              f'({tr[-1][1]:6.2f},{tr[-1][2]:6.2f})  {length:7.2f}  {med(3):.2f}×{med(4):.2f}×{med(5):.2f}       {speed:>8}')
        on_map += sum(drivable(p[1], p[2]) for p in tr)
        total += len(tr)
    ratio = on_map / total if total else 0.0
    print(f'\n坐标检查：{on_map}/{total} 个轨迹点（{ratio:.0%}）落在我们地图的可通行区域。', end='')
    print('坐标与地图一致，可以直接用。' if ratio >= 0.8 else '比例偏低：bag 的坐标可能与我们的地图不一致，看图确认，必要时在场景里用 shift 平移。')

    img = np.full((ny, nx, 3), 1.0)
    img[(trav < 49.9).T] = (0.86, 0.95, 0.86)
    img[(trav >= 49.9).T] = (0.55, 0.55, 0.55)
    fig, ax = plt.subplots(figsize=(30, 12), dpi=90)
    ax.imshow(img, origin='lower', extent=[x0 - res / 2, x0 + (nx - .5) * res, y0 - res / 2, y0 + (ny - .5) * res], interpolation='nearest')
    for cid, tr in tracks.items():
        xs, ys = [p[1] for p in tr], [p[2] for p in tr]
        length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(tr, tr[1:]))
        if length < args.min_length or len(tr) < 2:
            ax.plot(xs, ys, '.', color='#999999', ms=4)
            continue
        line, = ax.plot(xs, ys, '-o', ms=3, lw=2)
        ax.annotate(f'{cid}（{tr[0][0]:.0f}s）', (xs[0], ys[0]), fontsize=12, color=line.get_color(), xytext=(4, 6), textcoords='offset points')
        ax.annotate('', xy=(xs[-1], ys[-1]), xytext=(xs[-2], ys[-2]), arrowprops=dict(arrowstyle='->', lw=2, color=line.get_color()))
    ax.set_aspect('equal')
    ax.set_xticks(np.arange(math.floor(x0), x0 + nx * res + 1, 5))
    ax.set_yticks(np.arange(math.floor(y0), y0 + ny * res + 1, 2))
    ax.grid(alpha=.35)
    ax.set_title(f'{bag.name}：动态障碍物轨迹（标注：编号（出现时刻），箭头为行走方向；灰点为很短的轨迹，多半是噪声）', fontsize=15)
    plt.tight_layout()
    plt.savefig(out)
    print(f'轨迹图：{out}')


if __name__ == '__main__':
    main()
