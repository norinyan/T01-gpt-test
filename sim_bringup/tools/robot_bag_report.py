#!/usr/bin/env python3
"""实车测试包报告：读 robot.sh record 录的 bag，按时间列出规划相关的关键信息。

用法（宿主机或容器均可，只需 python3，不依赖 ROS）：
  python3 sim_bringup/tools/robot_bag_report.py bags/<bag目录>

输出：
  1. 导航开关（/navigation/enabled）、全局状态、全局路径、局部状态的变化；
  2. 定位：坐标系、频率、每 2 s 的位置/朝向/速度，定位间隔 > 0.3 s 的时刻（丢帧）；
  3. /cmd_vel 非零段；
  4. 指令与实测对比（每 2 s）：速度 v、曲率 κ = w/v（指令、定位 w/v、位置几何），
     以及定位朝向与行驶方向的偏差。实测曲率 ÷ 指令曲率 即底盘角速度打折比例（robot.yaml 的 yaw_rate_gain）。
     注意：指令 w 已经除过 yaw_rate_gain，比较时乘回去（本脚本已乘，见 --gain）。
"""
import argparse
import math
import sqlite3
import struct
from pathlib import Path

NAMES = {0: 'IDLE', 1: 'PREPARING', 2: 'FOLLOWING', 3: 'ARRIVED', 4: 'BLOCKED', 5: 'FAILED'}
wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi  # noqa: E731


class Reader:
    """最小的 CDR 解码（小端），够读这里用到的几种消息。"""

    def __init__(self, data):
        self.b, self.o = data, 4

    def align(self, n):
        self.o += (-(self.o - 4)) % n

    def u8(self):
        v = self.b[self.o]
        self.o += 1
        return v

    def _num(self, fmt, n):
        self.align(n)
        v = struct.unpack_from(fmt, self.b, self.o)[0]
        self.o += n
        return v

    def u32(self): return self._num('<I', 4)
    def i32(self): return self._num('<i', 4)
    def f32(self): return self._num('<f', 4)
    def f64(self): return self._num('<d', 8)

    def string(self):
        n = self.u32()
        v = self.b[self.o:self.o + n - 1].decode('utf-8', 'replace')
        self.o += n
        return v

    def header(self):
        sec, ns = self.i32(), self.u32()
        return sec + ns * 1e-9, self.string()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', help='bag 目录或其中的 .db3 文件')
    ap.add_argument('--gain', type=float, default=0.70, help='录包时 robot.yaml 的 yaw_rate_gain（默认 0.70）')
    args = ap.parse_args()
    path = Path(args.bag)
    db_file = path if path.suffix == '.db3' else next(path.glob('*.db3'), None)
    if db_file is None:
        raise SystemExit(f'{path} 里没有 .db3 文件')
    db = sqlite3.connect(f'file:{db_file}?mode=ro', uri=True)
    tid = {n: i for i, n in db.execute('select id, name from topics')}
    t0 = db.execute('select min(timestamp) from messages').fetchone()[0]

    def rows(topic):
        if topic not in tid:
            print(f'  （包里没有 {topic}）')
            return []
        return db.execute('select timestamp, data from messages where topic_id=? order by timestamp', (tid[topic],)).fetchall()

    T = lambda ts: (ts - t0) / 1e9  # noqa: E731
    print(f'bag：{db_file}（时间 t 从包的第一条消息算起，s）')

    print('\n== 导航开关 /navigation/enabled')
    last = None
    for ts, b in rows('/navigation/enabled'):
        if b[4] != last:
            print(f'  t={T(ts):7.2f}  enabled={bool(b[4])}')
            last = b[4]

    print('\n== 全局状态 /global_planning/status')
    for ts, b in rows('/global_planning/status'):
        print(f'  t={T(ts):7.2f}  {Reader(b).string()}')

    print('\n== 全局路径 /planning/global_path')
    for ts, b in rows('/planning/global_path'):
        r = Reader(b)
        r.header()
        pts = []
        for _ in range(r.u32()):
            r.header()
            x, y = r.f64(), r.f64()
            [r.f64() for _ in range(5)]
            pts.append((x, y))
        length = sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(pts, pts[1:]))
        ends = f'  ({pts[0][0]:.2f},{pts[0][1]:.2f}) → ({pts[-1][0]:.2f},{pts[-1][1]:.2f})' if pts else '  空路径（停车）'
        print(f'  t={T(ts):7.2f}  {len(pts)} 点，长 {length:.2f} m{ends}')

    print('\n== 局部状态 /local_planning/status（变化时）')
    last = None
    for ts, b in rows('/local_planning/status'):
        r = Reader(b)
        r.header()
        st, reason = r.u8(), r.string()
        r.i32(), r.u32()
        remaining, lateral = r.f32(), r.f32()
        if (st, reason) != last:
            print(f'  t={T(ts):7.2f}  {NAMES.get(st, st):9s} 剩余 {remaining:5.2f} m 横向 {lateral:6.3f}  {reason}')
            last = (st, reason)

    print('\n== 定位 /robot/odom')
    od = []   # t, x, y, yaw, v, w
    frames = None
    for ts, b in rows('/robot/odom'):
        r = Reader(b)
        _, frame = r.header()
        child = r.string()
        x, y, _z = r.f64(), r.f64(), r.f64()
        qx, qy, qz, qw = [r.f64() for _ in range(4)]
        [r.f64() for _ in range(36)]
        vx = r.f64()
        r.f64(), r.f64(), r.f64(), r.f64()
        wz = r.f64()
        frames = frames or (frame, child)
        od.append((T(ts), x, y, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)), vx, wz))
    if od:
        span = od[-1][0] - od[0][0]
        print(f'  {frames[0]} → {frames[1]}，约 {len(od) / span:.1f} Hz' if span > 0 else '')
        nxt = -1.0
        for t, x, y, th, v, w in od:
            if t >= nxt:
                print(f'  t={t:7.2f}  ({x:7.2f},{y:7.2f}) 朝向 {math.degrees(th):6.1f}°  v {v:5.2f}  w {w:6.3f}')
                nxt = t + 2
        moved = sum(math.hypot(q[1] - p[1], q[2] - p[2]) for p, q in zip(od, od[1:]))
        gaps = [(round(od[i][0], 1), round(od[i + 1][0] - od[i][0], 2)) for i in range(len(od) - 1) if od[i + 1][0] - od[i][0] > 0.3]
        print(f'  总行驶 {moved:.2f} m；定位间隔 > 0.3 s（时刻, 间隔）：{gaps or "无"}')

    print('\n== /cmd_vel 非零段')
    cmd = [(T(ts),) + struct.unpack_from('<6d', b, 4) for ts, b in rows('/cmd_vel')]
    start = None
    vmax = 0.0
    for t, vx, *_rest, wz in cmd:
        moving = abs(vx) > 1e-4 or abs(wz) > 1e-4
        if moving and start is None:
            start, vmax = t, 0.0
        if start is not None:
            vmax = max(vmax, vx)
            if not moving:
                print(f'  t={start:7.2f} ~ {t:7.2f}  最大 v {vmax:.2f}')
                start = None
    if start is not None:
        print(f'  t={start:7.2f} ~ 结束     最大 v {vmax:.2f}')

    if not od or not cmd:
        return
    print(f'\n== 指令 vs 实测（每 2 s；指令 w 已乘回 gain {args.gain}，即规划想要的曲率）')
    print('  时间段(s)      路程   指令 v  实测 v | 曲率 κ：指令   定位w/v  位置几何 | 实测/指令 | 朝向-行驶方向')
    a = math.floor(od[0][0])
    while a < od[-1][0]:
        seg = [o for o in od if a <= o[0] < a + 2]
        cs = [c for c in cmd if a <= c[0] < a + 2 and c[1] > 0.02]
        a += 2
        if len(seg) < 6 or not cs:
            continue
        ds = sum(math.hypot(q[1] - p[1], q[2] - p[2]) for p, q in zip(seg, seg[1:]))
        if ds < 0.15:
            continue
        v_cmd = sum(c[1] for c in cs) / len(cs)
        k_cmd = sum(c[6] * args.gain / c[1] for c in cs) / len(cs)
        k_odo = wrap(seg[-1][3] - seg[0][3]) / ds
        c0 = math.atan2(seg[3][2] - seg[0][2], seg[3][1] - seg[0][1])
        c1 = math.atan2(seg[-1][2] - seg[-4][2], seg[-1][1] - seg[-4][1])
        edge = sum(math.hypot(q[1] - p[1], q[2] - p[2]) for p, q in zip(seg[:4], seg[1:4]))
        edge += sum(math.hypot(q[1] - p[1], q[2] - p[2]) for p, q in zip(seg[-4:], seg[-3:]))
        k_geo = wrap(c1 - c0) / max(ds - edge / 2, 1e-6)
        course = math.atan2(seg[-1][2] - seg[0][2], seg[-1][1] - seg[0][1])
        yaw_mid = math.atan2(sum(math.sin(o[3]) for o in seg), sum(math.cos(o[3]) for o in seg))
        ratio = f'{k_odo / k_cmd:5.2f}' if abs(k_cmd) > 0.2 else '   — '
        print(f'  {a - 2:6.0f}~{a:<6.0f} {ds:5.2f} m  {v_cmd:5.2f}  {sum(o[4] for o in seg) / len(seg):5.2f} |'
              f'       {k_cmd:+.3f}   {k_odo:+.3f}   {k_geo:+.3f}  |   {ratio}   | {math.degrees(wrap(yaw_mid - course)):+5.1f}°')


if __name__ == '__main__':
    main()
