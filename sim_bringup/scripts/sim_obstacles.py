#!/usr/bin/env python3
"""仿真障碍物场景（只在本地仿真使用）：只给出障碍物真值，感知输出由 sim_perception.py 按实车规则生成。

按 config/sim_obstacles.yaml 的场景，根据车的位置触发"行人"长方体：走到停留点 → 停留 →（可选）原路返回并消失；
或者一路走到终点后消失（对向行人）。行走中前方被车挡住（距离小于 yield_distance）时停下等待，车让开后再走。
另一种障碍物来自实录 bag（bag + tracks）：车到触发位置后，按录制的相对时间回放所选轨迹（位置、尺寸、速度、丢帧都与实录一致），播完消失。
start 与 stop 相同的障碍物出现后一直不动，相当于新放的箱子（地图里没有的静态障碍）。
障碍物真值（位置、尺寸、速度）发到 /sim/obstacles_truth，由 sim_perception.py 像实车感知一样
划分动静（走着的人发动态框，停住的人和箱子进静态点云）后发布 /map_builder/* 话题。

发布：
  /sim/obstacles_truth            mapping_interfaces/ObstacleArray，frame world，障碍物真值（10 Hz）
  /sim/obstacles                  visualization_msgs/MarkerArray，RViz 显示障碍物真实位置和名字
同时计算车身（robot.yaml 的长方体，不含安全余量）到每个障碍物的最小水平距离；车身与障碍物重叠时报警。
节点退出（Ctrl+C）时打印汇总：各障碍物触发时刻、与车的最小距离、车在挡路障碍前停了多久。
"""
import math
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Point
from mapping_interfaces.msg import Obstacle, ObstacleArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from visualization_msgs.msg import Marker, MarkerArray


def rect_corners(cx, cy, yaw, front, rear, half_width):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * u - s * v, cy + s * u + c * v) for u, v in ((front, half_width), (-rear, half_width), (-rear, -half_width), (front, -half_width))]


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    t = 0.0 if n < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def inside(p, poly):
    sign = None
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if sign is None:
            sign = cross >= 0
        elif (cross >= 0) != sign:
            return False
    return True


def poly_dist(p1, p2):
    """两个凸多边形的距离；重叠为 0。"""
    if any(inside(p, p2) for p in p1) or any(inside(p, p1) for p in p2):
        return 0.0
    d = math.inf
    for P, Q in ((p1, p2), (p2, p1)):
        for p in P:
            for i in range(len(Q)):
                d = min(d, seg_dist(p, Q[i], Q[(i + 1) % len(Q)]))
    return d


class Walker:
    """一个场景障碍物：waiting → walking_in → holding → returning → gone（walk_through 走到终点直接 gone）。"""

    def __init__(self, idx, cfg):
        self.idx = idx
        self.name = cfg['name']
        self.size = [float(v) for v in cfg['size']]
        self.start = [float(v) for v in cfg['start']]
        self.stop = [float(v) for v in cfg['stop']]
        self.speed = float(cfg['speed'])
        self.trigger_x = float(cfg['trigger_robot_x_below'])
        self.mode = cfg.get('mode', 'stay')
        if self.mode not in ('stay', 'block_then_return', 'walk_through'):
            raise ValueError(f'{self.name}：未知 mode {self.mode}')
        self.hold_after_stop = float(cfg.get('hold_after_robot_stopped', 8.0))
        self.max_hold = float(cfg.get('max_hold', 30.0))
        self.state = 'waiting'
        self.pos = list(self.start)
        self.t_state = None             # 进入当前状态的时刻
        self.t_robot_stopped = None     # 停留期间车停稳的时刻
        self.min_dist = math.inf
        self.events = []
        self.robot_stop_duration = 0.0  # 停留期间车停着的总时长
        self.yielding = False           # 正在给车让路（停下等待）

    def visible(self):
        return self.state in ('walking_in', 'holding', 'returning')

    def next_pos(self, target, dt):
        """往 target 走 dt 秒后的位置（不改变当前位置）。"""
        dx, dy = target[0] - self.pos[0], target[1] - self.pos[1]
        d = math.hypot(dx, dy)
        step = self.speed * dt
        if d <= step:
            return list(target)
        return [self.pos[0] + dx / d * step, self.pos[1] + dy / d * step]

    def move_towards(self, target, dt):
        self.pos = self.next_pos(target, dt)
        return self.pos == list(target)


def load_bag_frames(path, track_ids):
    """读 bag 的 /map_builder/dynamic_obstacles，取所选轨迹出现的时间段：[(相对时间 s, [所选障碍物])]。
    这段时间内没检测到所选轨迹的帧保留为空帧（实录里的丢帧），observation_valid 为 false 的帧也视为空帧。"""
    import rosbag2_py
    meta = rosbag2_py.Info().read_metadata(str(path), '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=meta.storage_identifier), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/map_builder/dynamic_obstacles']))
    frames = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, ObstacleArray)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t <= 0:
            continue
        chosen = [o for o in msg.obstacles if o.cluster_id in track_ids] if msg.observation_valid else []
        frames.append((t, chosen))
    seen = [t for t, chosen in frames if chosen]
    if not seen:
        raise ValueError(f'{path} 中找不到轨迹 {sorted(track_ids)}（先用 bag_tracks.sh 查看有哪些编号）')
    first, last = min(seen), max(seen)
    return [(t - first, chosen) for t, chosen in frames if first <= t <= last]


class BagTrack:
    """来自实录 bag 的障碍物：waiting → playing → gone。"""

    def __init__(self, idx, cfg, root):
        self.idx = idx
        self.name = cfg['name']
        path = Path(cfg['bag'])
        path = path if path.is_absolute() else root / path
        self.track_ids = {int(t) for t in cfg['tracks']}
        self.trigger_x = float(cfg['trigger_robot_x_below'])
        self.shift = [float(v) for v in cfg.get('shift', [0.0, 0.0])]
        self.time_scale = float(cfg.get('time_scale', 1.0))
        if self.time_scale <= 0:
            raise ValueError(f'{self.name}：time_scale 必须大于 0')
        self.frames = load_bag_frames(path, self.track_ids)
        self.duration = self.frames[-1][0] / self.time_scale
        self.state = 'waiting'
        self.t_state = None
        self.current = []               # 当前帧的障碍物
        self.min_dist = math.inf
        self.events = []
        self.robot_stop_duration = 0.0  # 播放期间车停着的总时长

    def visible(self):
        return self.state == 'playing'

    def update(self, now):
        """播放到 now 时刻；返回是否刚播完。"""
        elapsed = (now - self.t_state) * self.time_scale
        frame = None
        for t, chosen in self.frames:
            if t > elapsed:
                break
            frame = chosen
        self.current = frame or []
        return elapsed > self.frames[-1][0] + 0.3

    def boxes(self):
        """[(位置 x, y, z, 尺寸, 速度 vx, vy, cluster_id)]，已加平移、速度按播放速度缩放。"""
        out = []
        for o in self.current:
            p, d, v = o.bbox_center, o.dimensions, o.velocity
            out.append((p.x + self.shift[0], p.y + self.shift[1], p.z, (d.x, d.y, d.z),
                        v.x * self.time_scale if o.velocity_known else 0.0,
                        v.y * self.time_scale if o.velocity_known else 0.0, o.cluster_id, o.velocity_known))
        return out


class SimObstacles(Node):
    def __init__(self):
        super().__init__('sim_obstacles')
        config = self.declare_parameter('config', '').value
        robot_config = self.declare_parameter('robot_config', '').value
        cfg = yaml.safe_load(open(config))
        robot = yaml.safe_load(Path(robot_config).read_text())
        robot_type = self.declare_parameter('robot_type', 'T01PA001').value
        geo = (robot['robots'][robot_type] if 'robots' in robot else robot)['geometry']
        self.body = (geo['front_extent'], geo['rear_extent'], geo['half_width'])
        self.base_height = geo['base_height']
        self.stopped_speed = float(cfg.get('robot_stopped_speed', 0.02))
        self.yield_distance = float(cfg.get('yield_distance', 0.5))
        root = Path(self.declare_parameter('project_root', '/home/agx/Hfun_Navi').value)
        self.walkers, self.bag_tracks = [], []
        for i, c in enumerate(cfg.get('obstacles', [])):
            (self.bag_tracks.append(BagTrack(i, c, root)) if 'bag' in c else self.walkers.append(Walker(i, c)))
        self.pub = self.create_publisher(ObstacleArray, '/sim/obstacles_truth', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/sim/obstacles', 10)
        self.create_subscription(Odometry, '/robot/odom', self.on_odom, 10)
        self.odom = None
        self.slow_since = None
        self.last = None
        self.create_timer(1.0 / float(cfg.get('publish_rate', 10.0)), self.tick)
        names = '、'.join([f'{w.name}（车 x < {w.trigger_x:g} 时出发）' for w in self.walkers] +
                          [f'{b.name}（实录轨迹 {sorted(b.track_ids)}，{b.duration:.1f} s，车 x < {b.trigger_x:g} 时开始）' for b in self.bag_tracks])
        self.get_logger().info(f'障碍物场景：{names}')

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (p.x, p.y, p.z, yaw, msg.twist.twist.linear.x)

    def log(self, w, now, text):
        line = f'[{w.name}] {text}'
        w.events.append((now, text))
        self.get_logger().info(line)

    def robot_stopped(self, now):
        return self.slow_since is not None and now - self.slow_since >= 0.5

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0 or self.odom is None:
            return
        dt = 0.0 if self.last is None else min(0.5, max(0.0, now - self.last))
        self.last = now
        rx, ry, rz, ryaw, rv = self.odom
        if abs(rv) < self.stopped_speed:
            self.slow_since = self.slow_since if self.slow_since is not None else now
        else:
            self.slow_since = None
        body = rect_corners(rx, ry, ryaw, *self.body)

        for w in self.walkers:
            if w.state == 'waiting' and rx < w.trigger_x:
                w.state, w.t_state = 'walking_in', now
                self.log(w, now, f'触发：车在 ({rx:.2f}, {ry:.2f})，从 ({w.start[0]:g}, {w.start[1]:g}) 走向 ({w.stop[0]:g}, {w.stop[1]:g})')
            elif w.state in ('walking_in', 'returning') and self.give_way(w, body, w.stop if w.state == 'walking_in' else w.start, dt, now, rx, ry):
                pass   # 被车挡住，原地等待
            elif w.state == 'walking_in' and w.move_towards(w.stop, dt):
                if w.mode == 'walk_through':
                    w.state, w.t_state = 'gone', now
                    self.log(w, now, f'走到终点并消失，车在 ({rx:.2f}, {ry:.2f})')
                else:
                    w.state, w.t_state = 'holding', now
                    self.log(w, now, f'到达停留点，车在 ({rx:.2f}, {ry:.2f})，距离 {poly_dist(body, self.box(w)):.2f} m')
            elif w.state == 'holding':
                if self.robot_stopped(now):
                    w.robot_stop_duration += dt
                    if w.t_robot_stopped is None:
                        w.t_robot_stopped = now
                        self.log(w, now, f'车已停稳在 ({rx:.2f}, {ry:.2f})，距离 {poly_dist(body, self.box(w)):.2f} m')
                if w.mode == 'block_then_return':
                    held = now - w.t_state
                    if (w.t_robot_stopped is not None and now - w.t_robot_stopped >= w.hold_after_stop) or held >= w.max_hold:
                        w.state, w.t_state = 'returning', now
                        why = f'车停稳后已等 {w.hold_after_stop:g} s' if w.t_robot_stopped is not None else f'车一直没停稳，已停留 {held:.1f} s'
                        self.log(w, now, f'{why}，原路返回')
            elif w.state == 'returning' and w.move_towards(w.start, dt):
                w.state, w.t_state = 'gone', now
                self.log(w, now, '已返回出发点并消失')
            if w.visible():
                d = poly_dist(body, self.box(w))
                if d < w.min_dist:
                    w.min_dist = d
                if d <= 0.0:
                    self.get_logger().warn(f'[{w.name}] 车身与障碍物重叠！车在 ({rx:.2f}, {ry:.2f})', throttle_duration_sec=1.0)

        for b in self.bag_tracks:
            if b.state == 'waiting' and rx < b.trigger_x:
                b.state, b.t_state = 'playing', now
                self.log(b, now, f'开始回放：车在 ({rx:.2f}, {ry:.2f})')
            elif b.state == 'playing':
                if b.update(now):
                    b.state, b.current = 'gone', []
                    self.log(b, now, f'回放结束并消失，车在 ({rx:.2f}, {ry:.2f})')
                elif self.robot_stopped(now):
                    b.robot_stop_duration += dt
            for x, y, _, size, *_ in b.boxes():
                d = poly_dist(body, rect_corners(x, y, 0.0, size[0] / 2, size[0] / 2, size[1] / 2))
                b.min_dist = min(b.min_dist, d)
                if d <= 0.0:
                    self.get_logger().warn(f'[{b.name}] 车身与障碍物重叠！车在 ({rx:.2f}, {ry:.2f})', throttle_duration_sec=1.0)

        ground = rz - self.base_height
        msg = ObstacleArray()
        msg.header.frame_id = 'world'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.observation_valid = True
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for w in self.walkers:
            if not w.visible():
                continue
            o = Obstacle()
            o.cluster_id = w.idx + 1
            o.classification = Obstacle.UNKNOWN   # 真值不分动静，由 sim_perception 判定
            o.centroid = Point(x=w.pos[0], y=w.pos[1], z=ground + w.size[2] / 2)
            o.bbox_center = o.centroid
            o.dimensions.x, o.dimensions.y, o.dimensions.z = w.size
            moving = w.state in ('walking_in', 'returning')
            o.velocity_known = True
            if moving:
                target = w.stop if w.state == 'walking_in' else w.start
                d = math.hypot(target[0] - w.pos[0], target[1] - w.pos[1]) or 1.0
                o.velocity.x = w.speed * (target[0] - w.pos[0]) / d
                o.velocity.y = w.speed * (target[1] - w.pos[1]) / d
            o.observations = 10
            o.point_count = 100
            msg.obstacles.append(o)
            for k, (mtype, z_off) in enumerate(((Marker.CUBE, 0.0), (Marker.TEXT_VIEW_FACING, w.size[2] / 2 + 0.3))):
                m = Marker()
                m.header = msg.header
                m.ns, m.id, m.type, m.action = 'sim_obstacles', w.idx * 2 + k, mtype, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = w.pos[0], w.pos[1], ground + w.size[2] / 2 + z_off
                m.pose.orientation.w = 1.0
                if mtype == Marker.CUBE:
                    m.scale.x, m.scale.y, m.scale.z = w.size
                    m.color.r, m.color.g, m.color.b, m.color.a = 0.6, 0.2, 0.8, 0.6
                else:
                    m.scale.z = 0.35
                    m.text = f'{w.name}（{ {"walking_in": "走入", "holding": "停留", "returning": "返回"}[w.state] }）'
                    m.color.r = m.color.g = m.color.b = 0.1
                    m.color.a = 1.0
                markers.markers.append(m)
        for b in self.bag_tracks:
            for k, (x, y, z, size, vx, vy, cid, known) in enumerate(b.boxes()):
                o = Obstacle()
                o.cluster_id = 10000 * (b.idx + 1) + cid      # 避免与仿真行人的编号重复
                o.classification = Obstacle.UNKNOWN   # 真值不分动静，由 sim_perception 判定
                o.centroid = Point(x=x, y=y, z=z)
                o.bbox_center = o.centroid
                o.dimensions.x, o.dimensions.y, o.dimensions.z = size
                o.velocity_known = known
                o.velocity.x, o.velocity.y = vx, vy
                o.observations = 10
                o.point_count = 100
                msg.obstacles.append(o)
                for j, (mtype, z_off) in enumerate(((Marker.CUBE, 0.0), (Marker.TEXT_VIEW_FACING, size[2] / 2 + 0.3))):
                    m = Marker()
                    m.header = msg.header
                    m.ns, m.id, m.type, m.action = 'sim_bag_obstacles', 1000 * b.idx + 2 * k + j, mtype, Marker.ADD
                    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z + z_off
                    m.pose.orientation.w = 1.0
                    if mtype == Marker.CUBE:
                        m.scale.x, m.scale.y, m.scale.z = size
                        m.color.r, m.color.g, m.color.b, m.color.a = 0.95, 0.45, 0.1, 0.6
                    else:
                        m.scale.z = 0.35
                        m.text = f'{b.name}（实录 {cid}）'
                        m.color.r = m.color.g = m.color.b = 0.1
                        m.color.a = 1.0
                    markers.markers.append(m)
        self.pub.publish(msg)
        self.marker_pub.publish(markers)

    def box(self, w, pos=None):
        pos = w.pos if pos is None else pos
        return rect_corners(pos[0], pos[1], 0.0, w.size[0] / 2, w.size[0] / 2, w.size[1] / 2)

    def give_way(self, w, body, target, dt, now, rx, ry):
        """像真实的人一样给车让路：下一步会离车身小于 yield_distance 且更近时，原地等待。返回是否在等待。"""
        here = poly_dist(body, self.box(w))
        nxt = poly_dist(body, self.box(w, w.next_pos(target, dt)))
        blocked = nxt < self.yield_distance and nxt < here
        if blocked and not w.yielding:
            self.log(w, now, f'被车挡住，停下等待（车在 ({rx:.2f}, {ry:.2f})，距离 {here:.2f} m）')
        elif not blocked and w.yielding:
            self.log(w, now, f'车已让开，继续走（距离 {here:.2f} m）')
        w.yielding = blocked
        return blocked

    def summary(self):
        lines = ['==== 动态障碍物测试汇总 ====']
        for w in self.walkers + self.bag_tracks:
            lines.append(f'[{w.name}] 最终状态 {w.state}；与车身最小距离 '
                         + ('未出现' if math.isinf(w.min_dist) else f'{w.min_dist:.2f} m' + ('（发生重叠！）' if w.min_dist <= 0 else ''))
                         + f'；障碍物停留或回放期间车停着 {w.robot_stop_duration:.1f} s')
            for t, text in w.events:
                lines.append(f'    t={t:.1f}  {text}')
        return '\n'.join(lines)


def main():
    rclpy.init()
    node = SimObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print(node.summary(), flush=True)
        try:   # launch 关闭时可能再收到一次 SIGINT，汇总已打印，忽略即可
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
