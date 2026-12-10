#!/usr/bin/env python3
"""仿真感知：按实车 local_mapping_node（mapping/local_mapping）的规则，发布与实车相同的障碍物话题（只在本地仿真使用）。

输入：
  obstacles.pcd           地图里的墙、柱子等：取雷达 15 m 内的点（实车静态话题里也包含这些地图上已有的东西）
  /sim/obstacles_truth    sim_obstacles.py 发的仿真障碍物真值（行人、新放的箱子、实录轨迹）
  TF world → lidar_link   雷达位置（kinematic_vehicle.py 与 robot_state_publisher 发布）
输出（rate 频率，默认 10 Hz 同实车；frame world，与实车 full_robot.launch 中 use_backend_correction:=false 一致）：
  /map_builder/static_clusters_above_ground   PointCloud2  实时静态点：当前帧所有"没在动"的点（墙、停住的人、箱子）
  /map_builder/static_obstacles               ObstacleArray 静态框（轴对齐，无速度，编号每帧新给）
  /map_builder/dynamic_clusters_above_ground  PointCloud2  实时动态点：正在走的人
  /map_builder/dynamic_obstacles              ObstacleArray 动态框（轴对齐，编号跨帧跟踪，连续 3 帧后给速度）
  /map_builder/observation_status             std_msgs/String（JSON：static_reason、dynamic_reason）
每帧先发静态点云和静态框，再发动态点云和动态框；作废帧发空点云和 observation_valid=false 的空框数组。

与实车相同的处理（参数取实车 obstacle_detection.yaml / navigation_clusters.hpp / motion_filter.hpp）：
  - 动静划分（MotionFilter）：观测满 3 帧、距首次观测 ≥ 0.55 s、离首次位置 ≥ 0.30 m，且 0.6 s 内有过速度 > 0.2 m/s
    的运动，判为动态；0.8 s 没有运动转回静态。刚出现的物体先算静态。
  - 聚类（NavigationClusters）：离地 0.15～1.8 m、15 m 内，0.2 m 体素（取体素内点的均值），0.6 m 欧氏聚类，
    每簇至少 4 个点；框为轴对齐包围盒。
  - 动态框编号：与上一帧的框按中心距离关联（门限 0.8 m、速度 ≤ 3 m/s、最近与次近之差 ≥ 0.15 m），
    第 3 次观测起给速度（相邻两帧中心之差 / 时间差，不滤波）；作废帧清空跟踪。
仿真的简化：地图墙体直接取 obstacles.pcd 的点（不按视线遮挡；不用 Gazebo 雷达，车行驶时仿真雷达会出现
实车没有的假点）；行人、箱子按真值长方体朝雷达一侧的表面取点（不被墙遮挡，也不遮挡墙）；地面高度取 ground.pcd；
实车"某处没有地面观测则整帧静态作废"用随机作废比例模拟（static_invalid_ratio、dynamic_invalid_ratio）。
"""
import json
import math
import random

import numpy as np
import rclpy
from mapping_interfaces.msg import Obstacle, ObstacleArray
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, n in enumerate(('x', 'y', 'z', 'intensity'))]


def read_pcd_xyz(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            parts = f.readline().decode('ascii').split()
            if parts and not parts[0].startswith('#'):
                header[parts[0]] = parts[1:]
                if parts[0] == 'DATA':
                    break
        n, k = int(header['POINTS'][0]), len(header['FIELDS'])
        return np.frombuffer(f.read(n * 4 * k), dtype='<f4').reshape(n, k)[:, :3]


def transform_matrix(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [t.x, t.y, t.z]
    return m


class GroundGrid:
    """ground.pcd 的地面高度网格（向量化查询）；没有地面的格子用 0.6 m 内的相邻格补上，仍没有为 NaN。"""

    def __init__(self, path, cell=0.2):
        p = read_pcd_xyz(path).astype(np.float64)
        self.cell = cell
        self.x0, self.y0 = p[:, 0].min() - cell, p[:, 1].min() - cell
        ix = ((p[:, 0] - self.x0) / cell).astype(int)
        iy = ((p[:, 1] - self.y0) / cell).astype(int)
        shape = (ix.max() + 2, iy.max() + 2)
        total, count = np.zeros(shape), np.zeros(shape)
        np.add.at(total, (ix, iy), p[:, 2])
        np.add.at(count, (ix, iy), 1)
        z = np.where(count > 0, total / np.maximum(count, 1), np.nan)
        for _ in range(3):
            pad = np.pad(z, 1, constant_values=np.nan)
            stack = np.stack([pad[1 + dx:pad.shape[0] - 1 + dx, 1 + dy:pad.shape[1] - 1 + dy]
                              for dx in (-1, 0, 1) for dy in (-1, 0, 1)])
            valid = np.isfinite(stack)
            fill = np.where(valid.any(0), np.nansum(stack, 0) / np.maximum(valid.sum(0), 1), np.nan)
            z = np.where(np.isfinite(z), z, fill)
        self.z = z

    def height(self, x, y):
        ix = np.floor((np.asarray(x) - self.x0) / self.cell).astype(int)
        iy = np.floor((np.asarray(y) - self.y0) / self.cell).astype(int)
        ok = (ix >= 0) & (iy >= 0) & (ix < self.z.shape[0]) & (iy < self.z.shape[1])
        out = np.full(ix.shape, np.nan)
        out[ok] = self.z[ix[ok], iy[ok]]
        return out


class MotionTrack:
    """实车 MotionFilter 的动静判定（按物体真值中心逐帧更新）。"""

    def __init__(self, center, stamp):
        self.first, self.first_stamp = center, stamp
        self.last, self.last_stamp = center, stamp
        self.last_motion = -1e9
        self.observations = 1
        self.moving = False

    def update(self, center, stamp):
        dt = stamp - self.last_stamp
        speed = float(np.linalg.norm(center - self.last)) / dt if dt > 0 else 0.0
        if speed > 3:
            self.first, self.first_stamp, self.observations, self.moving = center, stamp, 0, False
        if 0.2 < speed <= 3:
            self.last_motion = stamp
        self.observations += 1
        self.last, self.last_stamp = center, stamp
        if self.observations >= 3 and stamp - self.first_stamp >= 0.55 and np.linalg.norm(center - self.first) >= 0.30:
            self.moving = stamp - self.last_motion < 0.6
        if stamp - self.last_motion > 0.8:
            self.moving = False


class SimPerception(Node):
    def __init__(self):
        super().__init__('sim_perception')
        self.ground = GroundGrid(self.declare_parameter('ground_pcd', '').value)
        self.map_points = read_pcd_xyz(self.declare_parameter('obstacles_pcd', '').value).astype(np.float64)
        par = lambda name, value: self.declare_parameter(name, value).value
        self.max_range = par('max_range', 15.0)
        self.min_height, self.max_height = par('min_height', 0.15), par('max_height', 1.8)
        self.voxel, self.tolerance, self.min_points = par('voxel_size', 0.2), par('cluster_tolerance', 0.6), par('min_points', 4)
        self.surface_step = par('surface_step', 0.05)          # 仿真物体表面取点间距，m
        self.static_invalid = par('static_invalid_ratio', 0.3)  # 静态作废帧比例（实车主要原因 ground_coverage_incomplete）
        self.dynamic_invalid = par('dynamic_invalid_ratio', 0.1)
        self.random = random.Random(par('seed', 1))
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)   # 与实车 map_builder 相同
        self.pub = {k: self.create_publisher(PointCloud2 if 'clusters' in k else ObstacleArray, '/map_builder/' + k, qos)
                    for k in ('static_clusters_above_ground', 'static_obstacles',
                              'dynamic_clusters_above_ground', 'dynamic_obstacles')}
        self.status_pub = self.create_publisher(String, '/map_builder/observation_status', qos)
        self.occupied_pub = self.create_publisher(PointCloud2, '/map_builder/static_occupied_points', qos)
        self.create_subscription(ObstacleArray, '/sim/obstacles_truth', self.on_truth, 10)
        self.create_timer(1.0 / par('rate', 10.0), self.tick)
        self.truth, self.truth_time = [], -1e9
        self.motion = {}               # 真值编号 → MotionTrack
        self.tracks = []               # 动态框跟踪：[(编号, 中心, 时刻, 观测次数)]
        self.next_id = 1
        self.last_stamp = -1.0
        self.get_logger().info(f'仿真感知就绪：静态作废比例 {self.static_invalid:g}，动态作废比例 {self.dynamic_invalid:g}')

    def on_truth(self, msg):
        self.truth = list(msg.obstacles)
        self.truth_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def surface(self, o, origin, ground):
        """长方体朝雷达一侧表面上的点（world）。"""
        c, d = o.bbox_center, o.dimensions
        lo = np.array([c.x - d.x / 2, c.y - d.y / 2, ground])
        hi = np.array([c.x + d.x / 2, c.y + d.y / 2, ground + d.z])
        step = self.surface_step
        axes = [np.linspace(lo[i], hi[i], max(2, int(math.ceil((hi[i] - lo[i]) / step)) + 1)) for i in range(3)]
        faces = []
        for axis in (0, 1):
            for side, value in ((-1, lo[axis]), (1, hi[axis])):
                if (origin[axis] - value) * side <= 0:
                    continue                                   # 背对雷达的面看不到
                other = 1 - axis
                u, z = np.meshgrid(axes[other], axes[2], indexing='ij')
                face = np.empty((u.size, 3))
                face[:, axis], face[:, other], face[:, 2] = value, u.ravel(), z.ravel()
                faces.append(face)
        return np.vstack(faces) if faces else np.zeros((0, 3))

    def tick(self):
        now = self.get_clock().now()
        stamp = now.nanoseconds * 1e-9
        if stamp <= 0 or stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        header_stamp = now.to_msg()
        try:
            lidar = transform_matrix(self.buffer.lookup_transform('world', 'lidar_link', Time()))
        except TransformException as e:
            self.get_logger().warn(f'缺少坐标变换：{e}', throttle_duration_sec=2.0)
            self.publish(header_stamp, None, None, 'transform_unavailable', 'transform_unavailable')
            return
        origin = lidar[:3, 3]
        # 地图墙体：obstacles.pcd 中雷达 15 m 内的点（离地高度在 clusters() 里与其他点一起筛）
        pts = self.map_points[np.hypot(self.map_points[:, 0] - origin[0], self.map_points[:, 1] - origin[1]) <= self.max_range]

        # 仿真物体：按真值做动静划分，朝雷达一侧表面取点
        moving_pts, still_pts, seen = [], [], set()
        if stamp - self.truth_time < 0.5:
            for o in self.truth:
                center = np.array([o.bbox_center.x, o.bbox_center.y])
                if np.linalg.norm(center - origin[:2]) > self.max_range:
                    continue
                seen.add(o.cluster_id)
                track = self.motion.get(o.cluster_id)
                if track is None:
                    self.motion[o.cluster_id] = track = MotionTrack(center, stamp)
                else:
                    track.update(center, stamp)
                ground = self.ground.height([center[0]], [center[1]])[0]
                if not np.isfinite(ground):
                    continue
                (moving_pts if track.moving else still_pts).append(self.surface(o, origin, ground))
        # 看不见超过 2 s 的物体丢掉跟踪（实车 kCoastSec）
        self.motion = {k: t for k, t in self.motion.items() if k in seen or stamp - t.last_stamp <= 2.0}

        static_in = np.vstack([pts] + still_pts)
        dynamic_in = np.vstack(moving_pts) if moving_pts else np.zeros((0, 3))
        static_reason = 'ground_coverage_incomplete' if self.random.random() < self.static_invalid else 'valid'
        dynamic_reason = 'ground_coverage_incomplete' if self.random.random() < self.dynamic_invalid else 'valid'
        static = self.clusters(static_in, origin) if static_reason == 'valid' else None
        dynamic = self.clusters(dynamic_in, origin) if dynamic_reason == 'valid' else None
        self.publish(header_stamp, static, dynamic, static_reason, dynamic_reason)

    def clusters(self, pts, origin):
        """离地高度筛选 → 体素 → 欧氏聚类；返回 (保留的点, [(点数组)])。"""
        if len(pts) == 0:
            return np.zeros((0, 3)), []
        pts = pts[np.hypot(pts[:, 0] - origin[0], pts[:, 1] - origin[1]) <= self.max_range]
        h = pts[:, 2] - self.ground.height(pts[:, 0], pts[:, 1])
        pts = pts[np.isfinite(h) & (h >= self.min_height) & (h <= self.max_height)]
        if len(pts) == 0:
            return np.zeros((0, 3)), []
        keys = np.floor(pts / self.voxel).astype(np.int64)
        _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
        inverse = inverse.ravel()
        voxels = np.zeros((len(counts), 3))
        np.add.at(voxels, inverse, pts)
        voxels /= counts[:, None]
        pairs = cKDTree(voxels).query_pairs(self.tolerance, output_type='ndarray')
        graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(voxels),) * 2)
        _, labels = connected_components(graph, directed=False)
        groups = [voxels[labels == k] for k in np.unique(labels)]
        groups = [g for g in groups if len(g) >= self.min_points]
        retained = np.vstack(groups) if groups else np.zeros((0, 3))
        return retained, groups

    def box(self, group, classification):
        o = Obstacle()
        lo, hi, mean = group.min(0), group.max(0), group.mean(0)
        o.centroid.x, o.centroid.y, o.centroid.z = map(float, mean)
        o.bbox_center.x, o.bbox_center.y, o.bbox_center.z = map(float, (lo + hi) / 2)
        o.dimensions.x, o.dimensions.y, o.dimensions.z = map(float, hi - lo)
        o.classification = classification
        o.point_count = len(group)
        o.observations = 1
        o.cluster_id = self.next_id
        self.next_id += 1
        return o

    def track(self, boxes, stamp):
        """实车 NavigationClusters 的动态框编号与速度。"""
        used = [False] * len(self.tracks)
        next_tracks = []
        for o in boxes:
            center = np.array([o.centroid.x, o.centroid.y, o.centroid.z])
            match, best, second = -1, 0.8, math.inf
            for i, (_, c, t, _) in enumerate(self.tracks):
                dt = stamp - t
                if used[i] or dt <= 0 or dt > 0.75:
                    continue
                d = float(np.linalg.norm(center - c))
                if d >= 0.8 or d / dt > 3.0:
                    continue
                if d < best:
                    if match >= 0:
                        second = best
                    best, match = d, i
                else:
                    second = min(second, d)
            if match >= 0 and second - best < 0.15:
                match = -1
            if match >= 0:
                used[match] = True
                tid, c, t, n = self.tracks[match]
                o.cluster_id, o.observations = tid, n + 1
                if o.observations >= 3:
                    v = (center - c) / (stamp - t)
                    o.velocity.x, o.velocity.y, o.velocity.z = map(float, v)
                    o.velocity_known = True
            next_tracks.append((o.cluster_id, center, stamp, o.observations))
        next_tracks += [tr for i, tr in enumerate(self.tracks) if not used[i] and stamp - tr[2] <= 0.75]
        self.tracks = next_tracks

    def publish(self, stamp, static, dynamic, static_reason, dynamic_reason):
        t = stamp.sec + stamp.nanosec * 1e-9
        for kind, result in (('static', static), ('dynamic', dynamic)):
            cloud = PointCloud2()
            cloud.header.stamp, cloud.header.frame_id = stamp, 'world'
            array = ObstacleArray()
            array.header = cloud.header
            array.observation_valid = result is not None
            pts = np.zeros((0, 4), np.float32)
            if result is not None:
                retained, groups = result
                pts = np.hstack([retained, np.zeros((len(retained), 1))]).astype(np.float32)
                cls = Obstacle.STATIC if kind == 'static' else Obstacle.DYNAMIC
                array.obstacles = [self.box(g, cls) for g in groups]
                if kind == 'dynamic':
                    self.track(array.obstacles, t)
            elif kind == 'dynamic':
                self.tracks = []
            cloud.height, cloud.width = 1, len(pts)
            cloud.fields, cloud.is_bigendian, cloud.is_dense = FIELDS, False, True
            cloud.point_step, cloud.row_step = 16, 16 * len(pts)
            cloud.data = pts.tobytes()
            self.pub[f'{kind}_clusters_above_ground'].publish(cloud)
            if kind == 'static':
                self.occupied_pub.publish(cloud)
            self.pub[f'{kind}_obstacles'].publish(array)
        self.status_pub.publish(String(data=json.dumps(
            {'stamp': t, 'static_reason': static_reason, 'dynamic_reason': dynamic_reason})))


def main():
    rclpy.init()
    node = SimPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
