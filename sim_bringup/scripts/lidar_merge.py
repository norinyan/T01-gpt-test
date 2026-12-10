#!/usr/bin/env python3
"""仿真用：把主雷达 /sim/lidar_main 和补盲雷达 /sim/lidar_cap 合并成 /lidar_rawdata（frame lidar_link）。

两个都是 Gazebo GPU 雷达，用来拼出 RoboSense Airy 的半球视场（GPU 雷达竖直视场超过约 83° 会崩溃，只能两个拼）。
补盲雷达的点由 lidar_cap_link 转到 lidar_link（lidar_cap_link 是 lidar_link 绕 y 轴转 -90°，旋转见 R_CAP_TO_LIDAR）。
合并时取最新一帧补盲点云，时间戳用主雷达的。
输出字段 x、y、z、intensity（FLOAT32）。
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2

# lidar_cap_link → lidar_link 的旋转（绕 y 轴 -90°）：cap 的 x 轴 = lidar 的 +z
R_CAP_TO_LIDAR = np.array([[0.0, 0.0, -1.0],
                           [0.0, 1.0, 0.0],
                           [1.0, 0.0, 0.0]])
FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, n in enumerate(('x', 'y', 'z', 'intensity'))]


def to_array(msg):
    names = [f.name for f in msg.fields]
    cols = ('x', 'y', 'z', 'intensity') if 'intensity' in names else ('x', 'y', 'z')
    pts = point_cloud2.read_points_numpy(msg, field_names=cols, skip_nans=True).astype(np.float32)
    if pts.shape[1] == 3:
        pts = np.hstack([pts, np.zeros((len(pts), 1), np.float32)])
    return pts


class LidarMerge(Node):
    def __init__(self):
        super().__init__('sim_lidar_merge')
        self.cap = np.zeros((0, 4), np.float32)
        self.pub = self.create_publisher(PointCloud2, '/lidar_rawdata', qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/sim/lidar_cap', self.on_cap, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/sim/lidar_main', self.on_main, qos_profile_sensor_data)

    def on_cap(self, msg):
        p = to_array(msg)
        p[:, :3] = p[:, :3] @ R_CAP_TO_LIDAR.T
        self.cap = p

    def on_main(self, msg):
        pts = np.vstack([to_array(msg), self.cap])
        out = PointCloud2()
        out.header.stamp, out.header.frame_id = msg.header.stamp, 'lidar_link'
        out.height, out.width = 1, len(pts)
        out.fields, out.is_bigendian, out.is_dense = FIELDS, False, True
        out.point_step, out.row_step = 16, 16 * len(pts)
        out.data = pts.tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(LidarMerge())


if __name__ == '__main__':
    main()
