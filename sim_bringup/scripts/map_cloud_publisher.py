#!/usr/bin/env python3
"""仿真显示用：把 ground.pcd 和 obstacles.pcd 以带颜色的点云发布出来，供 RViz 查看。

  /sim/map/ground     地面，绿色
  /sim/map/obstacles  障碍物，红色
QoS 为 transient_local，RViz 晚启动也能收到。以后由 global_node 发布地图后，这个节点可以去掉。
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField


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


def colored_cloud(points, rgb, frame):
    data = np.zeros(len(points), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
    data['x'], data['y'], data['z'] = points[:, 0], points[:, 1], points[:, 2]
    data['rgb'] = (rgb[0] << 16) | (rgb[1] << 8) | rgb[2]
    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32 if i < 3 else PointField.UINT32, count=1)
                  for i, n in enumerate(('x', 'y', 'z', 'rgb'))]
    msg.point_step, msg.row_step, msg.is_dense = 16, 16 * len(points), True
    msg.data = data.tobytes()
    return msg


class MapCloudPublisher(Node):
    def __init__(self):
        super().__init__('sim_map_publisher')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, param, rgb in (('/sim/map/ground', 'ground_pcd', (0x27, 0xB2, 0x6A)),
                                  ('/sim/map/obstacles', 'obstacles_pcd', (0xE3, 0x4C, 0x5F))):
            msg = colored_cloud(read_pcd_xyz(self.declare_parameter(param, '').value), rgb, 'world')
            msg.header.stamp = self.get_clock().now().to_msg()
            self.create_publisher(PointCloud2, topic, qos).publish(msg)
            self.get_logger().info(f'{topic}: {msg.width} 点')


def main():
    rclpy.init()
    node = MapCloudPublisher()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
