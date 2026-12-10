"""独立几何验证：坐标变换、STL 比例与接地高度，而非复写生产计算公式。"""
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from robot_description.geometry import body_geometry, origin


class BodyGeometryTest(unittest.TestCase):
    def model(self, shape, xyz='0 0 0', rpy='0 0 0'):
        return f'''<robot name="fixture"><link name="base_link"/>
          <link name="top"><collision><origin xyz="{xyz}" rpy="{rpy}"/>
          <geometry>{shape}</geometry></collision></link><link name="base_footprint"/>
          <joint name="top" type="fixed"><parent link="base_link"/><child link="top"/><origin xyz="0 0 .1"/></joint>
          <joint name="ground" type="fixed"><parent link="base_link"/><child link="base_footprint"/><origin xyz="0 0 -.3"/></joint></robot>'''

    def test_box_joint_and_collision_origins_are_composed(self):
        # 2 m 长边旋转为竖直，上界为 joint .1 + collision .2 + 半长 1 m。
        dimensions = body_geometry(self.model('<box size="2 .4 .6"/>', '0 0 .2', '0 1.5707963267948966 0'))
        self.assertAlmostEqual(dimensions['top_from_base'], 1.3)
        self.assertAlmostEqual(dimensions['height'], 1.6)
        self.assertAlmostEqual(dimensions['base_height'], .3)

    def test_binary_mesh_uses_measured_vertices_scale_and_uri_decoding(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            # 只一个三角形，X 从 0～2；比例 2 后旋转到 Z，车顶为 4+.1 m。
            (folder/'a b.stl').write_bytes(bytes(80)+struct.pack('<I12fH', 1, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 1, 0, 0))
            with patch('robot_description.geometry.get_package_share_directory', return_value=str(folder)):
                value = body_geometry(self.model('<mesh filename="package://fixture/a%20b.stl" scale="2 1 1"/>', rpy='0 -1.5707963267948966 0'))
                self.assertAlmostEqual(value['top_from_base'], 4.1)
                (folder/'a b.stl').write_bytes(b'truncated mesh')
                with self.assertRaisesRegex(ValueError, 'STL'):
                    body_geometry(self.model('<mesh filename="package://fixture/a%20b.stl"/>'))

    def test_primitive_geometry_and_invalid_sizes(self):
        self.assertAlmostEqual(body_geometry(self.model('<sphere radius=".2"/>'))['height'], .6)
        self.assertAlmostEqual(body_geometry(self.model('<cylinder radius=".2" length=".8"/>'))['height'], .8)
        with self.assertRaises(ValueError):
            body_geometry(self.model('<box size="1 nan 1"/>'))
        with self.assertRaises(ValueError):
            body_geometry(self.model('<sphere radius="-1"/>'))

    def test_unconnected_ground_or_empty_body_cannot_fall_back_to_yaml(self):
        with self.assertRaisesRegex(ValueError, 'base_footprint'):
            body_geometry('<robot name="fixture"><link name="base_link"/></robot>')
        with self.assertRaises(ValueError):
            body_geometry(self.model('<box size="1 1 1"/>').replace('0 0 -.3', '0 0 .3'))

    def test_pa002_wheel_sides_match_positive_feedback_and_yaw(self):
        # 正轮速沿 local +X 轴滚动；右轮比左轮快时，按 TF 必须得到 IMU 的正偏航。
        root = ET.parse(Path(__file__).parents[1] / 'urdf/T01_20261013.urdf').getroot()
        left = origin(root.find("joint[@name='wheel_left_Joint']/origin"))
        right = origin(root.find("joint[@name='wheel_right_Joint']/origin"))
        up = np.array([0., 0., 1.])
        for angle in [0., 1.5659, -.6]:
            with self.subTest(waist_yaw=angle):
                rotation = Rotation.from_euler('z', angle).as_matrix()
                forward = np.cross(rotation @ left[:3, 0], up)
                signed_track = forward @ np.cross(up, rotation @ (right[:3, 3] - left[:3, 3]))
                self.assertAlmostEqual(signed_track, .474)
                self.assertGreater((rotation @ left[:3, 3]) @ np.cross(up, forward), 0.)


if __name__ == '__main__':
    unittest.main()
