"""独立名义参数验证 PA002 接地高度，避免依赖开发人员的本地标定数据。"""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import yaml
from robot_description.model import export, load_model


class FootprintTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        environment = patch.dict(os.environ)
        environment.start()
        self.addCleanup(environment.stop)
        os.environ.pop('T01_SN', None)
        self.urdf = Path(__file__).parents[1] / 'urdf/T01_20261013.urdf'
        self.folder = Path(temporary.name)
        self.config = export(self.urdf, self.folder, 'T01PA00200001')
        self.document = yaml.safe_load(self.config.read_text())
        self.transforms = self.document['robot_state_publisher']['ros__parameters']['transforms']

    def model(self):
        self.config.write_text(yaml.safe_dump(self.document))
        return ET.fromstring(load_model(self.urdf, self.config))

    def test_nominal_wheel_contact_preserves_model_and_calibration(self):
        before = self.urdf.read_bytes()
        root = self.model()
        joint = root.find("joint[@name='base_footprint_joint']")
        self.assertEqual(joint.get('type'), 'fixed')
        self.assertEqual(joint.find('parent').get('link'), 'waist_lift_link')
        offset = [float(v) for v in joint.find('origin').get('xyz').split()]
        self.assertEqual(offset[:2], [0., 0.])
        # 独立的几何结果：升降安装 -0.12667、轮心 -0.1045、轮半径 0.095 m。
        self.assertAlmostEqual(offset[2], -.1995)
        self.assertAlmostEqual(-.12667 + offset[2], -.32617)
        self.assertEqual(joint.find('origin').get('rpy'), '0 0 0')
        self.assertEqual(self.urdf.read_bytes(), before)
        self.assertNotIn('base_footprint', self.transforms)

    def test_uses_calibrated_wheel_and_waist_mounts(self):
        for name in ('left_wheel_link', 'right_wheel_link'):
            self.transforms[name]['translation'][2] = -.13
        self.transforms['waist_joint_link']['translation'][2] = .01
        root = self.model()
        self.assertAlmostEqual(float(root.find("joint[@name='base_footprint_joint']/origin").get('xyz').split()[2]), -.215)

    def test_other_robot_identity_has_no_pa002_footprint(self):
        # 即便使用同一模型的测试参数，PA001 身份也不能套用 PA002 轮径。
        self.config = export(self.urdf, self.folder, 'T01PA00100001')
        self.document = yaml.safe_load(self.config.read_text())
        self.assertIsNone(self.model().find("link[@name='base_footprint']"))

    def test_incompatible_contact_geometry_is_rejected(self):
        self.transforms['left_wheel_link']['translation'][2] -= .02
        with self.assertRaisesRegex(ValueError, '轮心高度不一致'):
            self.model()
        self.transforms['right_wheel_link']['translation'][2] -= .02
        self.transforms['waist_joint_link']['rotation_rpy'] = [.1, 0, 0]
        with self.assertRaisesRegex(ValueError, '安装链'):
            self.model()


if __name__ == '__main__':
    unittest.main()
