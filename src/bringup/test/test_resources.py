"""开发者手动数据与 Web 写入配置共用的运行契约，不连接机器人。"""
import json
import math
import os
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch
import yaml

import sys
# 验证 launch 同目录中的共享解析器。
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "launch"))
from _resources import Resources, default_config_root, module_config, RESOURCE_FIELDS, section


class ResourceConfigTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.config = self.root / 'config'
        self.config.mkdir()
        self.runtime = self.root / 'hfun_runtime'
        self.data = self.runtime / 'resource'
        self.data.mkdir(parents=True)
        environment = patch.dict(os.environ, {'HFUN_RUNTIME_ROOT': str(self.runtime)})
        environment.start()
        self.addCleanup(environment.stop)

    def tearDown(self):
        self.temp.cleanup()

    def calibration(self, transforms=None):
        # 用与实际安装不同的数值，证明算法读取资源而非恰巧沿用旧默认值。
        folder = self.data / 'calibration/legacy'
        folder.mkdir(parents=True, exist_ok=True)
        transforms = transforms or {
            'imuMain': {'parent_frame': 'base_link', 'child_frame': 'imuMain_link',
                        'translation': [0, 0, 0], 'rotation_rpy': [0, 0, 0]},
            'lidar': {'parent_frame': 'imuMain_link', 'child_frame': 'lidar_link',
                      'translation': [0.1, 0.2, 0.3], 'rotation_rpy': [0, 0, math.pi / 2]}}
        (folder / 'extrinsics.yaml').write_text(yaml.safe_dump({'static_param_pub': {'ros__parameters': {
            'transform_names': list(transforms), 'transforms': transforms}}}))
        (folder / 'intrinsics.yaml').write_text(yaml.safe_dump({'static_param_pub': {'ros__parameters': {
            'camera_names': ['forwardCamera'], 'intrinsics': {'forwardCamera': {
                'image_topic': '/resource_camera/image', 'camera_info_topic': '/resource_camera/camera_info'}}}}}))

    def write(self, bindings):
        # 与 Web 相同，直接修改模块的原生字段。
        for key, binding in bindings.items():
            target = self.config / module_config(key)
            target.parent.mkdir(parents=True, exist_ok=True)
            document = yaml.safe_load(target.read_text()) if target.exists() else {}
            _, keys, field, prefix = RESOURCE_FIELDS[key]
            values = section(document, keys)
            values[field] = binding['path']
            for attribute in ('version', 'resource_id', 'name'):
                values.pop(prefix + '_' + attribute, None)
                if attribute in binding:
                    values[prefix + '_' + attribute] = binding[attribute]
            target.write_text(yaml.safe_dump(document))
        return Resources(self.config)

    def test_camera_selection_keeps_forward_default(self):
        # 定位继续读前向；四路感知逐个取具名内参，缺失相机必须明确失败。
        self.calibration()
        path = self.data / 'calibration/legacy/intrinsics.yaml'
        document = yaml.safe_load(path.read_text())
        parameters = document['static_param_pub']['ros__parameters']
        parameters['camera_names'].append('leftCamera')
        parameters['intrinsics']['leftCamera'] = {
            'image_topic':'/left/image', 'camera_info_topic':'/left/info'}
        path.write_text(yaml.safe_dump(document))
        resources = Resources(self.config)
        self.assertEqual(resources.camera_parameters()['image_topic'], '/resource_camera/image')
        self.assertEqual(resources.camera_parameters('leftCamera'),
                         {'image_topic':'/left/image', 'camera_info_topic':'/left/info'})
        with self.assertRaisesRegex(ValueError, '缺少 rightCamera'):
            resources.camera_parameters('rightCamera')

    def test_manual_copy_without_version_in_independent_runtime(self):
        (self.data / 'my-map.pcd').write_text('copied data')
        resources = self.write({'localization_map': {'path': 'my-map.pcd'}})
        self.assertEqual(resources.path('localization_map'), self.data / 'my-map.pcd')
        self.assertIsNone(resources.version('localization_map'))
        self.assertEqual(resources.warnings(), [])

    def test_resource_json_is_the_version_source_for_flat_directories(self):
        # 相同活动路径可以更换资源，版本信息只维护在描述文件里。
        folder=self.data/'locmaps';folder.mkdir();(folder/'map.pcd').touch()
        marker=folder/'resource.json'
        marker.write_text(json.dumps({'kind':'localization_map','name':'localization_map','version':'V1'}))
        resources=self.write({'localization_map':{'path':'locmaps/map.pcd','version':'OLD'}})
        self.assertEqual(resources.version('localization_map'),'V1')
        marker.write_text(json.dumps({'kind':'localization_map','name':'localization_map','version':'V2'}))
        self.assertEqual(Resources(self.config).version('localization_map'),'V2')

    def test_flat_calibration_identity_and_metadata(self):
        serial='T01_TEST'
        target=self.config/'sensors/calibration.yaml';target.parent.mkdir();target.write_text('robot_id: '+serial)
        folder=self.data/'calibration'/serial;folder.mkdir(parents=True)
        (folder/'resource.json').write_text(json.dumps({'kind':'calibration','name':'calibration','version':'V1','sn':serial}))
        resources=Resources(self.config)
        self.assertEqual(resources.path('calibration'),folder)
        self.assertEqual(resources.version('calibration'),'V1')
        self.assertEqual(resources.calibration_files()[0],folder/('extrinsics_'+serial+'.yaml'))

    def test_known_versions_warn_but_still_resolve(self):
        (self.data / 'map.pcd').touch()
        (self.data / 'pnc').mkdir()
        resources = self.write({'localization_map': {'path': 'map.pcd', 'version': 'V1'},
                                'pnc_map': {'path': 'pnc', 'version': 'V2'}})
        self.assertIn('版本不一致', resources.warnings()[0])
        self.assertTrue(resources.path('pnc_map').is_dir())

    def test_unknown_is_not_mistaken_for_another_known_version(self):
        resources = self.write({'localization_map': {'path': 'map.pcd', 'version': ''},
                                'scan_context': {'path': 'sc', 'version': 'V1'}})
        self.assertEqual(resources.warnings(), [])

    def test_web_json_is_valid_yaml_and_manual_override_wins(self):
        # Web 原子写 JSON（合法 YAML）；开发者随后可以正常编辑为带注释的 YAML。
        (self.data / 'local').mkdir()
        target = self.config / 'planning/global.yaml'
        target.parent.mkdir()
        target.write_text(json.dumps({'map': {'directory': 'local', 'map_version': 'V1'}}))
        self.assertEqual(Resources(self.config).path('pnc_map'), self.data / 'local')
        resources = self.write({'pnc_map': {'path': 'local'}})
        self.assertEqual(resources.path('pnc_map'), self.data / 'local')

    def test_missing_explicit_resource_does_not_fall_back(self):
        resources = self.write({'localization_map': {'path': 'missing.pcd'}})
        with self.assertRaises(FileNotFoundError):
            resources.path('localization_map', '/some/old/map.pcd')

    def test_fusion_resolves_paths_without_editing_source(self):
        self.calibration()
        (self.data / 'map.pcd').touch()
        (self.data / 'sc').mkdir()
        resources = self.write({'localization_map': {'path': 'map.pcd'}, 'scan_context': {'path': 'sc'}})
        source = self.config / 'localization/cfg_fusion_loc.yaml'
        document = yaml.safe_load(source.read_text())
        document['wrapper'] = {'T_imu_lidar': [99] * 16, 'image_topic': '/old_camera'}
        source.write_text(yaml.safe_dump(document))
        original = source.read_bytes()
        generated = yaml.safe_load(Path(resources.fusion_config(source)).read_text())
        self.assertEqual(generated['map_engine']['map_path'], str(self.data / 'map.pcd'))
        self.assertEqual(generated['map_engine']['scan_contexts_dir_path'], str(self.data / 'sc'))
        import numpy as np
        expected = [[0, -1, 0, 0.1], [1, 0, 0, 0.2], [0, 0, 1, 0.3], [0, 0, 0, 1]]
        np.testing.assert_allclose(np.array(generated['wrapper']['T_imu_lidar']).reshape(4, 4), expected, atol=1e-12)
        self.assertEqual(generated['wrapper']['image_topic'], '/resource_camera/image')
        self.assertEqual(source.read_bytes(), original)

    def test_running_fusion_config_keeps_original_snapshot_after_active_switch(self):
        self.calibration()
        # scan_context 按需开文件，活动目录切换不能让运行中的定位混用新旧数据。
        first=self.root/'snapshot1';second=self.root/'snapshot2';first.mkdir();second.mkdir()
        (first/'map.pcd').write_text('V1');(second/'map.pcd').write_text('V2')
        active=self.data/'locmaps';active.symlink_to(first,target_is_directory=True)
        resources=self.write({'localization_map':{'path':'locmaps/map.pcd'}})
        source=self.config/'localization/cfg_fusion_loc.yaml'
        running=yaml.safe_load(Path(resources.fusion_config(source)).read_text())
        active.unlink();active.symlink_to(second,target_is_directory=True)
        self.assertEqual(Path(running['map_engine']['map_path']).read_text(),'V1')
        next_run=yaml.safe_load(Path(Resources(self.config).fusion_config(source)).read_text())
        self.assertEqual(Path(next_run['map_engine']['map_path']).read_text(),'V2')

    def test_source_defaults_use_existing_docker_resource_layout(self):
        # 源码默认配置与部署保持相同目录，测试夹具不要求提交实际地图和模型。
        source = Path(__file__).resolve().parents[1]
        shutil.copytree(source/'config', self.config, dirs_exist_ok=True)
        resources = Resources(self.config)
        for key, prefix in [('localization_map','locmaps'), ('pnc_map','pncmaps'),
                            ('scan_context','scan_context'), ('yoloe','models/object_detection')]:
            path = resources.path(key, required=False)
            self.assertTrue(path.is_relative_to(self.data/prefix))
            path.parent.mkdir(parents=True, exist_ok=True)
            if key in ('pnc_map','scan_context'):
                path.mkdir(exist_ok=True)
            else:
                path.touch()
            if key == 'yoloe':
                path.with_suffix('.onnx.json').write_text(json.dumps({'imgsz':[320,320],'names':['person']}))
                values = resources.model_parameters(key)
                self.assertTrue(values['model'].endswith('.engine'))

    def test_visual_map_path_is_resolved_in_fusion_runtime_copy(self):
        self.calibration()
        path = self.data / 'visualmaps/V1/map.db'
        path.parent.mkdir(parents=True)
        path.touch()
        resources = self.write({'visual_map':{'path':'visualmaps/V1/map.db','version':'V1'}})
        source = self.config/'localization/cfg_fusion_loc.yaml'
        generated = yaml.safe_load(Path(resources.fusion_config(source)).read_text())
        self.assertEqual(generated['map_engine']['visual_map_path'], str(self.data/'visualmaps/V1/map.db'))

    def test_legacy_sensor_chain_is_inverted_in_the_correct_direction(self):
        import numpy as np
        self.calibration({
            'lidar': {'parent_frame': 'base_link', 'child_frame': 'lidar_link',
                      'translation': [1, 2, 3], 'rotation_rpy': [0, 0, 0]},
            'imuMain': {'parent_frame': 'lidar_link', 'child_frame': 'imuMain_link',
                        'translation': [0.4, -0.5, 0.6], 'rotation_quat': [0, 0, math.sqrt(0.5), math.sqrt(0.5)],
                        'rotation_rpy': [0, 0, 0]}})
        actual = Resources(self.config).calibration_transform('imuMain_link', 'lidar_link')
        np.testing.assert_allclose(actual, [[0, 1, 0, 0.5], [-1, 0, 0, 0.4],
                                           [0, 0, 1, -0.6], [0, 0, 0, 1]], atol=1e-12)

    def test_missing_resource_configuration_never_uses_package_models(self):
        with self.assertRaisesRegex(ValueError, '缺少资源配置.*yoloe'):
            Resources(self.config).model_parameters('yoloe')

    def test_algorithms_reject_mismatched_resource_identity(self):
        self.calibration()
        path = self.data / 'calibration/legacy/extrinsics.yaml'
        document = yaml.safe_load(path.read_text())
        document['static_param_pub']['ros__parameters']['robot_id'] = 'OTHER_ROBOT'
        path.write_text(yaml.safe_dump(document))
        with self.assertRaisesRegex(ValueError, 'robot_id'):
            Resources(self.config).calibration_transform('imuMain_link', 'lidar_link')

    def test_explicit_config_directory(self):
        with patch.dict(os.environ, {'HFUN_CONFIG_ROOT': str(self.config)}):
            self.assertEqual(default_config_root(), self.config)

    def test_default_root_for_installed_and_active_config(self):
        # ARM merged/isolated install 和运行副本均不依赖 Hfun_Navi 名称。
        with patch.dict(os.environ):
            os.environ.pop('HFUN_RUNTIME_ROOT', None)
            for relative in ('install/share/bringup/config', 'install/bringup/share/bringup/config', 'config'):
                with self.subTest(relative=relative):
                    self.assertEqual(Resources(self.runtime / relative).root, self.data)

    def test_native_source_install_finds_workspace_without_docker_environment(self):
        # AGX 原生源码编译和普通 colcon 均直接读取工作区 resource，不要求 Docker 环境变量。
        workspace = self.root / 'native_workspace'
        config = workspace / 'src/bringup/config'
        (config / 'sensors').mkdir(parents=True)
        (config / 'sensors/calibration.yaml').write_text('{}')
        (workspace / 'resource').mkdir()
        for install in ('install', '.release/install'):
            prefix = workspace / install / 'bringup'
            with self.subTest(install=install), patch.dict(os.environ, clear=True), \
                    patch('_resources.get_package_prefix', return_value=str(prefix)):
                resources = Resources()
                self.assertEqual(resources.config_root, config)
                self.assertEqual(resources.root, workspace / 'resource')

    def test_multiple_versions_coexist_and_config_selects_one(self):
        # 切换配置仅改变读取目标，不修改旧资源；手工版本可不填元数据。
        paths = [self.data / 'maps/factory' / version / 'map.pcd' for version in ('V1', 'V2')]
        for path in paths:
            path.parent.mkdir(parents=True)
            path.write_text(path.parent.name)
        for version, path in zip(('V1', 'V2', 'V1'), (paths[0], paths[1], paths[0])):
            resource = self.write({'localization_map': {'path': str(path.relative_to(self.data)), 'version': version}})
            self.assertEqual(resource.path('localization_map').read_text(), version)
        self.assertEqual([path.read_text() for path in paths], ['V1', 'V2'])

    def test_robot_id_and_legacy_and_environment_priority(self):
        target = self.config / 'sensors/calibration.yaml'
        target.parent.mkdir()
        cases = [({}, None, 'legacy', ''), ({'robot_id': ''}, None, 'legacy', ''), ({'robot_id': None}, None, 'legacy', ''),
                 ({'robot_id': 'T01_X86'}, None, 'T01_X86', '_T01_X86'),
                 ({'robot_id': 'T01_X86'}, 'T01_CAR', 'T01_CAR', '_T01_CAR')]
        for document, serial, folder, suffix in cases:
            with self.subTest(document=document, serial=serial), patch.dict(os.environ):
                os.environ.pop('T01_SN', None)
                if serial is not None:
                    os.environ['T01_SN'] = serial
                target.write_text(yaml.safe_dump(document))
                directory = self.data / 'calibration' / folder / 'manual'
                directory.mkdir(parents=True, exist_ok=True)
                self.assertEqual(Resources(self.config).calibration_files(),
                                 (directory / ('extrinsics' + suffix + '.yaml'), 'auto'))
        for document, serial in [({'robot_id': '../bad'}, None), ({'robot_id': 123}, None), ({}, '')]:
            with patch.dict(os.environ), self.assertRaisesRegex(ValueError, 'robot_id'):
                os.environ.pop('T01_SN', None)
                if serial is not None:
                    os.environ['T01_SN'] = serial
                target.write_text(yaml.safe_dump(document))
                Resources(self.config)

    def test_absolute_and_parent_paths_are_rejected(self):
        for path in ('/home/old/map.pcd', '../other/map.pcd'):
            with self.subTest(path=path), self.assertRaisesRegex(ValueError, '相对路径'):
                self.write({'localization_map': {'path': path}})

    def test_external_onnx_prepares_engine_with_matching_classes_and_size(self):
        onnx = self.data / 'demo.onnx'
        onnx.write_bytes(b'fixture')
        onnx.with_suffix('.onnx.json').write_text(json.dumps({'imgsz': [320, 320], 'names': {'0': 'person'}}))
        resources = self.write({'yoloe': {'path': 'demo.onnx'}})
        values = resources.model_parameters('yoloe')
        self.assertEqual(values['model'], str(onnx.with_suffix('.engine')))
        self.assertEqual(values['classes'], ['person'])
        self.assertEqual(values['imgsz'], 320)

    def test_model_version_fields_remain_valid_ros_parameter_files(self):
        # 使用真正的 RCL YAML 解析器，确认版本字段合入原生文件后仍可被节点读取。
        import rclpy
        from rclpy.context import Context
        for key, node_name, field in [('yoloe', 'yoloe_segmentation', 'model')]:
            with self.subTest(key=key), patch.dict(os.environ, ROS_DOMAIN_ID='90',
                    ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp'):
                os.environ.pop('CYCLONEDDS_URI', None)
                self.write({key: {'path': 'models/test.engine', 'version': 'V1'}})
                context = Context()
                rclpy.init(context=context, args=['--ros-args', '--params-file', str(self.config / module_config(key))])
                node = rclpy.create_node(node_name, context=context, automatically_declare_parameters_from_overrides=True)
                try:
                    self.assertEqual(node.get_parameter(field).value, 'models/test.engine')
                    self.assertEqual(node.get_parameter('model_version').value, 'V1')
                finally:
                    node.destroy_node()
                    rclpy.shutdown(context=context)

    def test_joint_model_has_one_binding_and_keeps_visual_class_internal(self):
        folder = self.data / 'models/object_detection'
        folder.mkdir(parents=True)
        onnx = folder / 'best.onnx'
        onnx.write_bytes(b'fixture')
        classes = ['stairs'] + ['class_' + str(i) for i in range(1, 26)]
        names = dict(enumerate(classes + ['stairs_visual']))
        onnx.with_suffix('.onnx.json').write_text(json.dumps({'imgsz': [640, 640], 'names': names}))
        (folder / 'resource.json').write_text(json.dumps({
            'kind': 'model', 'name': 'yoloe', 'version': 'V1',
        }))
        legacy = self.config / 'perception/stairs.yaml'
        legacy.parent.mkdir(parents=True)
        legacy.write_text('stairs_detector:\n  ros__parameters:\n'
                          '    model_path: models/stair_detection/best.onnx\n')
        resources = self.write({'yoloe': {'path': 'models/object_detection/best.onnx'}})
        self.assertNotIn('stairs', resources.bindings)
        self.assertNotIn('perception/stairs.yaml', resources.config['module_settings'])
        objects = resources.model_parameters('yoloe')
        self.assertEqual(objects['model'], str(onnx.with_suffix('.engine')))
        self.assertEqual(resources.version('yoloe'), 'V1')
        self.assertEqual(objects['classes'], classes)


if __name__ == '__main__':
    unittest.main()
