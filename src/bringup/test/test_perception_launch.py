"""验证 launch 保留节点 YAML 的默认值，仅转发显式去畸变覆盖。"""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest


class PerceptionLaunchTest(unittest.TestCase):
    def setUp(self):
        # 隔离 launch 依赖，让 bringup 仓库可独立验证参数转发。
        source = Path(__file__).resolve().parents[1] / 'launch/perception.launch.py'
        tree = ast.parse(source.read_text(encoding='utf-8'))
        function = next(node for node in tree.body
                        if isinstance(node, ast.FunctionDef) and node.name == 'launch_node')
        namespace = {
            'LaunchConfiguration': lambda key: SimpleNamespace(perform=lambda ctx: ctx[key]),
            'Node': lambda **kwargs: kwargs,
            'IfCondition': lambda value: value,
            'ParameterValue': lambda value, value_type: value,
            # 解析与模型准备另有运行契约测试，此处只检查模块配置及覆盖是否传给节点。
            'Resources': lambda: SimpleNamespace(
                parameters=lambda name: '/config/'+name,
                model_parameters=lambda key: {'model':'/resource/'+key+'.engine'},
                camera_parameters=lambda name: {'image_topic':'/'+name+'/image', 'camera_info_topic':'/'+name+'/info'},
                path=lambda key: Path('/resource/calibration/T01_TEST'),
                config_root=Path('/config'),
                bindings={'calibration': {'robot_id': 'T01_TEST'}},
                config={'module_settings': {'perception/yoloe.yaml': {
                    'yoloe_segmentation': {'ros__parameters': {'rectify_balance': 0.25}}}}},
                logs=lambda: []),
        }
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(source), 'exec'), namespace)
        self.launch_node = namespace['launch_node']

    def test_default_preserves_yaml_parameters(self):
        nodes = self.launch_node({'undistort': ''})
        self.assertEqual(nodes[0]['parameters'], ['/config/perception/yoloe.yaml',
                         {'model':'/resource/yoloe.engine','engine_voice_config':'/config/navigation_voice.yaml'},
                         {side+'.'+field: '/'+name+'/'+suffix
                          for side, name in [('front','forwardCamera'), ('back','backCamera'),
                                             ('left','leftCamera'), ('right','rightCamera')]
                          for field, suffix in [('image_topic','image'), ('camera_info_topic','info')]}])
        self.assertEqual(len(nodes), 4)
        self.assertEqual(nodes[1]['executable'], 'stairs_cloud_splitter')
        self.assertEqual(nodes[1]['parameters'], [{'calibration_dir': '/resource/calibration/T01_TEST',
                                                  'robot_id': 'T01_TEST', 'rectify_balance': 0.25}])
        # 测距必须与检测共用同一机器人和校正参数，且加载独立的限频/地面配置。
        self.assertEqual(nodes[2]['package'], 'visual_obstacle_ranging')
        self.assertEqual(nodes[2]['parameters'][:2], ['/config/perception/visual_obstacles.yaml',
                         {'calibration_dir': '/resource/calibration/T01_TEST',
                          'robot_id': 'T01_TEST', 'rectify_balance': 0.25}])
        self.assertEqual(nodes[2]['parameters'][2]['use_sim_time'].perform({'use_sim_time': 'true'}), 'true')

    def test_standalone_voice_reuses_existing_node_and_is_opt_in(self):
        # 整机由导航启动语音；单独感知必须显式启用，不能引入两个语音客户端。
        node = self.launch_node({'undistort': ''})[3]
        self.assertEqual(node['executable'], 'navigation_voice_node')
        self.assertEqual(node['parameters'][0], '/config/navigation_voice.yaml')
        self.assertEqual(node['condition'].perform({'perception_voice': 'true'}), 'true')
        source = Path(__file__).resolve().parents[1] / 'launch/perception.launch.py'
        tree = ast.parse(source.read_text())
        declaration = next(n for n in ast.walk(tree) if isinstance(n, ast.Call)
                           and isinstance(n.func, ast.Name) and n.func.id == 'DeclareLaunchArgument'
                           and n.args[0].value == 'perception_voice')
        self.assertEqual(next(k.value.value for k in declaration.keywords if k.arg == 'default_value'), 'false')

    def test_camera_rates_are_configured_in_bringup(self):
        # 默认前后 10 Hz、左右 5 Hz；启动器只传标定话题，不能覆盖配置频率。
        import yaml
        config = Path(__file__).resolve().parents[1] / 'config/perception/yoloe.yaml'
        parameters = yaml.safe_load(config.read_text())['yoloe_segmentation']['ros__parameters']
        self.assertEqual({side: parameters[side]['rate_hz'] for side in ('front','back','left','right')},
                         {'front':10.0, 'back':10.0, 'left':5.0, 'right':5.0})

    def test_visual_ranging_uses_deskewed_cloud_and_bounded_rates(self):
        # 新节点不能意外接原始激光或在启动文件里覆盖低频几何处理预算。
        import yaml
        config = Path(__file__).resolve().parents[1] / 'config/perception/visual_obstacles.yaml'
        parameters = yaml.safe_load(config.read_text())['visual_obstacle_ranging']['ros__parameters']
        self.assertEqual(parameters['cloud_topic'], '/lio/cloud_world')
        self.assertEqual(parameters['rate_hz'], 5.0)
        self.assertEqual(parameters['ground_rate_hz'], 2.0)

    def test_explicit_true_and_false_override_yaml(self):
        for value in ('true', 'false'):
            with self.subTest(value=value):
                parameters = self.launch_node({'undistort': value})[0]['parameters']
                self.assertEqual(len(parameters), 4)
                self.assertEqual(parameters[-1]['undistort'].perform({'undistort':value}), value)


if __name__ == '__main__':
    unittest.main()
