"""导航与标定共用身份选择；只构造 launch，不启动节点或控制桥。"""
import importlib.util
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters, normalize_parameters

ROOT = Path(__file__).resolve().parents[1]


class NavigationIdentityTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        runtime = Path(temporary.name)
        self.config = runtime / 'config'
        (self.config / 'sensors').mkdir(parents=True)
        (self.config / 'planning').mkdir()
        (runtime / 'resource/pncmaps').mkdir(parents=True)
        (self.config / 'planning/global.yaml').write_text('map:\n  directory: pncmaps\n')
        # 运行目录必须包含按键配置，和部署安装的文件一致。
        (self.config / 'navigation_mode.yaml').write_bytes((ROOT / 'config/navigation_mode.yaml').read_bytes())
        # 身份选择和参数转发使用固定夹具，不绑定会随部署调整的车辆参数。
        fixture = yaml.safe_load((ROOT / 'config/planning/robot.yaml').read_text())
        pa002 = fixture['robots']['T01PA002']
        pa002['geometry'].update(front_extent=.44, base_height=.32617)
        pa002['limits'].update(acceleration=.3, max_speed=1., max_yaw_rate=.6)
        (self.config / 'planning/robot.yaml').write_text(yaml.safe_dump(fixture))
        environment = patch.dict(os.environ, HFUN_CONFIG_ROOT=str(self.config), HFUN_RUNTIME_ROOT=str(runtime))
        environment.start()
        self.addCleanup(environment.stop)
        os.environ.pop('T01_SN', None)
        spec = importlib.util.spec_from_file_location('navigation_identity_check', ROOT / 'launch/navigation.launch.py')
        self.module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.module)

    def selection(self, configured, robot_type='T01PA002'):
        (self.config / 'sensors/calibration.yaml').write_text(yaml.safe_dump({'robot_id': configured}))
        path = self.config / 'planning/robot.yaml'
        document = yaml.safe_load(path.read_text())
        document['robot_type'] = robot_type
        path.write_text(yaml.safe_dump(document))
        with patch.object(self.module, 'Node', wraps=Node) as nodes:
            description = self.module.generate_launch_description()
        context = LaunchContext()
        for action in description.entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        mode = next(call for call in nodes.call_args_list if call.kwargs['executable'] == 'navigation_mode_node')
        self.mode_parameters = evaluate_parameters(context, normalize_parameters(mode.kwargs['parameters']))[0]
        # 语音随导航启用，配置随bringup发布，避免单独启动和重复订阅高频里程计。
        voice = next(call for call in nodes.call_args_list if call.kwargs['executable'] == 'navigation_voice_node')
        self.assertFalse(voice.kwargs.get('remappings'))
        self.assertEqual(Path(voice.kwargs['parameters'][0]).name, 'navigation_voice.yaml')
        selected_pa002 = dict(mode.kwargs['remappings'])['/gamepad_status'] == '/joy_stick'
        self.assertEqual(context.launch_configurations['voice'], 'true' if selected_pa002 else 'false')
        self.joy_topic = dict(mode.kwargs['remappings'])['/gamepad_status']
        local = next(call for call in nodes.call_args_list if call.kwargs['executable'] == 'local_node')
        # 使用同一身份选择按键和运控配置，不能按 IP 或 PA002 型号笼统启用。
        local_parameters = evaluate_parameters(context, normalize_parameters(local.kwargs['parameters']))
        self.assertEqual(local_parameters[1]['wheelmode_robot_id'],
                         self.module.Resources().bindings['calibration']['robot_id'] if selected_pa002 else '')
        # 全局/局部必须相同；手柄协调器不承担车体高度转换。
        return {
            call.kwargs['executable']: evaluate_parameters(context, normalize_parameters(call.kwargs['parameters']))
            for call in nodes.call_args_list if call.kwargs['package'] != 'bringup'}

    def assert_height_mode(self, configured, expected, robot_type):
        parameters = self.selection(configured, robot_type)
        self.assertEqual(set(parameters), {'global_node', 'local_node'})
        for values in parameters.values():
            self.assertEqual(values[0]['base_height_from_tf'], expected)
            # 车型与高度同时选择，PA001 不能受到差速模型影响。
            self.assertEqual(values[0]['robot_type'], 'T01PA002' if expected else 'T01PA001')
        self.assertEqual(self.joy_topic, '/joy_stick' if expected else '/gamepad_status')

    def test_robot_environment_overrides_x86_configuration(self):
        os.environ['T01_SN'] = 'T01PA00200001'
        self.assert_height_mode('T01PA00100001', True, 'T01PA001')
        os.environ['T01_SN'] = 'T01PA00100001'
        self.assert_height_mode('T01PA00200001', False, 'T01PA002')

    def test_full_serial_selects_buttons_with_environment_priority(self):
        # 同为 PA002 的 00001/00003 选不同配置；车端 SN 覆盖标定配置，其他 SN 保留旧键。
        for configured in ('T01PA00200001', 'T01PA00200003', 'T01PA00200002', ''):
            for serial in (None, 'T01PA00200001', 'T01PA00200003'):
                with self.subTest(configured=configured, serial=serial), patch.dict(os.environ):
                    if serial is not None:
                        os.environ['T01_SN'] = serial
                    self.selection(configured)
                    selected=configured if serial is None else serial
                    expected=(0,1) if selected=='T01PA00200001' else (7,6)
                    self.assertEqual((self.mode_parameters['start_button'],self.mode_parameters['manual_button']),expected)

    def test_button_selection_follows_config_edits(self):
        # 证明新旧映射来自配置文件，而不是启动器写死的 SN 判断。
        path=self.config/'navigation_mode.yaml'
        document=yaml.safe_load(path.read_text())
        document['robots']['T01PA00200001']={'start_button':7,'manual_button':6}
        path.write_text(yaml.safe_dump(document))
        self.selection('T01PA00200001')
        self.assertEqual(self.mode_parameters['start_button'],7)
        self.assertEqual(self.mode_parameters['manual_button'],6)

    def test_new_serial_and_other_buttons_only_need_config(self):
        # 新机器人只增加配置条目；11 个 SDK 按钮均可作为启动/接管键。
        path=self.config/'navigation_mode.yaml'
        document=yaml.safe_load(path.read_text())
        for start in range(11):
            with self.subTest(start=start):
                manual=(start+1)%11
                document['robots']['T01PA00200004']={'start_button':start,'manual_button':manual}
                path.write_text(yaml.safe_dump(document))
                self.selection('T01PA00200004')
                self.assertEqual(self.mode_parameters['start_button'],start)
                self.assertEqual(self.mode_parameters['manual_button'],manual)

    def test_invalid_button_config_is_rejected(self):
        # 无效配置须在启动任何节点前报错，包含文件路径便于修正。
        path=self.config/'navigation_mode.yaml'
        for profile in (None, {'start_button':0}, {'start_button':0,'manual_button':0},
                        {'start_button':-1,'manual_button':1}, {'start_button':11,'manual_button':1},
                        {'start_button':True,'manual_button':6}, {'start_button':1.5,'manual_button':6},
                        {'start_button':'A','manual_button':1}):
            with self.subTest(profile=profile):
                path.write_text(yaml.safe_dump({'default':profile,'robots':{}}))
                with self.assertRaisesRegex(ValueError,'navigation_mode.yaml'):
                    self.selection('T01PA00200003')

    def test_x86_uses_robot_type_without_sn(self):
        # 没有 SN 时只由 robot_type 选导航型号，标定 ID 不再暗中切换运动学。
        for robot_type, expected in [('T01PA002', True), ('T01PA001', False)]:
            for identity in ('T01PA00100001', 'T01PA00200001', ''):
                with self.subTest(robot_type=robot_type, identity=identity):
                    self.assert_height_mode(identity, expected, robot_type)

    def test_empty_or_unknown_identity_does_not_silently_select_ackermann(self):
        os.environ['T01_SN'] = ''
        with self.assertRaisesRegex(ValueError, 'T01_SN'):
            self.selection('T01PA00100001')
        os.environ['T01_SN'] = 'T01PA00300001'
        with self.assertRaisesRegex(ValueError, '尚未配置'):
            self.selection('T01PA00100001')

    def test_only_pa002_starts_real_joint_feedback(self):
        # 实车机器人入口启动适配；阿克曼和 legacy 不依赖 yy_msgs 或反馈配置。
        spec = importlib.util.spec_from_file_location('robot_feedback_launch', ROOT / 'launch/robot.launch.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        (self.config / 'robot').mkdir()
        (self.config / 'robot/joint_tf.yaml').write_text('t01_joint_feedback:\n  ros__parameters: {}\n')
        for identity, count in [('T01PA00200001', 1), ('T01PA00100001', 0), ('', 0)]:
            (self.config / 'sensors/calibration.yaml').write_text(yaml.safe_dump({'robot_id': identity}))
            with self.subTest(identity=identity):
                actions = module.start_joint_feedback(LaunchContext())
                self.assertEqual(len(actions), count)

    def test_control_bridge_follows_sn_and_preserves_ackermann_lcm(self):
        # 只构造启动描述：SN 选择新 ROS 契约或旧 LCM，车辆上限来自同一 robot.yaml。
        spec = importlib.util.spec_from_file_location('control_contract_launch', ROOT / 'launch/control.launch.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        (self.config / 'control').mkdir()
        (self.config / 'control/t01_velocity.yaml').write_bytes((ROOT / 'config/control/t01_velocity.yaml').read_bytes())
        (self.config / 'sensors/calibration.yaml').write_text('robot_id: T01PA00100001\n')
        for serial, executable in [('T01PA00200001', 't01_velocity_bridge.py'), ('T01PA00100001', 'ros2_to_lcm.py')]:
            os.environ['T01_SN'] = serial
            for dry_run in ('true', 'false'):
                context = LaunchContext()
                context.launch_configurations.update(dry_run=dry_run, cmd_topic='/test/contracts/planner_cmd')
                with self.subTest(serial=serial, dry_run=dry_run), patch.object(module, 'Node', wraps=Node) as nodes:
                    self.assertEqual(len(module.start_control(context)), 1)
                    call = nodes.call_args.kwargs
                    self.assertEqual(call['executable'], executable)
                    parameters = evaluate_parameters(context, normalize_parameters(call['parameters']))[-1]
                    self.assertIs(parameters['dry_run'], dry_run == 'true')
                    key = 'input_topic' if serial.startswith('T01PA002') else 'cmd_vel_topic'
                    self.assertEqual(parameters[key], '/test/contracts/planner_cmd')
                    if serial.startswith('T01PA002'):
                        self.assertEqual(parameters['max_linear_speed'], 1.)
                        self.assertEqual(parameters['max_angular_speed'], .6)

    def test_one_robot_yaml_has_two_independent_parameter_sets(self):
        # 仅选择型号；修改一套参数不能影响另一套，也不允许隐式继承缺失参数。
        (self.config / 'sensors/calibration.yaml').write_text('robot_id: T01PA00200001\n')
        profile, robot = self.module.Resources().planning_robot()
        self.assertEqual(profile, 'T01PA002')
        self.assertEqual(robot['model'], 'differential')
        self.assertEqual(robot['geometry']['front_extent'], .44)
        self.assertEqual(robot['geometry']['base_height'], .32617)
        self.assertEqual(robot['limits']['acceleration'], .3)
        self.assertEqual(robot['limits']['max_speed'], 1.)
        path = self.config / 'planning/robot.yaml'
        document = yaml.safe_load(path.read_text())
        document['robots']['T01PA001']['geometry']['front_extent'] = .9
        path.write_text(yaml.safe_dump(document))
        self.assertEqual(self.module.Resources().planning_robot()[1]['geometry']['front_extent'], .44)
        document['robot_type'] = 'T01PA001'
        path.write_text(yaml.safe_dump(document))
        self.assertEqual(self.module.Resources().planning_robot()[1]['model'], 'ackermann')
        self.assertEqual(self.module.Resources().planning_robot()[1]['geometry']['front_extent'], .9)
        document['robot_type'] = 'unknown'
        path.write_text(yaml.safe_dump(document))
        with self.assertRaisesRegex(ValueError, 'robot_type'):
            self.module.Resources().planning_robot()
        document['robot_type'] = 'T01PA002'
        document['robots']['T01PA002'] = []
        path.write_text(yaml.safe_dump(document))
        with self.assertRaisesRegex(ValueError, '机器人参数必须是映射'):
            self.module.Resources().planning_robot()

    def test_legacy_runtime_config_reports_actual_file_and_migration_advice(self):
        # 复现车端 install 已更新、运行配置仍为旧结构；读取不能篡改用户文件。
        os.environ['T01_SN'] = 'T01PA00200001'
        (self.config / 'sensors/calibration.yaml').write_text('robot_id: T01PA00200001\n')
        path = self.config / 'planning/robot.yaml'
        old = 'model: ackermann\ngeometry: {base_height: 0.046}\n'
        for contents in (old, 'robots: {}\n', 'robots: []\n'):
            with self.subTest(contents=contents):
                path.write_text(contents)
                with self.assertRaises(ValueError) as raised:
                    self.module.Resources().planning_robot()
                for detail in (str(path), '备份', 'robot_type', '完整参数', '更新 install 不会覆盖'):
                    self.assertIn(detail, str(raised.exception))
                self.assertNotIn('尚未配置机器人', str(raised.exception))
                self.assertEqual(path.read_text(), contents)

    def test_ambiguous_sn_lists_matching_types_instead_of_generic_error(self):
        os.environ['T01_SN'] = 'T01PA00200001'
        (self.config / 'sensors/calibration.yaml').write_text('robot_id: T01PA00200001\n')
        path = self.config / 'planning/robot.yaml'
        document = yaml.safe_load(path.read_text())
        document['robots']['T01'] = document['robots']['T01PA002']
        path.write_text(yaml.safe_dump(document))
        with self.assertRaisesRegex(ValueError, '匹配到多个型号') as raised:
            self.module.Resources().planning_robot()
        self.assertIn(str(path), str(raised.exception))
        self.assertIn('T01PA002', str(raised.exception))


if __name__ == '__main__':
    unittest.main()
