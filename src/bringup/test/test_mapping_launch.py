"""检查整机只启动 perception_3d，并复用定位、时钟、标定和现有 RViz。"""
import importlib.util
import os
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_prefix
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters, normalize_parameters

ROOT = Path(__file__).resolve().parents[1]


def load_launch(path):
    # 只构造启动描述，不执行节点或向实车发布消息。
    spec = importlib.util.spec_from_file_location('mapping_launch_check', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class MappingLaunchTest(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        runtime = Path(temporary.name)
        self.runtime = runtime
        config = runtime / 'config'
        shutil.copytree(ROOT / 'config', config)
        (runtime / 'resource/pncmaps').mkdir(parents=True)
        (runtime / 'resource/scan_context').mkdir()
        (runtime / 'resource/locmaps').mkdir()
        (runtime / 'resource/locmaps/static_dense_with_ground.pcd').touch()
        # 构造独立资源标定，启动描述必须依赖这份文件才能生成定位参数。
        serial = yaml.safe_load((config / 'sensors/calibration.yaml').read_text())['robot_id']
        calibration = runtime / 'resource/calibration' / serial
        calibration.mkdir(parents=True)
        (calibration / ('extrinsics_' + serial + '.yaml')).write_text(yaml.safe_dump({
            'static_param_pub': {'ros__parameters': {'robot_id': serial, 'transform_names': ['lidar'],
                'transforms': {'lidar': {'parent_frame': 'imuMain_link', 'child_frame': 'lidar_link',
                    'translation': [0.3, 0.2, 0.1], 'rotation_rpy': [0, 0, 0]}}}}}))
        (calibration / ('intrinsics_' + serial + '.yaml')).write_text(yaml.safe_dump({
            'static_param_pub': {'ros__parameters': {'robot_id': serial, 'camera_names': ['forwardCamera'],
                'intrinsics': {'forwardCamera': {'image_topic': '/resource_camera/image',
                    'camera_info_topic': '/resource_camera/camera_info'}}}}}))
        environment = patch.dict(os.environ, HFUN_CONFIG_ROOT=str(config), HFUN_RUNTIME_ROOT=str(runtime))
        environment.start()
        self.addCleanup(environment.stop)

    def test_full_robot_uses_perception_without_global_backend(self):
        module = load_launch(ROOT / 'launch/full_robot.launch.py')
        with patch.object(module, 'Node', wraps=Node) as nodes, patch.object(
                module, 'get_package_share_directory', wraps=module.get_package_share_directory) as shares, patch.object(
                module, 'IncludeLaunchDescription', wraps=module.IncludeLaunchDescription) as includes:
            description = module.generate_launch_description()
        calls = [call.kwargs for call in nodes.call_args_list]
        self.assertFalse(any(call['package'] in ('local_mapping','global_mapping') for call in calls))
        self.assertEqual(sum(call['package']=='rviz2' for call in calls),1)
        requested = [call.args[0] for call in shares.call_args_list]
        self.assertNotIn('global_mapping',requested)
        self.assertNotIn('local_mapping',requested)
        self.assertIn('perception_3d',requested)
        arguments = [dict(call.kwargs.get('launch_arguments',[])) for call in includes.call_args_list]
        obstacle_arguments = [item for item in arguments if 'ground_file' in item]
        self.assertEqual(len(obstacle_arguments),1)
        self.assertEqual(obstacle_arguments[0]['publish_odometry_tf'],'true')
        self.assertEqual(obstacle_arguments[0]['odometry_topic'],'/fusion_odom')
        dependencies = [item.text for item in ET.parse(ROOT / 'package.xml').getroot().findall('exec_depend')]
        self.assertIn('perception_3d', dependencies)
        self.assertNotIn('local_mapping',dependencies)
        self.assertNotIn('global_mapping', dependencies)
        for sim_time in ('false', 'true'):
            context = LaunchContext()
            context.launch_configurations['use_sim_time'] = sim_time
            context.launch_configurations['map_file'] = '/tmp/same_localization_map.pcd'
            for action in description.entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(context)
            for item in arguments:
                if 'map_file' in item:self.assertEqual(item['map_file'].perform(context),'/tmp/same_localization_map.pcd')
                if 'use_sim_time' in item:self.assertEqual(item['use_sim_time'].perform(context),sim_time)


    def test_full_robot_t01_commands_reach_only_the_selected_velocity_bridge(self):
        # T01 私有规划速度不泄漏到旧底盘接口；阿克曼继续使用原 /cmd_vel → LCM。
        module = load_launch(ROOT / 'launch/full_robot.launch.py')
        for serial, topic in [('T01PA00200001', '/planning/cmd_vel'), ('T01PA00100001', '/cmd_vel')]:
            with self.subTest(serial=serial), patch.dict(os.environ, T01_SN=serial), patch.object(
                    module, 'IncludeLaunchDescription', wraps=module.IncludeLaunchDescription) as includes, patch.object(
                    module, 'Node', wraps=Node) as nodes:
                module.generate_launch_description()
                routing = [dict(call.kwargs.get('launch_arguments', [])) for call in includes.call_args_list]
                command_routing = [item for item in routing if 'cmd_topic' in item]
                self.assertEqual(len(command_routing), 2)
                self.assertTrue(all(item['cmd_topic'] == topic for item in command_routing))
                self.assertEqual(sum('dry_run' in item for item in command_routing), 1)
                self.assertFalse(any(call.kwargs['executable'] == 'ros2_to_lcm.py' for call in nodes.call_args_list))

    def test_obstacle_launch_has_no_second_localization_or_rviz(self):
        from ament_index_python.packages import get_package_share_directory
        module = load_launch(Path(get_package_share_directory('perception_3d'))/'launch/hfun_obstacles.launch.py')
        # 本例只检查启动结构；独立的模型测试负责校验 URDF 与具名标定。
        with patch.object(module.Resources, 'robot_body_geometry', return_value={
                'height': .8, 'base_height': .3, 'top_from_base': .5}) as geometry, patch.object(
                module, 'Node', wraps=Node) as nodes:
            description = module.generate_launch_description()
        geometry.assert_called_once_with()
        calls = [call.kwargs for call in nodes.call_args_list]
        self.assertEqual([call['package'] for call in calls],['perception_3d','perception_3d'])
        self.assertEqual([call['executable'] for call in calls if call['package']=='perception_3d'],
                         ['reference_maps_node','perception_3d_ros_node'])
        context = LaunchContext()
        context.launch_configurations.update(map_file='/tmp/map.pcd',ground_file='/tmp/ground.pcd',config_file='/tmp/bringup-obstacles.yaml')
        for action in description.entities:
            if isinstance(action,DeclareLaunchArgument):action.execute(context)
        reference = calls[0]
        parameters = {}
        for item in evaluate_parameters(context,normalize_parameters(reference['parameters'])):parameters.update(item)
        self.assertIs(parameters['publish_odometry_tf'],False)
        self.assertIs(parameters['use_sim_time'],False)
        self.assertEqual(parameters['map_file'],'/tmp/map.pcd')
        # fusion 整机覆盖输入话题；独立旧 LIO 入口仍保留默认值。
        remaps = dict(reference['remappings'])
        self.assertEqual(remaps['/lio/odom'].perform(context), '/lio/odom')
        context.launch_configurations['odometry_topic'] = '/fusion_odom'
        self.assertEqual(remaps['/lio/odom'].perform(context), '/fusion_odom')

    def test_localization_launch_executables_are_installed(self):
        # 启动描述能构造成功不代表入口已安装，逐个检查真实 libexec 文件。
        module = load_launch(ROOT / 'launch/localization.launch.py')
        with patch.object(module, 'Node', wraps=Node) as nodes:
            module.generate_launch_description()
        for call in nodes.call_args_list:
            package, name = call.kwargs['package'], call.kwargs['executable']
            executable = Path(get_package_prefix(package)) / 'lib' / package / name
            self.assertTrue(executable.is_file() and os.access(executable, os.X_OK), str(executable))

    def test_fusion_localization_config_and_clock(self):
        # 入口名与 fusion_loc 安装目标一致；配置和仿真时钟继续沿用现有契约。
        module = load_launch(ROOT / 'launch/localization.launch.py')
        dependencies = [item.text for item in ET.parse(ROOT / 'package.xml').getroot().findall('exec_depend')]
        self.assertIn('fusion_loc', dependencies)
        for sim_time in ('false', 'true'):
            # 每次启动重新构造，避免复用 ParameterValue 上次求值后的状态。
            with patch.dict(os.environ, {'CYCLONEDDS_URI': 'file:///tmp/original-dds.xml'}), patch.object(
                    module, 'Node', wraps=Node) as nodes:
                description = module.generate_launch_description()
            self.assertEqual(len(nodes.call_args_list), 1)
            call = nodes.call_args.kwargs
            self.assertEqual((call['package'], call['executable']), ('fusion_loc', 'localization_node'))
            self.assertEqual(dict(call['remappings']), {
                '/curr_cloud': '/lio/cloud_world', '/global_map': '/lio/global_map'})
            # 大地图经 UDP 发布，同时保留现场网卡/发现等配置。
            self.assertEqual(call['additional_env']['CYCLONEDDS_URI'],
                             'file:///tmp/original-dds.xml,<CycloneDDS><Domain><SharedMemory>'
                             '<Enable>false</Enable></SharedMemory></Domain></CycloneDDS>')
            context = LaunchContext()
            context.launch_configurations['use_sim_time'] = sim_time
            for action in description.entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(context)
            config = Path(call['arguments'][0].perform(context))
            self.assertTrue(config.is_file(), str(config))
            # 源配置只存相对文件名，launch 给程序生成实际运行路径。
            resolved = yaml.safe_load(config.read_text())
            self.assertTrue(Path(resolved['map_engine']['map_path']).is_absolute())
            parameters = evaluate_parameters(context, normalize_parameters(call['parameters']))
            self.assertIs(parameters[0]['use_sim_time'], sim_time == 'true')
            with TemporaryDirectory() as temporary:
                custom = Path(temporary) / 'custom_fusion_loc.yaml'
                data = self.runtime / 'resource/maps/test.pcd'
                data.parent.mkdir(parents=True, exist_ok=True)
                data.touch()
                custom.write_text('map_engine: {map_path: maps/test.pcd}\nwrapper: {custom: true}\n')
                context.launch_configurations['config'] = str(custom)
                result = yaml.safe_load(Path(call['arguments'][0].perform(context)).read_text())
                self.assertTrue(result['wrapper']['custom'])
                self.assertTrue(result['map_engine']['map_path'].endswith('/resource/maps/test.pcd'))


if __name__ == '__main__':
    unittest.main()
