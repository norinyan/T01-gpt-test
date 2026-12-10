"""隔离 DDS 域验证融合定位订阅、手柄重规划、定位超时和话题重映射。"""
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import StaticTransformBroadcaster
from nav_msgs.msg import Odometry, Path as PathMessage
from planning_interfaces.msg import LocalStatus
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String
import yaml


class FusionOdometryTest(unittest.TestCase):
    def test_invalid_raw_orientation_is_rejected_before_tf(self):
        # Reuse the maintained real C++ coordinator regression, including
        # invalid quaternion, missing mount TF, then valid input recovery.
        script = Path(__file__).resolve().parents[2] / 'bringup/test/test_navigation_mode.py'
        result = subprocess.run([sys.executable, str(script),
            'NavigationModeTest.test_invalid_pose_and_missing_tf_cannot_trigger_replan'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout)

    def test_launch_remaps_all_three_consumers(self):
        # 重映射应同时作用于两个规划节点和手柄协调器。
        filename = Path(get_package_share_directory('bringup')) / 'launch/navigation.launch.py'
        spec = importlib.util.spec_from_file_location('navigation_launch', filename)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        for selected in (None, '/test/alternate_odom'):
            with self.subTest(topic=selected), patch.object(module, 'Node', wraps=Node) as nodes:
                description = module.generate_launch_description()
                context = LaunchContext()
                if selected:
                    context.launch_configurations['odom_topic'] = selected
                for action in description.entities:
                    if isinstance(action, DeclareLaunchArgument):
                        action.execute(context)
                # 语音只消费低频摘要，原有三个里程计消费者和重映射必须保持。
                consumers = [call for call in nodes.call_args_list
                             if '/fusion_odom' in dict(call.kwargs.get('remappings', []))]
                self.assertEqual(len(consumers), 3)
                voice = [call for call in nodes.call_args_list if call.kwargs['executable'] == 'navigation_voice_node']
                self.assertEqual(len(voice), 1)
                self.assertFalse(voice[0].kwargs.get('remappings'))
                for call in consumers:
                    destination = dict(call.kwargs['remappings'])['/fusion_odom']
                    self.assertEqual(destination.perform(context), selected or '/fusion_odom')

    # 原有接口回归明确使用 PA001；PA002 的 TF 高度链由 test_sn_height.py 验证。
    @patch.dict(os.environ, {'T01_SN': 'T01PA00100001'})
    def test_real_nodes_receive_fusion_pose_and_reject_stale_input(self):
        # 使用临时平地和本机测试域，不启动定位、速度桥或底盘控制。
        with tempfile.TemporaryDirectory(prefix='fusion-odom-interface-') as temporary:
            folder = Path(temporary)
            config, maps = folder / 'config', folder / 'maps'
            config.mkdir()
            maps.mkdir()
            original = Path(get_package_share_directory('bringup')) / 'config/planning'
            for name in ('robot.yaml', 'global.yaml', 'local.yaml'):
                (config / name).write_bytes((original / name).read_bytes())
            # 原接口回归明确选择阿克曼整套参数，不依赖开发者当前默认型号。
            robot = yaml.safe_load((config / 'robot.yaml').read_text())
            robot['robot_type'] = 'T01PA001'
            (config / 'robot.yaml').write_text(yaml.safe_dump(robot))
            local = yaml.safe_load((config / 'local.yaml').read_text())
            local['obstacles']['require_static_perception'] = False  # 仅测试配置不依赖感知进程。
            (config / 'local.yaml').write_text(yaml.safe_dump(local))
            points = [(x / 10., y / 10., 0.) for x in range(-50, 51) for y in range(-50, 51)]
            for filename, cloud in [('ground.pcd', points), ('obstacles.pcd', [(5., 5., 1.)])]:
                (maps / filename).write_text(
                    f'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                    f'WIDTH {len(cloud)}\nHEIGHT 1\nPOINTS {len(cloud)}\nDATA ascii\n' +
                    ''.join(f'{x} {y} {z}\n' for x, y, z in cloud))
            build_map = Path(get_package_prefix('global_planning')) / 'lib/global_planning/build_map'
            subprocess.run([str(build_map), '--config', str(config), '--maps', str(maps)],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, check=True, timeout=30)
            height = robot['robots']['T01PA001']['geometry']['base_height']
            rclpy.init()
            node = rclpy.create_node('verify_fusion_odometry')
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            paths, statuses, local_states, modes, local_paths = [], [], [], [], []
            node.create_subscription(PathMessage, '/planning/global_path', paths.append, qos)
            node.create_subscription(PathMessage, '/planning/local_trajectory', local_paths.append, qos)
            node.create_subscription(String, '/global_planning/status', lambda msg: statuses.append(json.loads(msg.data)), qos)
            node.create_subscription(LocalStatus, '/local_planning/status', local_states.append, 10)
            node.create_subscription(Bool, '/navigation/enabled', lambda msg: modes.append(msg.data), qos)
            odom = node.create_publisher(Odometry, '/fusion_odom', 10)
            obsolete = node.create_publisher(Odometry, '/robot/odom', 10)
            joy = node.create_publisher(Joy, '/gamepad_status', 10)
            goals = node.create_publisher(PoseStamped, '/goal_pose', 10)
            broadcaster = StaticTransformBroadcaster(node)
            mount = TransformStamped()
            mount.header.frame_id = 'base_link'
            mount.child_frame_id = 'imuMain_link'
            mount.header.stamp = node.get_clock().now().to_msg()
            mount.transform.translation.z = .94
            mount.transform.rotation.w = 1.
            position, active, button = 0., False, None
            child = 'imuMain_link'

            def spin(duration=.1):
                deadline = time.monotonic() + duration
                while time.monotonic() < deadline:
                    # 注入与 Super-LIO 相同的原始 IMU 位姿，安装高度不能算到底盘上。
                    message = Odometry()
                    message.header.stamp = node.get_clock().now().to_msg()
                    message.header.frame_id = 'world'
                    message.child_frame_id = child
                    message.pose.pose.position.x = position
                    message.pose.pose.position.z = height + .94
                    message.pose.pose.orientation.w = 1.
                    (odom if active else obsolete).publish(message)
                    gamepad = Joy(axes=[0.] * 8, buttons=[0] * 11)
                    if button is not None:
                        gamepad.buttons[button] = 1
                    joy.publish(gamepad)
                    rclpy.spin_once(node, timeout_sec=.02)

            def wait(predicate, label, timeout=15.):
                deadline = time.monotonic() + timeout
                while not predicate() and time.monotonic() < deadline:
                    self.assertIsNone(process.poll(), '启动进程提前退出')
                    spin(.03)
                self.assertTrue(predicate(), label + ': ' + repr(statuses[-3:]))

            def goal():
                message = PoseStamped()
                message.header.stamp = node.get_clock().now().to_msg()
                message.header.frame_id = 'world'
                message.pose.position.x = 1.5
                message.pose.position.z = height
                message.pose.orientation.w = 1.
                goals.publish(message)

            with (folder / 'nodes.log').open('w+') as log:
                process = subprocess.Popen([
                    'ros2', 'launch', 'bringup', 'navigation.launch.py',
                    'config_dir:=' + str(config), 'maps_dir:=' + str(maps),
                    'cmd_topic:=/test/fusion_odom/cmd_vel'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    wait(lambda: len(node.get_subscriptions_info_by_topic('/fusion_odom')) == 3 and statuses,
                         '三个消费者未接入 fusion_odom', timeout=30.)
                    self.assertFalse(node.get_subscriptions_info_by_topic('/robot/odom'))
                    spin(.3)
                    goal()
                    wait(lambda: any('还没有收到定位' in item['reason'] for item in statuses), '旧话题仍被误用')
                    active = True
                    spin(.3)
                    before = len(statuses)
                    goal()
                    wait(lambda: any('还没有收到定位' in item['reason'] for item in statuses[before:]),
                         '缺少安装 TF 时不应直接使用 IMU 位姿')
                    broadcaster.sendTransform(mount)
                    spin(.3)
                    # 单个未来帧不能抬高已接收时间戳，阻止随后正常的定位进入规划。
                    future = Odometry()
                    future.header.stamp = node.get_clock().now().to_msg()
                    future.header.stamp.sec += 30
                    future.header.frame_id = 'world'
                    future.child_frame_id = child
                    future.pose.pose.position.z = height + .94
                    future.pose.pose.orientation.w = 1.
                    odom.publish(future)
                    spin(.3)
                    button = 7  # PA001 保留 Start 开启导航，请求当前位置的新路径。
                    wait(lambda: modes and modes[-1], '手柄未开启导航')
                    goal()
                    wait(lambda: any(message.poses for message in paths), '融合定位没有驱动全局规划')
                    self.assertAlmostEqual(next(message for message in paths if message.poses).poses[0].pose.position.x, 0.)
                    self.assertAlmostEqual(next(message for message in paths if message.poses).poses[0].pose.position.z, height)
                    wait(lambda: any(message.state in (LocalStatus.PREPARING, LocalStatus.FOLLOWING)
                                     for message in local_states), '局部规划未接收路径及定位')
                    wait(lambda: any(message.poses for message in local_paths),
                         '未来帧后恢复正常定位，局部规划仍应生成短路径')
                    button = 6  # PA001 保留 Back 手动接管后，移位应按融合定位刷新预览。
                    wait(lambda: modes and not modes[-1], '手动接管失败')
                    spin(1.2)  # 等待上一轮重规划应答完成，再开始独立的手动移位。
                    child = ''  # 兼容 Super-LIO 未填写 child_frame_id 的旧输出。
                    position = .4
                    wait(lambda: any(message.poses and abs(message.poses[0].pose.position.x - .4) < 1e-6
                                     for message in paths), '手柄协调器未使用融合定位重规划')
                    active = False
                    spin(1.2)
                    before = len(statuses)
                    goal()
                    wait(lambda: any('定位超过' in item['reason'] for item in statuses[before:]), '定位过期未被拒绝')
                    print(json.dumps({'checks': ['three_subscribers', 'legacy_topic_ignored', 'fusion_pose_planning',
                          'local_path_received', 'manual_pose_replan', 'stale_pose_rejected', 'odom_remapping',
                          'tf_required_and_recovered', 'imu_height_compensated', 'superlio_empty_child',
                          'future_frame_does_not_block_current_odometry', 'local_trajectory_after_future_frame']}, ensure_ascii=False))
                except Exception:
                    log.flush()
                    print((folder / 'nodes.log').read_text())
                    raise
                finally:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGTERM)
                        process.wait(timeout=5)
                    node.destroy_node()
                    rclpy.shutdown()


if __name__ == '__main__':
    os.environ.update(ROS_DOMAIN_ID='229', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    unittest.main()
