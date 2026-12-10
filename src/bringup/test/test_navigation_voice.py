"""真实C++语音节点+模拟audioService；仅在本机隔离DDS域运行，不播放音频。"""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import QoSProfile, DurabilityPolicy
from robot_interfaces.msg import RobotHealth
from yy_msgs.srv import AudioService
from planning_interfaces.msg import LocalStatus
from std_msgs.msg import String
import yaml


class NavigationVoiceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.update(ROS_DOMAIN_ID='207', ROS_LOCALHOST_ONLY='1')
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('voice_test_fixture')
        self.calls = []
        self.response_code = AudioService.Response.OK
        self.delay = 0.
        self.stamp_offset = 0.
        self.invalid_local_stamp = False
        self.global_override = None
        self.service = self.node.create_service(AudioService, '/audioService', self.audio)
        self.health_pub = self.node.create_publisher(RobotHealth, '/localization/health', 1)
        self.visual_pub = self.node.create_publisher(RobotHealth, '/visual_obstacles/health', 1)
        self.visual = RobotHealth(); self.visual.level = RobotHealth.OK
        self.visual.message = 'ground=ok patches=20; left=ok objects=0; right=ok objects=0; partial_boxes=0'
        self.visual_publish = False
        self.local_pub = self.node.create_publisher(LocalStatus, '/local_planning/status', 1)
        self.global_pub = self.node.create_publisher(String, '/global_planning/status',
            QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.health = RobotHealth(); self.health.level = RobotHealth.OK
        self.local = LocalStatus(); self.local.ready = self.local.inputs_valid = True
        self.local.stationary = True
        self.global_state = dict(state='idle', task_id='', ready=True, task_active=False,
            navigation_enabled=False, path_stamp=1000000000)
        self.local.path_stamp.sec = 1
        self.folder = tempfile.TemporaryDirectory()
        self.process = None
        self.log = open(Path(self.folder.name) / 'node.log', 'w+')

    def tearDown(self):
        if self.process is not None:
            self.process.terminate()
            try: self.process.wait(timeout=5)
            except subprocess.TimeoutExpired: self.process.kill(); self.process.wait()
        self.node.destroy_node(); self.log.close(); self.folder.cleanup()

    def audio(self, request, response):
        # 模拟受理、拒绝及超时，永远不连接真实音频设备。
        self.calls.append(dict(text=request.text, source=request.request_source,
            mode=request.mode, priority=request.priority, time=time.monotonic()))
        if self.delay: time.sleep(self.delay)
        response.result_code = self.response_code
        return response

    def start(self, **overrides):
        parameters = dict(check_period=.1, ready_hold=.2, obstacle_hold=.15, blocked_hold=.3,
            status_timeout=1.2, obstacle_repeat_interval=.8, clear_hold=.3,
            minimum_request_interval=.12, request_timeout=.25)
        parameters.update(overrides)
        config = Path(self.folder.name) / 'voice.yaml'
        config.write_text(yaml.safe_dump({'navigation_voice': {'ros__parameters': parameters}}))
        executable = Path(get_package_prefix('bringup')) / 'lib/bringup/navigation_voice_node'
        self.process = subprocess.Popen([str(executable), '--ros-args', '--params-file', str(config)],
            stdout=self.log, stderr=subprocess.STDOUT,
            env=dict(os.environ, ROS_DOMAIN_ID='207', ROS_LOCALHOST_ONLY='1'))
        self.wait(lambda: self.local_pub.get_subscription_count() > 0)

    def step(self, publish=True):
        if publish:
            stamp = rclpy.time.Time(nanoseconds=self.node.get_clock().now().nanoseconds + int(self.stamp_offset * 1e9)).to_msg()
            self.health.header.stamp = self.local.header.stamp = stamp
            if self.invalid_local_stamp:
                self.local.header.stamp = rclpy.time.Time().to_msg()
                self.local.header.stamp.sec = -1
            self.global_state['stamp'] = stamp.sec + stamp.nanosec * 1e-9
            self.health_pub.publish(self.health); self.local_pub.publish(self.local)
            if self.visual_publish:
                self.visual.header.stamp = stamp
                self.visual_pub.publish(self.visual)
            self.global_pub.publish(String(data=self.global_override if self.global_override is not None else json.dumps(self.global_state)))
        rclpy.spin_once(self.node, timeout_sec=.025)
        if self.process is not None and self.process.poll() is not None:
            self.log.seek(0); self.fail(self.log.read())

    def run_for(self, seconds, publish=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end: self.step(publish)

    def wait(self, predicate, timeout=4):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end: self.step()
        self.assertTrue(predicate(), str(self.calls))

    def navigate(self, task='goal-1'):
        self.global_state.update(state='path', task_id=task, task_active=True, navigation_enabled=True)
        self.local.navigation_active = True

    def start_visual_voice(self, enabled=True):
        # 使用生产配置里的新增文案；既有导航状态仍按原用例发布，不改其触发条件。
        config = Path(__file__).resolve().parents[1]/'config/navigation_voice.yaml'
        texts = yaml.safe_load(config.read_text())['navigation_voice']['ros__parameters']['texts']
        texts['ready'] = ''
        self.visual_publish = True
        self.start(texts=texts, **{'visual_health.enabled': enabled, 'visual_health.hold_sec': .15})

    def test_visual_ready_error_detail_recovery_and_deduplication(self):
        self.start_visual_voice()
        self.wait(lambda: len(self.calls) == 1)
        self.assertEqual(self.calls[-1]['text'], '视觉障碍物感知已就绪')
        self.run_for(.9); self.assertEqual(len(self.calls), 1)
        self.visual.level = RobotHealth.ERROR
        self.visual.message = 'ground=local_ground_fit_rejected; left=ground_timeout; right=ground_timeout'
        self.wait(lambda: len(self.calls) == 2)
        self.assertEqual(self.calls[-1]['text'], '视觉障碍物感知异常，地面检测失败')
        self.visual.message += ' rms_m=0.02 fit_ms=12'
        self.run_for(.9); self.assertEqual(len(self.calls), 2)
        self.visual.level = RobotHealth.OK
        self.visual.message = 'ground=ok; left=ok; right=ok'
        self.wait(lambda: len(self.calls) == 3)
        self.assertEqual(self.calls[-1]['text'], '视觉障碍物感知已就绪')

    def test_visual_side_error_critical_and_partial_dimensions(self):
        self.visual.level = RobotHealth.WARN
        self.visual.message = 'ground=ok; left=image_tf_unavailable; right=ok'
        self.start_visual_voice()
        self.wait(lambda: len(self.calls) == 1)
        self.assertEqual(self.calls[-1]['text'], '视觉障碍物感知异常，左侧相机图像时刻的坐标变换不可用')
        self.visual.level = RobotHealth.CRITICAL
        self.visual.message = 'calibration=missing chain; ground=no_cloud_input; left=calibration_unavailable; right=calibration_unavailable'
        self.wait(lambda: len(self.calls) == 2)
        self.assertEqual(self.calls[-1]['text'], '视觉障碍物感知异常，标定参数加载失败')
        self.visual.level = RobotHealth.WARN
        self.visual.message = 'ground=ok; left=ok; right=ok; partial_boxes=1'
        self.wait(lambda: len(self.calls) == 3)
        self.assertEqual(self.calls[-1]['text'], '视觉障碍物感知异常，目标尺寸不完整')

    def test_visual_switch_flapping_and_heartbeat_timeout(self):
        self.start_visual_voice()
        self.wait(lambda: len(self.calls) == 1)
        self.visual.level = RobotHealth.ERROR
        self.visual.message = 'ground=ok; left=detection_timeout; right=detection_timeout'
        self.run_for(.06)
        self.visual.level = RobotHealth.OK; self.visual.message = 'ground=ok; left=ok; right=ok'
        self.run_for(.4); self.assertEqual(len(self.calls), 1)
        self.visual_publish = False
        self.wait(lambda: len(self.calls) == 2)
        self.assertEqual(self.calls[-1]['text'], '视觉障碍物感知异常，健康状态超时')

    def test_visual_disabled_keeps_original_navigation_voice(self):
        self.visual.level = RobotHealth.ERROR; self.visual.message = 'ground=local_ground_fit_rejected'
        self.visual_publish = True
        self.start(**{'visual_health.enabled': False, 'texts.engine_building': '构建文本',
                      'texts.engine_built': '完成文本', 'texts.visual_ready': '不应播报'})
        self.wait(lambda: len(self.calls) == 1)
        self.assertEqual(self.calls[0]['text'], '机器人自检完毕，可以开始导航')
        self.run_for(1.); self.assertEqual(len(self.calls), 1)

    def test_visual_rejects_stale_future_stamps_and_empty_text(self):
        # 第三方/旧缓存不能授权播报；空文案也不能变成 SDK 的停止指令。
        self.visual_publish = True
        config = Path(__file__).resolve().parents[1]/'config/navigation_voice.yaml'
        texts = yaml.safe_load(config.read_text())['navigation_voice']['ros__parameters']['texts']
        texts.update(ready='', visual_ready='')
        self.stamp_offset = -5.
        self.start(texts=texts, **{'visual_health.enabled': True, 'visual_health.hold_sec': .15})
        self.run_for(.35); self.assertFalse(self.calls)
        self.stamp_offset = 5.
        self.run_for(.35); self.assertFalse(self.calls)
        self.stamp_offset = 0.
        self.run_for(.5); self.assertFalse(self.calls)
        self.visual.level = RobotHealth.ERROR
        self.visual.message = 'ground=ok; left=detection_timeout; right=detection_timeout'
        self.wait(lambda: len(self.calls) == 1)
        self.assertEqual(self.calls[-1]['text'], '视觉障碍物感知异常，左右相机检测数据超时')

    def test_ready_needs_all_components_but_no_goal_and_is_once(self):
        self.health.level = RobotHealth.WARN
        self.start(request_source='VoiceRegression', priority=10)
        self.run_for(.4); self.assertFalse(self.calls)
        self.health.level = RobotHealth.OK; self.local.inputs_valid = False
        self.run_for(.4); self.assertFalse(self.calls)
        self.local.inputs_valid = True; self.global_state['ready'] = False
        self.run_for(.4); self.assertFalse(self.calls)
        self.global_state['ready'] = True
        self.wait(lambda: len(self.calls) == 1)
        self.assertEqual(self.calls[0]['text'], '机器人自检完毕，可以开始导航')
        self.assertEqual((self.calls[0]['source'], self.calls[0]['mode'], self.calls[0]['priority']), ('VoiceRegression', 0, 10))
        self.health.level = RobotHealth.WARN; self.run_for(.2)
        self.health.level = RobotHealth.OK; self.run_for(1.)
        self.assertEqual(len(self.calls), 1)
        logs = Path(self.log.name).read_text()
        self.assertIn('Audio request sent:', logs)
        self.assertIn('Audio request accepted:', logs)

    def test_ready_with_a_goal_in_manual_preview(self):
        # 107现场已有预览目标但没有正式导航；不应因此永远抑制自检。
        self.global_state.update(state='path', task_id='preview-goal', task_active=True,
                                 navigation_enabled=False)
        self.start()
        self.wait(lambda: len(self.calls) == 1)
        self.assertEqual(self.calls[0]['text'], '机器人自检完毕，可以开始导航')
        self.run_for(.9); self.assertEqual(len(self.calls), 1)

    def test_ready_is_suppressed_during_formal_navigation(self):
        self.navigate()
        self.start()
        self.run_for(.6); self.assertFalse(self.calls)
        self.global_state['navigation_enabled'] = False
        self.local.navigation_active = False
        self.wait(lambda: len(self.calls) == 1)
        self.assertEqual(self.calls[0]['text'], '机器人自检完毕，可以开始导航')

    def test_topic_preview_manual_and_old_path_cannot_trigger_voice(self):
        self.start(**{'texts.ready': ''})
        self.local.route_obstructed = self.local.dynamic_route_obstructed = True
        self.run_for(.5); self.assertFalse(self.calls)
        self.navigate(); self.local.path_stamp.sec = 2
        self.run_for(.5); self.assertFalse(self.calls)
        self.local.path_stamp.sec = 1; self.local.stationary = False
        self.local.has_executable_trajectory = True
        self.wait(lambda: any(c['text'] == '请让一下谢谢' for c in self.calls))
        self.assertFalse(any(c['text'] == '我的路线被遮挡了' for c in self.calls))
        self.local.stationary = True; self.local.has_executable_trajectory = False
        self.wait(lambda: any(c['text'] == '我的路线被遮挡了' for c in self.calls))
        index = next(i for i,c in enumerate(self.calls) if c['text'] == '我的路线被遮挡了')
        self.run_for(1.)
        self.assertTrue(all(c['text'] == '我的路线被遮挡了' for c in self.calls[index:]))

    def test_rotation_solver_failure_and_invalid_input_are_not_obstruction(self):
        self.start(**{'texts.ready': ''}); self.navigate()
        self.local.has_executable_trajectory = True  # 已停稳但有原地转向动作。
        self.run_for(.5); self.assertFalse(self.calls)
        self.local.has_executable_trajectory = False  # 单次求解失败，没有障碍证据。
        self.run_for(.5); self.assertFalse(self.calls)
        self.local.route_obstructed = self.local.dynamic_route_obstructed = True
        self.local.inputs_valid = False
        self.run_for(.5); self.assertFalse(self.calls)
        self.local.inputs_valid = True
        self.run_for(.1)
        self.local.route_obstructed = self.local.dynamic_route_obstructed = False
        self.run_for(.5); self.assertFalse(self.calls)

    def test_arrived_is_current_task_once_and_never_a_latched_old_result(self):
        self.global_state.update(state='arrived', task_id='old', navigation_enabled=True)
        self.start(**{'texts.ready': ''}); self.run_for(.4); self.assertFalse(self.calls)
        self.navigate(); self.run_for(.3)
        self.global_state.update(state='replanning')  # 同一目标刷新路径不改变任务。
        self.run_for(.2)
        self.global_state.update(state='arrived', task_active=False, navigation_enabled=False)
        self.wait(lambda: len(self.calls) == 1)
        self.assertEqual(self.calls[0]['text'], '到达导航点')
        self.run_for(1.); self.assertEqual(len(self.calls), 1)
        self.navigate('goal-2'); self.run_for(.3)
        self.global_state.update(state='arrived', task_active=False)
        self.wait(lambda: len(self.calls) == 2)

    def test_takeover_and_cancel_drop_obstacle_events(self):
        self.start(**{'texts.ready': ''}); self.navigate()
        self.local.route_obstructed = self.local.dynamic_route_obstructed = True
        self.wait(lambda: len(self.calls) > 0)
        self.global_state['navigation_enabled'] = False
        self.local.navigation_active = False
        self.run_for(.3); count = len(self.calls)
        self.run_for(1.); self.assertEqual(len(self.calls), count)
        self.global_state.update(state='idle', task_active=False)
        self.run_for(.5); self.assertEqual(len(self.calls), count)
        self.global_state.update(state='arrived')  # 手动接管后的迟到状态不能恢复播报权限。
        self.run_for(.4); self.assertEqual(len(self.calls), count)

    def test_rejected_and_failed_requests_have_bounded_retries(self):
        for code in [AudioService.Response.REJECTED, AudioService.Response.FAILED]:
            with self.subTest(code=code):
                # 重建节点使两种受理失败独立执行，最多两次一次性事件请求。
                self.response_code = code
                self.start(**{'texts.ready': '自检测试'})
                self.wait(lambda: len(self.calls) >= 2)
                self.run_for(1.); self.assertEqual(len(self.calls), 2)
                self.process.terminate(); self.process.wait(timeout=5); self.process = None
                self.calls.clear(); self.run_for(.15)

    def test_acceptance_timeout_does_not_blindly_repeat_once_event(self):
        self.delay = .6
        self.start()
        self.wait(lambda: len(self.calls) == 1)
        self.run_for(1.3)
        self.assertEqual(len(self.calls), 1)

    def test_empty_text_does_not_stop_other_audio_and_stale_input_is_ignored(self):
        self.start(**{'texts.ready': '', 'texts.yield': '', 'texts.blocked': '', 'texts.arrived': ''})
        self.navigate(); self.local.route_obstructed = self.local.dynamic_route_obstructed = True
        self.run_for(.7); self.assertFalse(self.calls)
        self.global_state.update(state='arrived', task_active=False)
        self.run_for(.7); self.assertFalse(self.calls)
        self.run_for(1.5, publish=False); self.assertFalse(self.calls)

    def test_stale_and_future_messages_cannot_authorize_obstacle_voice(self):
        self.stamp_offset = -5.
        self.start(**{'texts.ready': ''}); self.navigate()
        self.local.route_obstructed = self.local.dynamic_route_obstructed = True
        self.run_for(.5); self.assertFalse(self.calls)
        self.stamp_offset = 5.
        self.run_for(.5); self.assertFalse(self.calls)
        self.stamp_offset = 0.
        self.wait(lambda: bool(self.calls))

    def test_service_appearing_after_takeover_does_not_play_expired_obstacle(self):
        self.node.destroy_service(self.service)
        self.start(**{'texts.ready': ''}); self.navigate()
        self.local.route_obstructed = self.local.dynamic_route_obstructed = True
        self.run_for(.6); self.assertFalse(self.calls)
        self.global_state['navigation_enabled'] = False
        self.local.navigation_active = False
        self.run_for(.3)
        self.service = self.node.create_service(AudioService, '/audioService', self.audio)
        self.run_for(.8); self.assertFalse(self.calls)
        self.navigate('new-goal')
        self.wait(lambda: bool(self.calls))

    def test_malformed_status_and_negative_stamp_are_ignored_then_recover(self):
        self.global_override = '{}'
        self.start(); self.run_for(.4); self.assertFalse(self.calls)
        self.global_override = None; self.invalid_local_stamp = True
        self.run_for(.4); self.assertFalse(self.calls)
        self.invalid_local_stamp = False
        self.wait(lambda: len(self.calls) == 1)

    def test_invalid_priority_timing_and_source_are_rejected(self):
        executable = Path(get_package_prefix('bringup')) / 'lib/bringup/navigation_voice_node'
        # 无效配置直接退出，不创建音频请求，也不进入忙等循环。
        for overrides in [dict(priority=101), dict(priority=-1), dict(ready_hold=0.),
                          dict(check_period=.01), dict(request_source='')]:
            with self.subTest(overrides=overrides):
                config = Path(self.folder.name) / 'invalid.yaml'
                config.write_text(yaml.safe_dump({'navigation_voice': {'ros__parameters': overrides}}))
                result = subprocess.run([str(executable), '--ros-args', '--params-file', str(config)],
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=5)
                self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertFalse(self.calls)

    def test_all_four_nested_yaml_texts_and_request_fields_are_configurable(self):
        # 与生产YAML一样使用嵌套texts，实际服务收到的四条文案必须全部来自配置。
        self.start(texts={'ready': '配置自检', 'yield': '配置让行', 'blocked': '配置遮挡', 'arrived': '配置到点'},
                   request_source='ConfiguredNavigation', priority=17)
        self.wait(lambda: len(self.calls) == 1)
        self.navigate(); self.local.stationary = False; self.local.has_executable_trajectory = True
        self.local.route_obstructed = self.local.dynamic_route_obstructed = True
        self.wait(lambda: len(self.calls) == 2)
        self.local.stationary = True; self.local.has_executable_trajectory = False
        self.wait(lambda: len(self.calls) == 3)
        self.global_state.update(state='arrived', task_active=False, navigation_enabled=False)
        self.wait(lambda: len(self.calls) == 4)
        self.assertEqual([c['text'] for c in self.calls], ['配置自检', '配置让行', '配置遮挡', '配置到点'])
        self.assertTrue(all((c['source'], c['mode'], c['priority']) == ('ConfiguredNavigation', 0, 17) for c in self.calls))


if __name__ == '__main__':
    unittest.main()
