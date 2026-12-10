"""隔离 DDS 域验证新版速度消息、物理单位、非法输入和断流清零；不连接底盘。"""
import importlib.util
import os
from pathlib import Path
import time
import unittest
import subprocess
import sys

os.environ.update(ROS_DOMAIN_ID='230', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from yy_msgs.msg import Twist as VelocityCommand

path = Path(__file__).resolve().parents[1] / 'scripts/t01_velocity_bridge.py'
spec = importlib.util.spec_from_file_location('velocity_bridge_check', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class VelocityBridgeTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=[])
        self.node = None
        self.received = []
        self.observer = rclpy.create_node('velocity_contract_receiver')
        self.observer.create_subscription(VelocityCommand, '/test/contracts/vel_cmd', self.received.append, 10)

    def tearDown(self):
        if self.node is not None:
            self.node.destroy_node()
        self.observer.destroy_node()
        rclpy.shutdown()

    def start(self, dry_run=False):
        self.node = module.T01VelocityBridge(parameter_overrides=[
            Parameter('input_topic', value='/test/contracts/planner_cmd'),
            Parameter('output_topic', value='/test/contracts/vel_cmd'),
            Parameter('dry_run', value=dry_run)])
        # 等待测试订阅匹配；所有速度都在本机测试域、测试话题中传输。
        end = time.monotonic() + 3
        while not dry_run and self.node.publisher.get_subscription_count() == 0 and time.monotonic() < end:
            rclpy.spin_once(self.observer, timeout_sec=.02)
        if not dry_run:
            self.assertGreater(self.node.publisher.get_subscription_count(), 0)

    def receive(self, message):
        count = len(self.received)
        self.node.receive(message)
        self.wait_count(count + 1)
        return self.received[-1]

    def wait_count(self, count):
        end = time.monotonic() + 2
        while len(self.received) < count and time.monotonic() < end:
            rclpy.spin_once(self.observer, timeout_sec=.02)
        self.assertEqual(len(self.received), count)

    @staticmethod
    def command(speed=.2, yaw_rate=.15):
        message = Twist()
        message.linear.x, message.angular.z = speed, yaw_rate
        return message

    def test_source_priority_units_and_yaw_sign_reach_typed_receiver(self):
        self.start()
        for speed, yaw_rate in ((.2, .15), (-.2, -.15), (0., .6), (0., -.6), (1e-7, 0.)):
            output = self.receive(self.command(speed, yaw_rate))
            self.assertEqual((output.source, output.priority), ('1', 10))
            self.assertEqual((output.linear.x, output.angular.z), (speed, yaw_rate))
            self.assertEqual((output.linear.y, output.linear.z, output.angular.x, output.angular.y), (0., 0., 0., 0.))

    def test_nonfinite_overspeed_and_unsupported_components_clear_previous_motion(self):
        self.start()
        invalid = [self.command(float('nan')), self.command(float('inf')), self.command(.41), self.command(0., .61)]
        lateral = self.command(); lateral.linear.y = .1; invalid.append(lateral)
        for message in invalid:
            self.receive(self.command())
            output = self.receive(message)
            self.assertEqual((output.linear.x, output.angular.z), (0., 0.))

    def test_missing_planner_input_sends_one_stop_and_fresh_input_recovers(self):
        self.start()
        # 即使是很小的非零输出，断流后也必须有明确的零速度帧。
        self.receive(self.command(speed=1e-7, yaw_rate=0.))
        self.node.last_input -= self.node.timeout + .1
        self.node.check_timeout()
        self.wait_count(2)
        self.assertEqual((self.received[-1].linear.x, self.received[-1].angular.z), (0., 0.))
        self.assertFalse(self.node.active)
        self.node.check_timeout()
        rclpy.spin_once(self.observer, timeout_sec=.05)
        self.assertEqual(len(self.received), 2)
        self.assertEqual(self.receive(self.command()).linear.x, .2)

    def test_dry_run_creates_no_robot_publisher(self):
        self.start(dry_run=True)
        self.node.receive(self.command())
        self.node.check_timeout()
        self.assertIsNone(self.node.publisher)
        self.assertFalse(self.observer.get_publishers_info_by_topic('/test/contracts/vel_cmd'))
        self.assertEqual(self.received, [])

    def test_out_of_range_priority_and_invalid_timeout_reject_startup(self):
        # 子进程在创建速度发布者之前退出，错误配置不能绕过契约边界。
        for setting, reason in [('priority:=101', 'priority'), ('command_timeout:=0.0', 'command_timeout')]:
            result = subprocess.run([sys.executable, str(path), '--ros-args', '-p', setting],
                                    text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=5)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(reason, result.stdout)


if __name__ == '__main__':
    unittest.main()
