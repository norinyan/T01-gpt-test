"""隔离测试速度编码、零速度和默认演练；LCM 总线始终使用 mock。"""
import unittest
from unittest.mock import patch

import rclpy
from geometry_msgs.msg import Twist

from gamepad_pkg import gamepad_lcmt
from ros2_to_lcm import ROS2LCMBridge


class BridgeTest(unittest.TestCase):
    def setUp(self):
        self.bus_factory = patch('ros2_to_lcm.lcm.LCM').start()
        self.node = None

    def tearDown(self):
        if self.node is not None:
            self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        patch.stopall()

    def start(self, dry_run=False):
        # 覆盖 ROS 参数即可测试正式路径，避免为测试新增运行接口。
        rclpy.init(args=[] if dry_run else ['--ros-args', '-p', 'dry_run:=false'])
        self.node = ROS2LCMBridge()
        return self.bus_factory.return_value

    @staticmethod
    def velocity(v=.2, w=.15):
        message = Twist()
        message.linear.x, message.angular.z = v, w
        return message

    def last_message(self, bus):
        channel, payload = bus.publish.call_args.args
        self.assertEqual(channel, 'NAVIGATION_CHANNEL')
        return gamepad_lcmt.decode(payload)

    def test_default_dry_run_never_creates_lcm_bus(self):
        self.start(dry_run=True)
        self.node.update_cmd(self.velocity())
        self.node.update_cmd(Twist())
        self.assertTrue(self.node.dry_run)
        self.bus_factory.assert_not_called()

    def test_velocity_units_sign_and_neutral_triggers(self):
        bus = self.start()
        self.node.update_cmd(self.velocity())
        message = self.last_message(bus)
        self.assertAlmostEqual(message.leftStickAnalog[1], .2, places=6)
        self.assertAlmostEqual(message.rightStickAnalog[0], -.15, places=6)
        self.assertEqual(message.leftStickAnalog[0], 0.)
        self.assertEqual((message.leftTriggerAnalog, message.rightTriggerAnalog), (.5, .5))
        self.assertEqual((message.back, message.b), (0, 0))

    def test_zero_clears_nonzero_command_once(self):
        bus = self.start()
        self.node.update_cmd(self.velocity())
        self.node.update_cmd(Twist())
        self.node.update_cmd(Twist())
        self.assertEqual(bus.publish.call_count, 2)
        self.assertEqual(self.last_message(bus).leftStickAnalog[1], 0.)
        self.assertEqual(self.last_message(bus).rightStickAnalog[0], 0.)

    def test_invalid_float64_clears_previous_command(self):
        bus = self.start()
        # 非有限值和无法编码成 float32 的速度均应变成停车帧。
        for invalid in (float('nan'), float('inf'), 1e300):
            with self.subTest(value=invalid):
                self.node.update_cmd(self.velocity())
                self.node.update_cmd(self.velocity(v=invalid))
                self.assertEqual(self.last_message(bus).leftStickAnalog[1], 0.)
                self.assertEqual(self.last_message(bus).rightStickAnalog[0], 0.)

    def test_each_nonzero_input_is_forwarded_without_rate_reduction(self):
        bus = self.start()
        for _ in range(20):
            self.node.update_cmd(self.velocity())
        self.assertEqual(bus.publish.call_count, 20)


if __name__ == '__main__':
    unittest.main()
