"""真实 C++ 进程回归：命名映射、时间保护、20 Hz 取样与 10 Hz 状态发布。"""
import copy
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from yy_msgs.msg import JointFb, JointFbArray
from builtin_interfaces.msg import Time


class JointFeedbackTest(unittest.TestCase):
    def setUp(self):
        rclpy.init();self.node=rclpy.create_node('joint_feedback_fixture')
        self.publisher=self.node.create_publisher(JointFbArray,'/fixture_joint_status',qos_profile_sensor_data)
        self.received=[]
        self.node.create_subscription(JointState,'/fixture_joint_tf',lambda msg:self.received.append((time.monotonic(),msg)),10)
        self.message=JointFbArray()
        self.message.joints=[JointFb(name=name,frame_id=name+'_link',pos=float(position)) for name,position in
            [('left_wheel',1.8486),('waist_lift',-.9613),('right_arm_joint_1',2.7565),('waist_joint',1.5694),('right_wheel',.4303)]]
        self.message.motor_cnt=len(self.message.joints)
        self.age=0.;self.fixed_stamp=None;self.send=True
        def publish():
            if not self.send:return
            self.message.header.stamp=copy.deepcopy(self.fixed_stamp) if self.fixed_stamp is not None else (
                self.node.get_clock().now()-Duration(seconds=self.age)).to_msg()
            self.publisher.publish(self.message)
        self.node.create_timer(.002,publish)
        self.log=tempfile.TemporaryFile(mode='w+')
        binary=Path(get_package_prefix('robot_description'))/'lib/robot_description/joint_feedback_node'
        self.process=subprocess.Popen([str(binary),'--ros-args','-p','input_topic:=/fixture_joint_status',
            '-p','output_topic:=/fixture_joint_tf'],stdout=self.log,stderr=self.log)
        self.wait(lambda:self.received)

    def tearDown(self):
        self.process.send_signal(signal.SIGINT)
        try:self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:self.process.kill();self.process.wait(timeout=3)
        self.log.close();self.node.destroy_node();rclpy.try_shutdown()

    def spin(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(self.node,timeout_sec=.01)

    def wait(self,predicate,seconds=3):
        end=time.monotonic()+seconds
        while not predicate() and time.monotonic()<end:
            self.assertIsNone(self.process.poll());rclpy.spin_once(self.node,timeout_sec=.01)
        self.assertTrue(predicate())

    def assert_stream_stops(self):
        # 允许清空一次已经取样的 pending，之后不能用旧帧延长状态心跳。
        self.spin(.25);count=len(self.received);self.spin(.25)
        self.assertEqual(len(self.received),count)

    def test_named_frames_lift_zero_and_order(self):
        expected={'wheel_left_Joint':1.8486,'body_up':0.,'body_yaw_Joint':1.5694,'wheel_right_Joint':.4303}
        for order in [self.message.joints,list(reversed(self.message.joints))]:
            self.message.joints=order;self.spin(.2)
            output=self.received[-1][1]
            self.assertEqual(set(output.name),set(expected))
            for name,value in zip(output.name,output.position):self.assertAlmostEqual(value,expected[name],places=5)
            self.assertFalse(output.velocity);self.assertFalse(output.effort)

    def test_stale_rotation_and_explicit_lift_exception(self):
        self.message.joints[0].stale=True;self.message.joints[1].stale=True
        self.message.joints[3].pos=float('nan');self.spin(.3)
        output=self.received[-1][1]
        self.assertEqual(set(output.name),{'body_up','wheel_right_Joint'})
        self.assertEqual(output.position[output.name.index('body_up')],0.)

    def test_bad_count_identity_and_duplicate_recover(self):
        original=copy.deepcopy(self.message)
        for change in ['count','identity','duplicate']:
            self.message=copy.deepcopy(original)
            if change=='count':self.message.motor_cnt-=1
            elif change=='identity':self.message.joints[0].name='wrong'
            else:
                self.message.joints.append(copy.deepcopy(self.message.joints[0]));self.message.motor_cnt+=1
            self.assert_stream_stops()
            count=len(self.received);self.message=copy.deepcopy(original)
            self.wait(lambda:len(self.received)>count)

    def test_stale_future_and_duplicate_stamps_do_not_poison_current_input(self):
        for age in [1.,-1.]:
            self.age=age;self.assert_stream_stops()
            self.age=0.;count=len(self.received);self.wait(lambda:len(self.received)>count)
        self.fixed_stamp=copy.deepcopy(self.received[-1][1].header.stamp)
        self.assert_stream_stops()
        self.fixed_stamp=Time(sec=-1);self.assert_stream_stops()
        count=len(self.received);self.fixed_stamp=None;self.wait(lambda:len(self.received)>count)

    def test_high_rate_input_output_10hz_and_disconnect(self):
        self.received.clear();self.spin(1.2)
        self.assertGreaterEqual(len(self.received),10);self.assertLessEqual(len(self.received),13)
        stamps=[msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec for _,msg in self.received]
        self.assertTrue(all(b>a for a,b in zip(stamps,stamps[1:])))
        self.assertLess(time.monotonic()-self.received[-1][0],.2)
        self.send=False;self.assert_stream_stops()


if __name__=='__main__':
    os.environ.update(ROS_DOMAIN_ID='94',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    unittest.main()
