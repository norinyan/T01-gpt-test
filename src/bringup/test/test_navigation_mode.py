"""隔离域运行完整 C++ 节点，回归模式边沿、失联、异步重规划和定位校验。"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
import unittest
import yaml

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.duration import Duration
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry,Path as PathMessage
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool,String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster


class NavigationModeTest(unittest.TestCase):
    # 同一组真实进程行为检查分别覆盖新旧运控，避免只改测试发键而漏掉兼容行为。
    robot_id='T01PA00200001'
    start_button,manual_button=0,1
    start_key,manual_key='A','B'
    unused_buttons=(6,7)

    def setUp(self):
        rclpy.init();self.node=rclpy.create_node('navigation_mode_fixture')
        self.executor=MultiThreadedExecutor(num_threads=2);self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,daemon=True)
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.modes=[];self.status=[];self.requests=[];self.gate=threading.Event();self.gate.set()
        self.node.create_subscription(Bool,'/navigation/enabled',lambda msg:self.modes.append(msg.data),latched)
        self.node.create_subscription(String,'/navigation/control_status',lambda msg:self.status.append(json.loads(msg.data)),latched)
        self.buttons=set();self.send_joy=True;self.bad_joy=False;self.age=0.;self.position=0.;self.negative_stamp=False
        self.child='base_link';self.quaternion_w=1.;self.yaw=0.;self.reply_success=True;self.reply_message='ok'
        self.joy=self.node.create_publisher(Joy,'/gamepad_status',qos_profile_sensor_data)
        self.odom=self.node.create_publisher(Odometry,'/fusion_odom',qos_profile_sensor_data)
        self.path=self.node.create_publisher(PathMessage,'/planning/global_path',latched)
        self.static_tf=StaticTransformBroadcaster(self.node)
        def joy():
            if self.send_joy:
                msg=Joy(axes=[0.]*8,buttons=[int(i in self.buttons) for i in range(11)])
                if self.bad_joy:msg.axes[0]=float('nan')
                self.joy.publish(msg)
        def odom():
            msg=Odometry();msg.header.frame_id='world';msg.child_frame_id=self.child
            msg.header.stamp=(self.node.get_clock().now()-Duration(seconds=self.age)).to_msg()
            if self.negative_stamp:msg.header.stamp.sec=-1;msg.header.stamp.nanosec=0
            msg.pose.pose.position.x=self.position
            msg.pose.pose.orientation.z=math.sin(self.yaw/2);msg.pose.pose.orientation.w=self.quaternion_w*math.cos(self.yaw/2)
            self.odom.publish(msg)
        self.node.create_timer(.02,joy);self.node.create_timer(.005,odom)
        def replan(request,response):
            self.requests.append(time.monotonic());self.gate.wait(timeout=3)
            response.success=self.reply_success;response.message=self.reply_message;return response
        self.node.create_service(Trigger,'/global_node/replan',replan,callback_group=ReentrantCallbackGroup())
        self.log=tempfile.TemporaryFile(mode='w+');self.process=None;self.thread.start()

    def tearDown(self):
        self.gate.set()
        if self.process:
            self.process.send_signal(signal.SIGINT)
            try:self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait(timeout=3)
        self.executor.shutdown();self.thread.join(timeout=3)
        self.node.destroy_node();rclpy.try_shutdown();self.log.close()

    def wait(self,predicate,seconds=3):
        end=time.monotonic()+seconds
        while not predicate() and time.monotonic()<end:
            if self.process and self.process.poll() is not None:
                self.log.seek(0);self.fail(self.log.read())
            time.sleep(.01)
        if not predicate():
            self.log.seek(0);self.fail('condition timeout: '+repr(self.status[-4:])+'\n'+self.log.read())

    def start(self,*held,use_defaults=False,buttons=None):
        self.buttons=set(held)
        binary=Path(get_package_prefix('bringup'))/'lib/bringup/navigation_mode_node'
        command=[str(binary)]
        if not use_defaults:
            # 使用实际配置文件驱动进程，期望键位由各测试类独立声明。
            if buttons is None:
                config=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/navigation_mode.yaml').read_text())
                buttons=config['robots'].get(self.robot_id,config['default'])
            command+=['--ros-args','-p','start_button:='+str(buttons['start_button']),
                      '-p','manual_button:='+str(buttons['manual_button'])]
        self.process=subprocess.Popen(command,stdout=self.log,stderr=self.log)
        self.wait(lambda:self.modes and self.joy.get_subscription_count()>0);time.sleep(.15)

    def press(self,*buttons):
        self.buttons=set(buttons);time.sleep(.08)

    def arm(self):
        # 两套按键均须先释放再按下，不能靠启动时按住或失联恢复自动接入。
        self.press();self.press(self.start_button);self.wait(lambda:self.modes[-1])

    def test_start_requires_release_and_manual_has_priority(self):
        self.start(self.start_button);self.assertFalse(self.modes[-1]);self.arm()
        self.assertIn(self.manual_key+' 切手动；'+self.start_key, self.status[0]['reason'])
        self.press(self.manual_button,self.start_button);self.wait(lambda:not self.modes[-1])
        self.press(self.start_button);self.assertFalse(self.modes[-1]);self.arm()
        self.press(self.manual_button);self.wait(lambda:not self.modes[-1])

    def test_other_mapping_does_not_change_authorization(self):
        # 00001 的 Back/Start 不授权；00003 的 A/B 不授权，也不能接管。
        self.start()
        for button in self.unused_buttons:
            self.press(button);self.assertFalse(self.modes[-1])
        self.arm()
        for button in self.unused_buttons:
            self.press(button);self.assertTrue(self.modes[-1])

    def test_standalone_defaults_keep_legacy_mapping(self):
        # 独立启动未传按键参数时保持旧行为。
        self.start(use_defaults=True)
        self.press(0);self.assertFalse(self.modes[-1])
        self.press(7);self.wait(lambda:self.modes[-1])
        self.press(1);self.assertTrue(self.modes[-1])
        self.press(6);self.wait(lambda:not self.modes[-1])

    def test_invalid_or_identical_buttons_fail_before_startup(self):
        # 独立运行也必须校验参数，避免非法按键或一键兼任启动/接管。
        binary=Path(get_package_prefix('bringup'))/'lib/bringup/navigation_mode_node'
        for start,manual in ((-1,1),(11,1),(0,0)):
            with self.subTest(start=start,manual=manual):
                result=subprocess.run([str(binary),'--ros-args','-p','start_button:='+str(start),
                    '-p','manual_button:='+str(manual)],capture_output=True,text=True,timeout=5)
                self.assertNotEqual(result.returncode,0)
                self.assertIn('distinct button indices in [0, 10]',result.stderr)

    def test_other_sdk_buttons_can_start_and_take_over(self):
        # 非 A/B/Back/Start 也可配置；高下标按钮同样保持接管优先。
        self.start(buttons={'start_button':2,'manual_button':10})
        self.press(2);self.wait(lambda:self.modes[-1])
        self.press(2,10);self.wait(lambda:not self.modes[-1])
        self.press(2);self.assertFalse(self.modes[-1])
        self.assertIn('buttons[10] 切手动；buttons[2]',self.status[0]['reason'])

    def test_invalid_joy_cancels_and_requires_new_edge(self):
        self.start();self.arm();self.bad_joy=True;self.wait(lambda:not self.modes[-1])
        self.bad_joy=False;self.press(self.start_button);self.assertFalse(self.modes[-1]);self.arm()

    def test_joy_timeout_stops_and_held_start_cannot_restore(self):
        self.start();self.arm();self.send_joy=False
        self.wait(lambda:not self.modes[-1],seconds=1.5)
        self.wait(lambda:self.status and '重新按 '+self.start_key in self.status[-1]['reason'])
        self.send_joy=True;self.press(self.start_button);self.assertFalse(self.modes[-1]);self.arm()

    def test_start_replans_and_reports_ready(self):
        self.start();self.arm();self.wait(lambda:self.requests)
        self.wait(lambda:any('已就绪' in row['reason'] for row in self.status))
        self.assertTrue(self.modes[-1])
        self.assertTrue(any(row['reason'].startswith(self.start_key+' 后') for row in self.status))

    def test_late_reply_cannot_rearm_after_manual_takeover(self):
        self.start();self.gate.clear();self.arm();self.wait(lambda:self.requests)
        self.press(self.manual_button);self.wait(lambda:not self.modes[-1]);before=len(self.status)
        self.gate.set();time.sleep(.3)
        self.assertFalse(self.modes[-1])
        self.assertFalse(any(row['state']=='navigation' for row in self.status[before:]))

    def test_new_start_requires_its_own_replan_revision(self):
        self.start();self.gate.clear();self.arm();self.wait(lambda:self.requests)
        self.press(self.manual_button);self.arm();self.gate.set()
        self.wait(lambda:len(self.requests)>=2)
        self.wait(lambda:any('已就绪' in row['reason'] for row in self.status))
        self.assertEqual(sum('已就绪' in row['reason'] for row in self.status),1)

    def test_manual_motion_replans_only_after_threshold_and_interval(self):
        self.start()
        path=PathMessage();path.header.frame_id='world'
        from geometry_msgs.msg import PoseStamped
        pose=PoseStamped();pose.pose.orientation.w=1.;path.poses=[pose];self.path.publish(path)
        self.position=.1;time.sleep(.25);self.assertFalse(self.requests)
        self.position=.2;self.wait(lambda:self.requests)
        time.sleep(.2)  # 等待上次应答把预览原点更新到 .2，再验证下一次位移。
        self.position=.4
        self.wait(lambda:len(self.requests)>=2,seconds=2)
        self.assertGreaterEqual(self.requests[1]-self.requests[0],.95)

    def test_invalid_pose_and_missing_tf_cannot_trigger_replan(self):
        self.child='imuMain_link';self.quaternion_w=0.;self.start();self.arm()
        time.sleep(.25);self.assertFalse(self.requests)
        self.quaternion_w=1.;time.sleep(.25);self.assertFalse(self.requests)
        mount=TransformStamped();mount.header.frame_id='base_link';mount.child_frame_id='imuMain_link'
        mount.transform.translation.z=.94;mount.transform.rotation.w=1.;self.static_tf.sendTransform(mount)
        self.wait(lambda:self.requests)

    def test_manual_rotation_and_legacy_empty_imu_child(self):
        self.child=''
        mount=TransformStamped();mount.header.frame_id='base_link';mount.child_frame_id='imuMain_link'
        mount.transform.rotation.w=1.;self.static_tf.sendTransform(mount)
        self.start()
        from geometry_msgs.msg import PoseStamped
        path=PathMessage();path.header.frame_id='world';pose=PoseStamped();pose.pose.orientation.w=1.;path.poses=[pose]
        self.path.publish(path);self.yaw=math.radians(9);time.sleep(.25);self.assertFalse(self.requests)
        self.yaw=math.radians(11);self.wait(lambda:self.requests)

    def test_stale_and_future_pose_recover_without_poisoning_current(self):
        self.age=1.;self.start();self.arm();time.sleep(.25);self.assertFalse(self.requests)
        self.age=-1.;time.sleep(.25);self.assertFalse(self.requests)
        self.age=0.;self.negative_stamp=True;time.sleep(.25);self.assertFalse(self.requests)
        self.negative_stamp=False;self.wait(lambda:self.requests)

    def test_no_goal_reply_clears_restart(self):
        self.reply_success=False;self.reply_message='No current navigation goal'
        self.start();self.arm();self.wait(lambda:self.requests);time.sleep(1.25)
        self.assertEqual(len(self.requests),1)


class LegacyNavigationModeTest(NavigationModeTest):
    # 107 的完整 SN 仍使用旧运控；复用全套边沿、接管、失联和重规划检查。
    robot_id='T01PA00200003'
    start_button,manual_button=7,6
    start_key,manual_key='Start','Back'
    unused_buttons=(0,1)


if __name__=='__main__':
    os.environ.update(ROS_DOMAIN_ID='91',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    unittest.main()
