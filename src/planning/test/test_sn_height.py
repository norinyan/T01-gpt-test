"""隔离域验证真实节点、TF 与消息桥；仅模拟底盘，覆盖执行延迟和反馈噪声。"""
import os
import json
import math
from collections import deque
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import numpy as np
import yaml
from map_fixture import write_pcd
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path as PathMessage
from sensor_msgs.msg import Joy, JointState
from std_msgs.msg import Bool, String
from visualization_msgs.msg import MarkerArray
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster, Buffer, TransformListener
from rclpy.time import Time
from planning_interfaces.msg import LocalStatus
from ament_index_python.packages import get_package_share_directory
from yy_msgs.msg import JointFb, JointFbArray, WheelFb, WheelFbArray, Twist as VelocityCommand
# 标定测试资源沿用统一定位，不硬编码 Docker 或机器人目录。
sys.path.insert(0, str(Path(get_package_share_directory('bringup')) / 'launch'))
from _resources import Resources


class NavigationHeightTest(unittest.TestCase):
    def test_t01_tf_height_and_ackermann_original_height(self):
        resource_root = Resources().root
        button_config = yaml.safe_load((Path(get_package_share_directory('bringup')) / 'config/navigation_mode.yaml').read_text())
        for serial, initial_height, real_feedback in [('T01PA00200001', .32617, False),
                ('T01PA00100001', .046, False), ('T01PA00200001', .32617, True)]:
            # 复用实际运行配置的完整 SN 映射。
            buttons = button_config['robots'].get(serial, button_config['default'])
            start_button, manual_button = buttons['start_button'], buttons['manual_button']
            with self.subTest(serial=serial, joint_status=real_feedback), tempfile.TemporaryDirectory() as temporary, patch.dict(os.environ):
                runtime = Path(temporary)
                config, maps = runtime / 'config/planning', runtime / 'resource/pncmaps'
                shutil.copytree(Path(get_package_share_directory('bringup')) / 'config/planning', config)
                # 按键配置随同一运行目录安装，启动器按完整 SN 选用。
                shutil.copy2(Path(get_package_share_directory('bringup')) / 'config/navigation_mode.yaml', config.parent)
                (runtime / 'config/sensors').mkdir()
                (runtime / 'config/sensors/calibration.yaml').write_text('robot_id: T01PA00100001\n')
                local = yaml.safe_load((config / 'local.yaml').read_text())
                robot_limits = yaml.safe_load((config / 'robot.yaml').read_text())['robots'][serial[:8]]['limits']
                local['obstacles']['require_static_perception'] = False  # 只在隔离测试中跳过感知输入。
                (config / 'local.yaml').write_text(yaml.safe_dump(local))
                if serial.startswith('T01PA002'):
                    # 启动真实新契约桥，但所有速度只流向隔离测试话题中的模拟底盘。
                    control = runtime / 'config/control'
                    shutil.copytree(Path(get_package_share_directory('bringup')) / 'config/control', control)
                    bridge_config = yaml.safe_load((control / 't01_velocity.yaml').read_text())
                    bridge_config['t01_velocity_bridge']['ros__parameters']['output_topic'] = '/test/sn_height/vel_cmd'
                    (control / 't01_velocity.yaml').write_text(yaml.safe_dump(bridge_config))
                maps.mkdir(parents=True)
                if real_feedback:
                    shutil.copytree(resource_root / 'calibration' / serial, runtime / 'resource/calibration' / serial)
                    shutil.copytree(Path(get_package_share_directory('bringup')) / 'config/robot', runtime / 'config/robot')
                # 已知平地 Z=0；PA002 若仍使用 0.046 m，会被 0.16 m 地面容差拒绝。
                size = 141
                grid = np.zeros((4, 1, size, size), dtype='<f4')
                grid[2] = 3.
                obstacle = np.array([[7., 7., 1.]], dtype='<f4')
                (maps / 'map.bin').write_bytes(grid.tobytes() + obstacle.tobytes())
                (maps / 'map.yaml').write_text(yaml.safe_dump({
                    'format_version': 3, 'frame_id': 'world', 'resolution': .1, 'center': [0., 0.],
                    'size': {'nx': size, 'ny': size, 'layers': 1}, 'slices': {'h0': -1., 'dh': .5},
                    'data': {'file': 'map.bin', 'dtype': 'float32_le',
                             'order': ['item', 'layer', 'x', 'y'],
                             'items': ['cost', 'ground', 'ceiling', 'trav']},
                    'obstacles': {'count': 1, 'fields': ['x', 'y', 'z'], 'offset_bytes': grid.nbytes},
                    'layer_floor': [''], 'provenance': {}}))
                # Both planners read this v3 map; retain matching PCD resources
                # for the existing display/perception launch contract.
                write_pcd(maps / 'ground.pcd', ((x/10., y/10., 0.) for x in range(-70,71) for y in range(-70,71)))
                write_pcd(maps / 'obstacles.pcd', [(7., 7., 1.)])
                os.environ.update(T01_SN=serial, HFUN_RUNTIME_ROOT=str(runtime), HFUN_CONFIG_ROOT=str(config.parent),
                                  ROS_DOMAIN_ID='228', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
                rclpy.init()
                node = rclpy.create_node('verify_navigation_sn_height')
                latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                global_paths, local_paths, statuses, local_states, modes = [], [], [], [], []
                local_motions, local_headings = [], []
                commands = []
                velocity_commands = []
                if serial.startswith('T01PA002'):
                    node.create_subscription(VelocityCommand, '/test/sn_height/vel_cmd', velocity_commands.append, 10)
                joint_states = []
                # 真实反馈场景同时核验新状态入口；最终 TF 和导航路径仍由实节点生成。
                if real_feedback:
                    node.create_subscription(JointState, '/joint_tf', joint_states.append, 10)
                node.create_subscription(PathMessage, '/planning/global_path', global_paths.append, latched)
                node.create_subscription(PathMessage, '/planning/local_trajectory', local_paths.append, latched)
                node.create_subscription(PathMessage, '/planning/local_motion', local_motions.append, latched)
                node.create_subscription(MarkerArray, '/planning/local_heading', local_headings.append, latched)
                node.create_subscription(String, '/global_planning/status', lambda m: statuses.append(m.data), latched)
                node.create_subscription(LocalStatus, '/local_planning/status', local_states.append, 10)
                node.create_subscription(Bool, '/navigation/enabled', lambda m: modes.append(m.data), latched)
                node.create_subscription(Twist, '/test/sn_height/cmd_vel', commands.append, 10)
                odom = node.create_publisher(Odometry, '/fusion_odom', 10)
                wheels = node.create_publisher(WheelFbArray, '/wheel_status', 10) if serial.startswith('T01PA002') else None
                goals = node.create_publisher(PoseStamped, '/goal_pose', 10)
                # 使用对应 SDK 的真实话题，不再给 PA002 注入阿克曼接口。
                joy = node.create_publisher(Joy, '/joy_stick' if serial.startswith('T01PA002') else '/gamepad_status', 10)
                feedback = node.create_publisher(JointFbArray, '/joint_status', 10) if real_feedback else None
                feedback_tf = Buffer() if real_feedback else None
                feedback_listener = TransformListener(feedback_tf, node) if real_feedback else None
                static_tf, dynamic_tf = StaticTransformBroadcaster(node), TransformBroadcaster(node)
                mount = TransformStamped()
                mount.header.frame_id = 'base_link'; mount.child_frame_id = 'imuMain_link'
                mount.transform.rotation.w = 1.
                if not real_feedback:
                    static_tf.sendTransform(mount)
                height, publish_footprint, button, position = initial_height, False, None, 0.
                position_y, yaw, simulate, last_simulation = 0., 0., False, time.monotonic()
                preview_speed = 0.
                actuator_delay, feedback_noise = 0., 0.
                actual_v, actual_w = 0., 0.
                angular_deadband, linear_deadband = 0., 0.
                delayed_commands = deque()
                motion_samples = []

                def spin(duration=.1):
                    nonlocal position, position_y, yaw, last_simulation, actual_v, actual_w
                    until = time.monotonic() + duration
                    while time.monotonic() < until:
                        current = time.monotonic()
                        # Drain callbacks without publishing a sensor packet
                        # per callback: that otherwise floods odometry at kHz
                        # and fills the bounded two-second stop window early.
                        if current-last_simulation < .02:
                            rclpy.spin_once(node, timeout_sec=.001)
                            continue
                        dt = min(.05, current-last_simulation)
                        last_simulation = current
                        # T01 模拟底盘只消费经过契约桥的 yy_msgs 速度，不能绕过真实控制出口。
                        drive_commands = velocity_commands if serial.startswith('T01PA002') else commands
                        v = drive_commands[-1].linear.x if simulate and drive_commands else 0.
                        w = drive_commands[-1].angular.z if simulate and drive_commands else 0.
                        if simulate:
                            # 延迟只存在于测试底盘：独立的延迟队列及物理斜坡，不向规划器提供延迟值。
                            delayed_commands.append((current, v, w))
                            while len(delayed_commands)>1 and delayed_commands[1][0]<=current-actuator_delay:
                                delayed_commands.popleft()
                            _, target_v, target_w = delayed_commands[0] if delayed_commands[0][0]<=current-actuator_delay else (0.,0.,0.)
                            # 执行端死区是测试模型的一部分，导航只能通过反馈和航向规划越过它。
                            if abs(target_w)<angular_deadband:
                                target_w=0.
                            if abs(target_v)<linear_deadband:
                                target_v=0.
                            linear = .5 if actual_v*(target_v-actual_v)<0. else .3
                            angular = .6 if actual_w*(target_w-actual_w)<0. else .4
                            actual_v += max(-linear*dt,min(linear*dt,target_v-actual_v))
                            actual_w += max(-angular*dt,min(angular*dt,target_w-actual_w))
                            v, w = actual_v, actual_w
                        # 仅在测试域内用独立差速中点积分模拟反馈，不连接 LCM 或真实机器人。
                        position += v*math.cos(yaw+w*dt/2)*dt
                        position_y += v*math.sin(yaw+w*dt/2)*dt
                        yaw = math.remainder(yaw+w*dt, 2*math.pi)
                        if simulate:
                            motion_samples.append((position,position_y,yaw,v,w))
                        stamp = node.get_clock().now().to_msg()
                        if publish_footprint:
                            if real_feedback:
                                # 仅模拟真实 SDK 输入；JointState 和全部运动 TF 必须由程序生成。
                                packet = JointFbArray()
                                packet.header.stamp = stamp
                                packet.joints = [JointFb(name=name, frame_id=name+'_link', pos=position)
                                    for name, position in [('waist_joint', 1.5694), ('waist_lift', -.9613),
                                                           ('left_wheel', 1.8486), ('right_wheel', .4303)]]
                                packet.motor_cnt = len(packet.joints)
                                feedback.publish(packet)
                            else:
                                transform = TransformStamped()
                                transform.header.frame_id = 'base_link'; transform.child_frame_id = 'base_footprint'
                                transform.header.stamp = stamp; transform.transform.translation.z = -height
                                transform.transform.rotation.w = 1.
                                dynamic_tf.sendTransform(transform)
                        message = Odometry()
                        message.header.frame_id = 'world'; message.header.stamp = stamp
                        message.child_frame_id = 'imuMain_link'
                        message.pose.pose.position.x = position
                        message.pose.pose.position.y = position_y
                        message.pose.pose.position.z = height
                        message.pose.pose.orientation.z = math.sin(yaw/2)
                        message.pose.pose.orientation.w = math.cos(yaw/2)
                        # fusion_odom 的线速度遵循 world 系，角速度沿 IMU/base 的 Z 轴。
                        measured_speed = v if simulate else preview_speed
                        # 噪声只加在反馈，不改变模拟真实运动，避免用同一模型伪造完美跟踪。
                        noise = feedback_noise*math.sin(current*7.) if simulate else 0.
                        message.twist.twist.linear.x = (measured_speed+noise)*math.cos(yaw)
                        message.twist.twist.linear.y = (measured_speed+noise)*math.sin(yaw)
                        message.twist.twist.angular.z = w+noise
                        if wheels is not None:
                            # 新模式停稳须有新鲜轮速；给 103 加独立摆动，真实位姿仍由模拟底盘积分。
                            oscillation = .03*math.sin(17*current) if serial=='T01PA00200001' else 0.
                            packet = WheelFbArray();packet.header.stamp = stamp
                            packet.wheels = [WheelFb(name='left_wheel', vel_mps=v-.237*w+oscillation),
                                             WheelFb(name='right_wheel', vel_mps=v+.237*w+oscillation)]
                            wheels.publish(packet)
                        odom.publish(message)
                        gamepad = Joy(axes=[0.] * 8, buttons=[0] * 11)
                        if button is not None:
                            gamepad.buttons[button] = 1
                        joy.publish(gamepad)
                        rclpy.spin_once(node, timeout_sec=.02)

                def wait(predicate, label, timeout=12.):
                    until = time.monotonic() + timeout
                    while not predicate() and time.monotonic() < until:
                        self.assertIsNone(process.poll(), log_path.read_text()[-5000:])
                        if control_process is not None:
                            self.assertIsNone(control_process.poll(), log_path.read_text()[-5000:])
                        spin(.03)
                    self.assertTrue(predicate(), label + '\n' + log_path.read_text()[-5000:])

                def goal(x=1.5, y=0., heading=0.):
                    message = PoseStamped()
                    message.header.frame_id = 'world'; message.header.stamp = node.get_clock().now().to_msg()
                    message.pose.position.x = x; message.pose.position.y = y
                    message.pose.orientation.z = math.sin(heading/2)
                    message.pose.orientation.w = math.cos(heading/2)
                    goals.publish(message)

                def at_height(paths, expected):
                    return any(m.poses and all(abs(p.pose.position.z - expected) < 1e-5 for p in m.poses) for m in paths)

                log_path = runtime / 'nodes.log'
                with log_path.open('w') as log:
                    control_process = subprocess.Popen(['ros2', 'launch', 'bringup', 'control.launch.py',
                        'dry_run:=false', 'cmd_topic:=/test/sn_height/cmd_vel'], stdout=log, stderr=subprocess.STDOUT,
                        start_new_session=True) if serial.startswith('T01PA002') else None
                    robot_process = subprocess.Popen(['ros2', 'launch', 'bringup', 'robot.launch.py'],
                        stdout=log, stderr=subprocess.STDOUT, start_new_session=True) if real_feedback else None
                    process = subprocess.Popen(['ros2', 'launch', 'bringup', 'navigation.launch.py',
                        'cmd_topic:=/test/sn_height/cmd_vel'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                    try:
                        wait(lambda: len(node.get_subscriptions_info_by_topic('/fusion_odom')) == 3 and statuses,
                             '导航节点未就绪')
                        spin(.2)
                        if serial.startswith('T01PA002'):
                            goal()
                            spin(.6)
                            self.assertIn('定位转换失败',log_path.read_text(),'缺 TF 时没有拒绝定位输入')
                            self.assertFalse(any(m.poses for m in global_paths))
                            self.assertFalse(any(abs(m.linear.x)>1e-8 or abs(m.angular.z)>1e-8 for m in commands),
                                             '缺 TF 时不应授权运动')
                            publish_footprint = True
                            spin(.3)
                            if real_feedback:
                                # 等真实关节链完成 DDS 发现，避免在 TF 未就绪时发送唯一的手动目标。
                                wait(lambda: joint_states and feedback_tf.can_transform('base_link', 'base_footprint', Time()),
                                     '真实关节链未生成 base_footprint TF')
                                # Physical height belongs to the installed
                                # URDF/calibration, rather than an old fixture.
                                height=-feedback_tf.lookup_transform('base_link','base_footprint',Time()).transform.translation.z
                                self.assertGreater(height,0.)
                        # 未启动导航时就应持续预览；轨迹计算不能授权非零导航速度。
                        goal()
                        wait(lambda: at_height(global_paths, height), '手动模式没有全局预览')
                        wait(lambda: at_height(local_paths, height), '手动模式没有局部预览')
                        if real_feedback:
                            wait(lambda: joint_states and any(info.node_name == 'robot_state_publisher'
                                 for info in node.get_subscriptions_info_by_topic('/joint_tf')),
                                 '/joint_status 未经 /joint_tf 接入 RSP')
                            self.assertIn('body_up', joint_states[-1].name)
                            self.assertEqual(joint_states[-1].position[joint_states[-1].name.index('body_up')], 0.)
                            self.assertFalse(node.get_publishers_info_by_topic('/joint_states'))
                            self.assertFalse(node.get_subscriptions_info_by_topic('/joint_states'))
                        self.assertTrue(modes and not modes[-1])
                        count = len(local_paths)
                        spin(1.2)
                        self.assertGreaterEqual(sum(bool(m.poses) for m in local_paths[count:]), 3,
                                                '局部预览未按配置周期持续计算')
                        self.assertTrue(all(abs(m.linear.x) < 1e-8 and abs(m.angular.z) < 1e-8 for m in commands))
                        if serial.startswith('T01PA002'):
                            wait(lambda: velocity_commands, '新速度契约未到达模拟底盘')
                            self.assertTrue(all(m.source == '1' and m.priority == 10 for m in velocity_commands))
                            self.assertTrue(all(abs(m.linear.x) < 1e-8 and abs(m.angular.z) < 1e-8 for m in velocity_commands),
                                            '手动预览向新运控接口发送了运动命令')
                        if serial.startswith('T01PA002'):
                            # 复现静止定位的负向速度噪声；持续有短路径，手动模式仍只能输出零命令。
                            preview_speed = -.008
                            spin(.4)
                            count, command_count = len(local_paths), len(commands)
                            spin(.8)
                            self.assertGreaterEqual(sum(bool(m.poses) for m in local_paths[count:]), 2,
                                                    '负向定位速度噪声导致差速短路径持续为空')
                            self.assertTrue(all(abs(m.linear.x) < 1e-8 and abs(m.angular.z) < 1e-8
                                                for m in commands[command_count:]))
                            preview_speed = 0.
                        position = .25
                        wait(lambda: any(m.poses and abs(m.poses[0].pose.position.x-position) < .02
                                         for m in local_paths[count:]), '人工移动后局部预览未使用当前定位')
                        if publish_footprint:
                            publish_footprint = False
                            spin(1.2)
                            wait(lambda: local_paths and not local_paths[-1].poses, '定位失效后仍显示旧预览')
                            publish_footprint = True
                            count = len(local_paths)
                            wait(lambda: at_height(local_paths[count:], height), '定位恢复后预览没有自动恢复')
                        command_count = len(commands)
                        velocity_count = len(velocity_commands)
                        button = start_button  # 只在本机隔离域模拟对应 SN 的启动键，开启局部规划。
                        wait(lambda: modes and modes[-1], '模拟手柄未开启导航')
                        button = None
                        # 启动导航必须用缓存目标调用重规划服务，不能靠测试再次发目标来补齐启动链。
                        wait(lambda: at_height(global_paths, height), '全局路径未使用对应车型的高度')
                        wait(lambda: at_height(local_paths, height), '局部轨迹未使用对应车型的高度')
                        if serial.startswith('T01PA002'):
                            wait(lambda: any(m.poses for m in local_motions), '没有独立发布已验收的运动段')
                            wait(lambda: any(len(m.markers)==3 for m in local_headings), '纯转向朝向箭头未发布')
                            self.assertTrue(any(marker.pose.position.z>height+.5
                                                for packet in local_headings for marker in packet.markers
                                                if marker.action!=marker.DELETEALL), '朝向箭头被画在车体内部')
                            def path_length(path):
                                return sum(math.hypot(b.pose.position.x-a.pose.position.x,
                                                      b.pose.position.y-a.pose.position.y)
                                           for a,b in zip(path.poses,path.poses[1:]))
                            self.assertTrue(any(path_length(m)>.8 for m in local_paths), '完整参考仍被缩成一秒短段')
                        wait(lambda: any(m.linear.x > 1e-4 for m in commands[command_count:]), '按启动键后未开始导航执行')
                        if serial.startswith('T01PA002'):
                            wait(lambda: any(m.linear.x > 1e-4 for m in velocity_commands[velocity_count:]),
                                 '按启动键后导航速度未通过 yy_msgs/Twist 到达模拟底盘')
                        self.assertFalse(node.get_publishers_info_by_topic('/cmd_vel'))
                        if publish_footprint:
                            if not real_feedback:
                                height = .42617  # 直接 TF 场景验证未来升降接入；真实反馈场景按用户指定零位。
                                spin(.3)
                                goal()
                                wait(lambda: at_height(global_paths, height), '全局未读取新的升降高度')
                                wait(lambda: at_height(local_paths, height), '局部未更新升降高度')
                            publish_footprint = False
                            spin(1.7)
                            before = len(global_paths)
                            goal()
                            spin(.5)
                            self.assertFalse(any(p.poses for p in global_paths[before:]),'TF 过期后仍生成有效路径')
                            # 全局作废路径后局部会进入 IDLE，因此检查曾经的超时状态和最终零速度。
                            wait(lambda: any('等待新鲜定位' in m.reason for m in local_states), '局部未因 TF 过期停车等待')
                            wait(lambda: commands and abs(commands[-1].linear.x) < 1e-8, 'TF 过期后没有停车')
                            publish_footprint = True
                            spin(.3)
                            count = len(global_paths)
                            goal()
                            wait(lambda: at_height(global_paths[count:], height), 'TF 恢复后无法重新规划')
                        # 同一 SDK 入口验证真实控制约定：接管键停止，释放后启动键重新接入新路径。
                        button = manual_button
                        wait(lambda: modes and not modes[-1], '接管键未切回手动模式')
                        wait(lambda: commands and abs(commands[-1].linear.x) < 1e-8, '人工接管后未停车')
                        if serial.startswith('T01PA002'):
                            wait(lambda: velocity_commands and abs(velocity_commands[-1].linear.x) < 1e-8 and
                                 abs(velocity_commands[-1].angular.z) < 1e-8, '人工接管后新运控出口未清零')
                        spin(.1)
                        command_count, count = len(commands), len(local_paths)
                        spin(1.2)
                        self.assertGreaterEqual(sum(bool(m.poses) for m in local_paths[count:]), 3,
                                                '人工接管后局部规划停止计算')
                        self.assertTrue(all(abs(m.linear.x) < 1e-8 and abs(m.angular.z) < 1e-8
                                            for m in commands[command_count:]), '人工接管后仍发布非零导航速度')
                        count = len(local_paths)
                        button = None
                        spin(.1)
                        button = start_button
                        wait(lambda: modes and modes[-1], '启动键未重新开启导航')
                        button = None
                        wait(lambda: at_height(local_paths[count:], height), '启动后没有生成新局部轨迹')
                        if serial.startswith('T01PA002') and not real_feedback:
                            # 各种延迟为测试条件，不作为未知真实底盘延迟的估计或配置。
                            for actuator_delay, feedback_noise, length, turn, angular_deadband, linear_deadband, straight in [
                                    (0.,0.,1.08,2.76,0.,0.,False),(.15,.008,1.08,2.76,0.,0.,False),(.30,.008,1.08,2.76,0.,0.,False),
                                    (.30,.008,3.,-.23,0.,0.,False),(.15,.003,1.08,2.76,.22,0.,False),
                                    (0.,.003,3.,0.,0.,.15,True),(.30,.008,3.,-.23,0.,0.,True),
                                    (.15,.003,1.,.30,0.,.15,False)]:
                                # 新增实测门槛模型，沿真实消息桥验证清空区连续起步及原到达精度。
                                with self.subTest(delay=actuator_delay,noise=feedback_noise,turn=turn,
                                                  deadband=angular_deadband,linear_deadband=linear_deadband,straight=straight):
                                    button = manual_button
                                    wait(lambda: modes and not modes[-1], '闭环测试接管失败')
                                    wait(lambda: abs(actual_v)<.001 and abs(actual_w)<.001,
                                         '前一次闭环没有停稳')
                                    delayed_commands.clear()
                                    button = None
                                    spin(.1)
                                    course = yaw+turn
                                    target = (position+length*math.cos(course),position_y+length*math.sin(course))
                                    # 连续多档会累积位置；目标与车体须留在本测试的有限地图内。
                                    self.assertLess(max(abs(target[0]),abs(target[1])),(size-1)*.05-.5,
                                                    '闭环目标越出夹具地图，需回起点或缩短该档距离')
                                    # 直线保持使用同向终点；保留原异向终点场景，单独验收曲线接近和最终定向。
                                    goal_heading = course if straight else 0.
                                    goal(*target,heading=goal_heading)
                                    spin(.3)
                                    command_count, state_count = len(commands), len(local_states)
                                    trace_count = len(motion_samples)
                                    simulate = True
                                    button = start_button
                                    wait(lambda: modes and modes[-1], '差速闭环没有启动')
                                    button = None
                                    wait(lambda: any(m.state == LocalStatus.ARRIVED for m in local_states[state_count:]),
                                         f'延迟 {actuator_delay:.2f}s 的差速闭环未到达终点', timeout=50.)
                                    driven = commands[command_count:]
                                    # Keep the actual trace even if a later bound
                                    # fails; do not diagnose tracking from a pass count.
                                    if os.environ.get('PLANNING_TEST_OUTPUT'):
                                        trace=Path(os.environ['PLANNING_TEST_OUTPUT'])/'height_traces'
                                        trace.mkdir(exist_ok=True)
                                        (trace/f'delay_{actuator_delay}_turn_{turn}_deadband_{angular_deadband}_linear_{linear_deadband}_straight_{straight}.json').write_text(
                                            json.dumps({'target':target,'goal_heading':goal_heading,'course':course,'samples':motion_samples[trace_count:],
                                                'states':[{'state':m.state,'reason':m.reason} for m in local_states[state_count:]]}))
                                    if abs(turn)>.35:
                                        self.assertTrue(any(abs(m.linear.x)<1e-5 and abs(m.angular.z)>.05 for m in driven),
                                                        '没有独立于线速度的原地转向命令')
                                    self.assertTrue(any(m.linear.x>.05 for m in driven), '转向后未前进')
                                    self.assertTrue(all(abs(m.linear.x)<=robot_limits['max_speed']+1e-6 and
                                                    abs(m.angular.z)<=robot_limits['max_yaw_rate']+1e-6 for m in driven),
                                                    '差速速度硬限制或角速度增益不正确')
                                    failures=[m.reason for m in local_states[state_count:] if m.reason and
                                              ('换轨状态不连续' in m.reason or '跟踪失败' in m.reason)]
                                    self.assertFalse(failures, failures)
                                    self.assertLessEqual(math.hypot(position-target[0],position_y-target[1]),
                                                         local['goal']['position_tolerance']+.001)
                                    self.assertLessEqual(abs(math.remainder(yaw-goal_heading,2*math.pi)),local['goal']['yaw_tolerance']+.001)
                                    correction = ''
                                    if straight:
                                        # 同向直线才比较固定航线；异向终点允许按已规划曲线改变航向。
                                        moving = [p for p in motion_samples[trace_count:]
                                                  if math.hypot(p[0]-target[0],p[1]-target[1])>.3]
                                        self.assertTrue(moving)
                                        maximum = max(abs(math.remainder(p[2]-course,2*math.pi)) for p in moving)
                                        self.assertLessEqual(maximum,.35,'小角度直线修正出现过大旋转')
                                        self.assertGreater(max(p[3] for p in moving),.2,'长直线未达到正常前进速度')
                                        correction = f', max_course_error={maximum:.3f}rad'
                                    print(f'PA002: delay={actuator_delay:.2f}s, feedback_noise={feedback_noise:.3f}; '
                                          f'{length:.2f}m, turn={turn:.2f}rad, deadband={angular_deadband:.2f}, '
                                          f'linear_deadband={linear_deadband:.2f}, straight={straight}{correction}; '
                                          'navigation start -> typed velocity -> physical simulated chassis arrived', flush=True)
                        if serial.startswith('T01PA002'):
                            self.assertTrue(all(m.source == '1' and m.priority == 10 for m in velocity_commands))
                        print(f'{serial}: joint_status={real_feedback}, height={height:.5f}, continuous manual preview, zero command, SN-specific buttons and stale/recovery verified', flush=True)
                    finally:
                        # SIGINT 可能已关闭 rclpy；先收回所有测试进程，避免下一车型收到残留 TF/模式。
                        for child in (process, robot_process, control_process):
                            if child is not None and child.poll() is None:
                                try:
                                    os.killpg(child.pid, signal.SIGINT)
                                    child.wait(timeout=10)
                                except subprocess.TimeoutExpired:
                                    os.killpg(child.pid, signal.SIGKILL)
                                    child.wait(timeout=5)
                        # 临时运行目录退出前保存完整节点日志，成功和失败都可复核真实链路。
                        if os.environ.get('PLANNING_TEST_OUTPUT') and log_path.exists():
                            saved=Path(os.environ['PLANNING_TEST_OUTPUT'])/'height_nodes'
                            saved.mkdir(exist_ok=True)
                            shutil.copy2(log_path,saved/f'{serial}_joint_feedback_{real_feedback}.log')
                        node.destroy_node()
                        rclpy.try_shutdown()


if __name__ == '__main__':
    unittest.main()
