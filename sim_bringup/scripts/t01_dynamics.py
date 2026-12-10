#!/usr/bin/env python3
"""T01 仿真底盘：轮速闭环输出电机力矩，反馈来自 Gazebo。"""
import math
from pathlib import Path

import rclpy
import yaml
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState, SpawnEntity
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from yy_msgs.msg import WheelFb, WheelFbArray

from kinematic_vehicle import FootprintChecker, GroundMap, read_pcd_xyz

SIDES = ('left', 'right')
WHEEL_JOINTS = tuple(f'wheel_{side}_Joint' for side in SIDES)
CONTROL_PERIOD = 0.01
ODOM_PERIOD = 0.02


def clamp(value, limit):
    return max(-limit, min(limit, value))


class T01Dynamics(Node):
    def __init__(self):
        super().__init__('t01_dynamics')
        robot_config = Path(self.declare_parameter('robot_config', '').value)
        robot_type = self.declare_parameter('robot_type', 'T01PA002').value
        robot = yaml.safe_load(robot_config.read_text())['robots'][robot_type]
        self.max_speed = robot['limits']['max_speed']
        self.max_yaw_rate = robot['limits']['max_yaw_rate']
        self.radius = self.declare_parameter('wheel_radius', 0.095).value
        self.track = self.declare_parameter('wheel_track', 0.474).value
        self.base_height = self.declare_parameter('base_height', 0.54017).value
        self.torque_limit = self.declare_parameter('torque_limit', 12.0).value
        self.kp = self.declare_parameter('speed_kp', 2.40).value
        self.ki = self.declare_parameter('speed_ki', 1.20).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.2).value
        self.ground = GroundMap(self.declare_parameter('ground_pcd', '').value)
        self.footprint = FootprintChecker(read_pcd_xyz(self.declare_parameter('obstacles_pcd', '').value),
                                         robot['geometry'])
        self.entity = self.declare_parameter('entity', 't01_pa002').value
        self.description = self.declare_parameter('robot_description', '').value
        self.initial_x = self.declare_parameter('initial_x', -36.0).value
        self.initial_y = self.declare_parameter('initial_y', 1.5).value
        self.initial_yaw = self.declare_parameter('initial_yaw', 0.0).value

        self.last_cmd = None
        self.last_wheels = None
        self.last_step = None
        self.hold_until = None
        self.integral = [0.0, 0.0]
        self.was_driving = False
        self.spawn_result = None
        self.odom_pending = None
        self.reset_pending = None

        self.spawn = self.create_client(SpawnEntity, '/spawn_entity')
        self.get_state = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self.set_state = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.cancel = self.create_client(Trigger, '/global_node/cancel')
        self.drive_pub = self.create_publisher(Float64MultiArray, '/t01_wheel_effort/commands', 1)
        self.odom_pub = self.create_publisher(Odometry, '/robot/odom', 10)
        self.wheel_pub = self.create_publisher(WheelFbArray, '/wheel_status', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 1)
        self.create_subscription(JointState, '/joint_states', self.on_wheel_feedback, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 10)
        self.create_timer(CONTROL_PERIOD, self.step)
        self.create_timer(ODOM_PERIOD, self.poll_odometry)

    def spawn_pose(self, x, y, yaw):
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ValueError('起始位置和航向必须是有限数值')
        c, s = math.cos(yaw), math.sin(yaw)

        def terrain(forward, left):
            return self.ground.height(x + c * forward - s * left, y + s * forward + c * left)

        zl, zr = terrain(0, self.track / 2), terrain(0, -self.track / 2)
        zf, zb = terrain(0.17, 0), terrain(-0.17, 0)
        ground = terrain(0, 0)
        if None in (ground, zl, zr, zf, zb):
            raise ValueError(f'({x:.2f}, {y:.2f}) 车轮或支撑位置下没有地图地面')
        if len(self.footprint.inside(x, y, yaw, ground)):
            raise ValueError(f'({x:.2f}, {y:.2f}) 的车身范围内有静态障碍物')
        roll = math.atan2(zl - zr, self.track)
        pitch = -math.atan2(zf - zb, 0.34)
        pose = Pose()
        pose.position.x, pose.position.y = x, y
        # 取车轮处高度并留出少量落地余量，由 Gazebo 求解接触。
        pose.position.z = (zl + zr) / 2 + self.base_height + 0.012
        q = Rotation.from_euler('xyz', [roll, pitch, yaw]).as_quat()
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
        return pose

    def spawn_robot(self):
        if not self.spawn.service_is_ready():
            return
        pose = self.spawn_pose(self.initial_x, self.initial_y, self.initial_yaw)
        self.spawn_result = self.spawn.call_async(SpawnEntity.Request(
            name=self.entity, xml=self.description, initial_pose=pose, reference_frame='world'))

    def on_command(self, msg):
        v, w = msg.linear.x, msg.angular.z
        if math.isfinite(v) and math.isfinite(w):
            self.last_cmd = (clamp(v, self.max_speed), clamp(w, self.max_yaw_rate), self.get_clock().now())

    def on_wheel_feedback(self, msg):
        velocities = dict(zip(msg.name, msg.velocity))
        if not all(joint in velocities and math.isfinite(velocities[joint]) for joint in WHEEL_JOINTS):
            return
        speeds = [velocities[joint] for joint in WHEEL_JOINTS]
        self.last_wheels = (speeds, self.get_clock().now())
        self.wheel_pub.publish(WheelFbArray(
            header=msg.header,
            wheels=[WheelFb(name=f'{side}_wheel', frame_id=f'{side}_wheel_link', vel_mps=self.radius * speed)
                    for side, speed in zip(SIDES, speeds)]))

    def on_initial_pose(self, msg):
        if msg.header.frame_id != 'world' or self.reset_pending is not None or not self.set_state.service_is_ready():
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        try:
            yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]
            pose = self.spawn_pose(p.x, p.y, yaw)
        except ValueError as error:
            self.get_logger().warn(f'设置起始位姿失败：{error}')
            return
        if self.cancel.service_is_ready():
            self.cancel.call_async(Trigger.Request())
        self.last_cmd = None
        self.integral = [0.0, 0.0]
        self.reset_pending = self.set_state.call_async(SetEntityState.Request(
            state=EntityState(name=self.entity, pose=pose, reference_frame='world')))

    def wheel_efforts(self, now, dt):
        if self.reset_pending is not None or self.last_wheels is None or not self.fresh(self.last_wheels[-1], now):
            self.integral = [0.0, 0.0]
            return [0.0, 0.0]
        v = w = 0.0
        if (self.last_cmd is not None and self.fresh(self.last_cmd[-1], now)
                and (self.hold_until is None or now >= self.hold_until)):
            v, w, _ = self.last_cmd
        driving = v != 0.0 or w != 0.0
        if self.was_driving and not driving:
            self.integral = [0.0, 0.0]
        self.was_driving = driving
        targets = ((v - w * self.track / 2) / self.radius, (v + w * self.track / 2) / self.radius)
        torques = []
        for i, (target, speed) in enumerate(zip(targets, self.last_wheels[0])):
            error = target - speed
            integral = clamp(self.integral[i] + self.ki * error * dt, self.torque_limit)
            effort = self.kp * error + integral
            # 饱和后只允许积分项向减小饱和的方向变化。
            if abs(effort) <= self.torque_limit or effort * error < 0.0:
                self.integral[i] = integral
            torques.append(clamp(self.kp * error + self.integral[i], self.torque_limit))
        return torques

    def fresh(self, stamp, now):
        return 0 <= (now - stamp).nanoseconds <= self.cmd_timeout * 1e9

    def publish_odometry(self, response):
        pose, twist = response.state.pose, response.state.twist
        q = pose.orientation
        world_to_body = Rotation.from_quat([q.x, q.y, q.z, q.w]).inv()
        odom = Odometry(header=response.header, child_frame_id='base_link')
        odom.header.frame_id = 'world'
        odom.pose.pose = pose
        linear = world_to_body.apply([twist.linear.x, twist.linear.y, twist.linear.z])
        angular = world_to_body.apply([twist.angular.x, twist.angular.y, twist.angular.z])
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = map(float, linear)
        odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z = map(float, angular)
        self.odom_pub.publish(odom)
        transform = TransformStamped(header=odom.header, child_frame_id=odom.child_frame_id)
        p = pose.position
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = p.x, p.y, p.z
        transform.transform.rotation = q
        self.tf.sendTransform(transform)

    def step(self):
        if self.spawn_result is None:
            self.spawn_robot()
            return
        if not self.spawn_result.done():
            return
        if not self.spawn_result.result().success:
            raise RuntimeError(f'Gazebo 生成 T01 失败：{self.spawn_result.result().status_message}')

        now = self.get_clock().now()
        dt = CONTROL_PERIOD if self.last_step is None else (now - self.last_step).nanoseconds * 1e-9
        self.last_step = now
        if self.reset_pending is not None and self.reset_pending.done():
            if not self.reset_pending.result().success:
                self.get_logger().warn('Gazebo 设置起始位姿失败')
            self.reset_pending = None
            self.last_cmd = None
            self.hold_until = now + Duration(seconds=0.5)
        efforts = self.wheel_efforts(now, max(0.0, min(dt, 2 * CONTROL_PERIOD)))
        self.drive_pub.publish(Float64MultiArray(data=efforts))

    def poll_odometry(self):
        if self.spawn_result is None or not self.spawn_result.done():
            return
        if self.odom_pending is not None and self.odom_pending.done():
            response = self.odom_pending.result()
            if response.success and self.reset_pending is None:
                self.publish_odometry(response)
            self.odom_pending = None
        if self.odom_pending is None and self.get_state.service_is_ready():
            self.odom_pending = self.get_state.call_async(GetEntityState.Request(
                name=f'{self.entity}::base_link', reference_frame='world'))


def main():
    rclpy.init()
    node = T01Dynamics()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
