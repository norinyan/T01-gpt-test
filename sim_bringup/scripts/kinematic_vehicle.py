#!/usr/bin/env python3
"""仿真用运动学车辆：代替实车底盘和定位。

订阅 /cmd_vel（linear.x = v，angular.z = w），PA001 按阿克曼自行车模型推算后轴中心的运动：
  - |v| 很小时不能原地转向（w 置 0）；
  - 角速度先乘 yaw_rate_gain（默认与 robot.yaml 的规划补偿一致），曲率 |w / v| 不超过 1 / min_turning_radius；
  - 速度不超过 max_speed；
  - 超过 cmd_timeout 没有新指令则停车（与实车底盘一致）。
PA002 用差速运动，允许原地转向，并发布仿真的有符号轮速和离地高度 TF。
可选 response 模式在运动学积分前模拟底盘的速度跟随和小指令弱响应。
车身高度和横滚、俯仰按 ground.pcd 中车轮处的地面高度计算，车始终贴着地面。

碰撞（只针对 obstacles.pcd 中的静态障碍物）：
  每一步移动前，用车身长方体（robot.yaml 中的前后长度、半宽，离地 ground_clearance～height）
  检查新位姿下是否包含障碍点。会碰到就不走这一步，车停在原地，并在 /sim/collision 发布碰撞点。
  如果当前已经和障碍物重叠，只允许让重叠点数减少的移动，便于倒车退出。

设置起始位姿（RViz 工具栏"2D Pose Estimate"，话题 /initialpose，坐标系 world）：
  车瞬移到所选位置和朝向，速度、转角清零，高度和姿态按地面计算；同时调用 /global_node/cancel 取消当前任务，
  并在 0.5 s 内忽略 /cmd_vel，避免局部规划残留的指令把车带走。
  所选位置车身会碰到障碍点、或车身下有地方没有地面时，不移动，并打印原因。

发布：
  /robot/odom      nav_msgs/Odometry，world → base_link，twist 为 base_link 下的机体速度
  TF world → base_link
  /joint_states    前轮转角与车轮转角（仅用于显示）
  /sim/collision   geometry_msgs/PointStamped，发生碰撞时的一个接触点（world）
并通过 /gazebo/set_entity_state 把 Gazebo 中的车摆到对应位姿。
"""
import math
from pathlib import Path

import numpy as np
import rclpy
import yaml
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from scipy.spatial import cKDTree
from sensor_msgs.msg import JointState
from yy_msgs.msg import WheelFb, WheelFbArray
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

WHEEL_RADIUS = 0.0905
TRACK = 0.52
FRONT_X, REAR_X = 0.289, -0.304   # 前、后轮在 base_link 中的 x，用于贴地计算


def read_pcd_xyz(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            parts = f.readline().decode('ascii').split()
            if parts and not parts[0].startswith('#'):
                header[parts[0]] = parts[1:]
                if parts[0] == 'DATA':
                    break
        n, k = int(header['POINTS'][0]), len(header['FIELDS'])
        return np.frombuffer(f.read(n * 4 * k), dtype='<f4').reshape(n, k)[:, :3]


class GroundMap:
    def __init__(self, path, cell=0.1):
        p = read_pcd_xyz(path)
        self.cell = cell
        self.x0, self.y0 = p[:, 0].min() - cell / 2, p[:, 1].min() - cell / 2
        ix = np.round((p[:, 0] - self.x0) / cell - 0.5).astype(int)
        iy = np.round((p[:, 1] - self.y0) / cell - 0.5).astype(int)
        self.z = np.full((ix.max() + 1, iy.max() + 1), np.nan)
        self.z[ix, iy] = p[:, 2]

    def height(self, x, y):
        """该点处的地面高度；格子没有地面时取 0.3 m 内最近的有效格子，仍没有则返回 None。"""
        ix, iy = int((x - self.x0) // self.cell), int((y - self.y0) // self.cell)
        for r in range(0, 4):
            win = self.z[max(ix - r, 0):ix + r + 1, max(iy - r, 0):iy + r + 1]
            if win.size and np.isfinite(win).any():
                return float(np.nanmedian(win))
        return None


class FootprintChecker:
    """车身长方体与静态障碍点的碰撞检查。"""

    def __init__(self, obstacles, geometry):
        self.pts = obstacles
        self.tree = cKDTree(obstacles[:, :2])
        self.front, self.rear = geometry['front_extent'], geometry['rear_extent']
        self.hw = geometry['half_width']
        self.z_lo, self.z_hi = geometry['ground_clearance'], geometry['height']
        self.cx = (self.front - self.rear) / 2                    # 长方体中心在 base_link 中的 x
        self.radius = math.hypot((self.front + self.rear) / 2, self.hw)

    def inside(self, bx, by, yaw, ground_z):
        """返回落在车身长方体内的障碍点（world 坐标）。"""
        c, s = math.cos(yaw), math.sin(yaw)
        idx = self.tree.query_ball_point((bx + c * self.cx, by + s * self.cx), self.radius)
        if not idx:
            return self.pts[:0]
        p = self.pts[idx]
        dx, dy = p[:, 0] - bx, p[:, 1] - by
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        h = p[:, 2] - ground_z
        hit = ((lx >= -self.rear) & (lx <= self.front) & (np.abs(ly) <= self.hw)
               & (h >= self.z_lo) & (h <= self.z_hi))
        return p[hit]


def quat(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2),
                              math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class ChassisResponse:
    """T01 录包拟合的一阶速度响应；线速度用 m/s，角速度用 rad/s。"""

    def __init__(self, v_tau, w_tau, v_deadband, w_spin_deadband,
                 w_spin_gain, w_drive_gain, w_blend_start_v, w_blend_end_v):
        if not (all(math.isfinite(x) and x >= 0 for x in (
                    v_tau, w_tau, v_deadband, w_spin_deadband, w_spin_gain,
                    w_drive_gain, w_blend_start_v, w_blend_end_v))
                and v_tau > 0 and w_tau > 0 and w_blend_end_v > w_blend_start_v):
            raise ValueError('无效的 T01 底盘响应参数：tau 必须大于零，混合速度区间必须递增')
        self.v_tau, self.w_tau = v_tau, w_tau
        self.v_deadband, self.w_spin_deadband = v_deadband, w_spin_deadband
        self.w_spin_gain, self.w_drive_gain = w_spin_gain, w_drive_gain
        self.w_blend_start_v, self.w_blend_end_v = w_blend_start_v, w_blend_end_v

    @staticmethod
    def deadband(value, width):
        return math.copysign(max(0.0, abs(value) - width), value)

    @staticmethod
    def follow(actual, target, tau, dt):
        value = actual + (target - actual) * -math.expm1(-dt / tau)
        # 只把停车的指数尾部归零，避免速度永远不精确为零。
        return 0.0 if target == 0.0 and abs(value) < 1e-6 else value

    def step(self, actual_v, actual_w, v, w, dt):
        # 按发令线速在原地转向和行进转向之间连续混合，与录包拟合一致。
        blend = (abs(v) - self.w_blend_start_v) / (self.w_blend_end_v - self.w_blend_start_v)
        blend = min(1.0, max(0.0, blend))
        v_target = self.deadband(v, self.v_deadband)
        w_target = (1.0 - blend) * self.w_spin_gain * self.deadband(w, self.w_spin_deadband)
        w_target += blend * self.w_drive_gain * w
        return (self.follow(actual_v, v_target, self.v_tau, dt),
                self.follow(actual_w, w_target, self.w_tau, dt))


class KinematicVehicle(Node):
    def __init__(self):
        super().__init__('kinematic_vehicle')
        robot = yaml.safe_load(Path(self.declare_parameter('robot_config', '').value).read_text())
        robot_type = self.declare_parameter('robot_type', 'T01PA001').value
        if 'robots' in robot:
            robot = robot['robots'][robot_type]
        self.differential = robot['model'] == 'differential'
        self.response = None
        if self.declare_parameter('response.enabled', False).value:
            if robot_type != 'T01PA002' or not self.differential:
                raise ValueError('底盘响应模式仅支持 T01PA002 差速模型')
            response_params = ('v_tau', 'w_tau', 'v_deadband', 'w_spin_deadband',
                               'w_spin_gain', 'w_drive_gain', 'w_blend_start_v', 'w_blend_end_v')
            self.response = ChassisResponse(**{
                name: self.declare_parameter(f'response.{name}', 0.0).value for name in response_params
            })
        self.ground = GroundMap(self.declare_parameter('ground_pcd', '').value)
        self.checker = FootprintChecker(read_pcd_xyz(self.declare_parameter('obstacles_pcd', '').value),
                                        robot['geometry'])
        self.collisions = 0
        self.blocked = False
        self.entity = self.declare_parameter('entity', 'wheel_akm').value
        self.period = 1.0 / self.declare_parameter('rate', 50.0).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.2).value
        # 实际角速度 = yaw_rate_gain × /cmd_vel 角速度；默认与规划使用同一配置。
        # 保留显式 ROS 参数覆盖，供测试不同底盘响应；配置缺省规则与 VehicleParams 相同。
        if self.differential:
            self.rear = np.zeros(2)
            self.max_yaw_rate = robot['limits']['max_yaw_rate']
            # PA002 规划模型使用的名义轮距和半径，轮速由仿真车体运动换算。
            self.track = 0.474
            self.joint_names = self.declare_parameter('joint_names', ['wheel_left_Joint', 'wheel_right_Joint']).value
            self.wheel_angles = np.zeros(2)
            self.wheel_pub = self.create_publisher(WheelFbArray, '/wheel_status', 10)
            self.front_x, self.rear_x = self.checker.front, -self.checker.rear
        else:
            ack = robot['ackermann']
            self.yaw_rate_gain = float(self.declare_parameter(
                'yaw_rate_gain', float(ack.get('yaw_rate_gain', 1.0))).value)
            self.wheelbase = ack['wheelbase']
            self.min_radius = ack['min_turning_radius']
            self.rear = np.array(ack['rear_axle_offset'][:2])
            self.track = TRACK
            self.front_x, self.rear_x = FRONT_X, REAR_X
        x = self.declare_parameter('initial_x', 0.0).value
        y = self.declare_parameter('initial_y', 0.0).value
        self.yaw = self.declare_parameter('initial_yaw', 0.0).value

        self.base_height = robot['geometry']['base_height']
        self.max_speed = robot['limits']['max_speed']

        # 状态：后轴中心位置
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.rx, self.ry = x + c * self.rear[0] - s * self.rear[1], y + s * self.rear[0] + c * self.rear[1]
        self.v = self.w = 0.0
        self.steer = self.wheel_angle = 0.0
        self.z = self.ground.height(x, y) or 0.0
        self.last_cmd = None
        self.hold_until = None   # 瞬移后在此时刻之前忽略 /cmd_vel

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 10)
        self.cancel = self.create_client(Trigger, '/global_node/cancel')
        self.odom_pub = self.create_publisher(Odometry, '/robot/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.collision_pub = self.create_publisher(PointStamped, '/sim/collision', 10)
        self.tf = TransformBroadcaster(self)
        self.set_state = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.last_time = None
        self.create_timer(self.period, self.step)
        self.get_logger().info(f'初始位姿 ({x:.2f}, {y:.2f}, yaw {self.yaw:.2f})，地面高度 {self.z:.3f} m')

    def on_cmd(self, msg):
        self.last_cmd = (msg.linear.x, msg.angular.z, self.get_clock().now())

    def on_initial_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if msg.header.frame_id != 'world':
            self.get_logger().warn(f'设置起始位姿：坐标系为 {msg.header.frame_id}，需要 world（RViz 的 Fixed Frame 设为 world），忽略')
            return
        x, y = p.x, p.y
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ground = self.ground.height(x, y)
        if ground is None:
            self.get_logger().warn(f'设置起始位姿 ({x:.2f}, {y:.2f})：该处没有地面，不移动')
            return
        # 车身四角和前后轮处都要有地面
        c, s = math.cos(yaw), math.sin(yaw)
        f, r, hw = self.checker.front, self.checker.rear, self.checker.hw
        for dx, dy in ((f, hw), (f, -hw), (-r, hw), (-r, -hw), (self.front_x, 0.0), (self.rear_x, 0.0)):
            if self.ground.height(x + c * dx - s * dy, y + s * dx + c * dy) is None:
                self.get_logger().warn(f'设置起始位姿 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)：车身下有地方没有地面，不移动')
                return
        hits = self.checker.inside(x, y, yaw, ground)
        if len(hits):
            h = hits[0]
            self.get_logger().warn(f'设置起始位姿 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)：车身会碰到障碍点 '
                                   f'({h[0]:.2f}, {h[1]:.2f}, {h[2]:.2f})，不移动')
            return
        # 先取消当前任务，再瞬移
        if self.cancel.service_is_ready():
            self.cancel.call_async(Trigger.Request())
            cancelled = '，已取消当前任务'
        else:
            cancelled = '（/global_node/cancel 不可用，未取消任务）'
        self.yaw = yaw
        self.rx, self.ry = x + c * self.rear[0] - s * self.rear[1], y + s * self.rear[0] + c * self.rear[1]
        self.v = self.w = self.steer = 0.0
        self.z = ground + self.base_height
        self.last_cmd = None
        self.blocked = False
        self.hold_until = self.get_clock().now() + Duration(seconds=0.5)
        self.get_logger().info(f'起始位姿已设为 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°){cancelled}')

    def command(self, now):
        if self.hold_until is not None and now < self.hold_until:
            return None
        if self.last_cmd is None:
            return None
        age = (now - self.last_cmd[2]).nanoseconds * 1e-9
        if age > self.cmd_timeout or (self.response is not None and age < 0.0):
            return None
        v, w = self.last_cmd[:2]
        if self.response is not None and not (math.isfinite(v) and math.isfinite(w)):
            return None
        v = max(-self.max_speed, min(self.max_speed, v))
        if self.differential:
            return v, max(-self.max_yaw_rate, min(self.max_yaw_rate, w))
        w *= self.yaw_rate_gain
        if abs(v) < 1e-3:
            return 0.0, 0.0
        k = max(-1.0 / self.min_radius, min(1.0 / self.min_radius, w / v))
        return v, k * v

    def base_of(self, rx, ry, yaw):
        """由后轴中心位置求 base_link 位置。"""
        c, s = math.cos(yaw), math.sin(yaw)
        return rx - (c * self.rear[0] - s * self.rear[1]), ry - (s * self.rear[0] + c * self.rear[1])

    def report_collision(self, hits, now):
        p = hits[np.argmin(hits[:, 2])]
        msg = PointStamped()
        msg.header.stamp, msg.header.frame_id = now.to_msg(), 'world'
        msg.point.x, msg.point.y, msg.point.z = (float(v) for v in p[:3])
        self.collision_pub.publish(msg)
        if not self.blocked:   # 每次新的碰撞只计数、打印一次
            self.collisions += 1
            self.get_logger().warn(f'碰撞 #{self.collisions}：车身将碰到障碍点 ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})，已停车')
        self.blocked = True

    def step(self):
        now = self.get_clock().now()
        dt = 0.0 if self.last_time is None else (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0 or dt > 1.0:
            dt = 0.0
        command = self.command(now)
        if command is None:
            # 断令/重置沿用立即停车；持续收到的零指令才走正常减速响应。
            self.v = self.w = 0.0
        elif self.response is None:
            self.v, self.w = command
        else:
            v, w = self.response.step(self.v, self.w, *command, dt)
            self.v = max(-self.max_speed, min(self.max_speed, v))
            self.w = max(-self.max_yaw_rate, min(self.max_yaw_rate, w))

        # 用实际速度做原有运动学积分，得到候选位姿；会碰撞则不走这一步。
        if dt > 0 and (self.v != 0 or self.w != 0):
            yaw = self.yaw + self.w * dt
            rx = self.rx + self.v * math.cos(yaw) * dt
            ry = self.ry + self.v * math.sin(yaw) * dt
            ground_z = self.z - self.base_height
            now_hits = len(self.checker.inside(*self.base_of(self.rx, self.ry, self.yaw), self.yaw, ground_z))
            new_hits = self.checker.inside(*self.base_of(rx, ry, yaw), yaw, ground_z)
            if len(new_hits) == 0 or len(new_hits) < now_hits:
                self.yaw, self.rx, self.ry = yaw, rx, ry
                self.wheel_angle += self.v * dt / WHEEL_RADIUS
                self.blocked = False
            else:
                self.report_collision(new_hits, now)
                self.v = self.w = 0.0
        if not self.differential:
            self.steer = math.atan(self.wheelbase * self.w / self.v) if abs(self.v) > 1e-3 else 0.0

        c, s = math.cos(self.yaw), math.sin(self.yaw)
        bx, by = self.base_of(self.rx, self.ry, self.yaw)

        def h(dx, dy):
            return self.ground.height(bx + c * dx - s * dy, by + s * dx + c * dy)
        zc, zf, zr = h(0, 0), h(self.front_x, 0), h(self.rear_x, 0)
        zl, zri = h(0, self.track / 2), h(0, -self.track / 2)
        if zc is not None:
            self.z = zc + self.base_height
        pitch = -math.atan2(zf - zr, self.front_x - self.rear_x) if None not in (zf, zr) else 0.0
        roll = math.atan2(zl - zri, self.track) if None not in (zl, zri) else 0.0
        q = quat(roll, pitch, self.yaw)

        stamp = now.to_msg()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'world', 'base_link'
        p = odom.pose.pose
        p.position.x, p.position.y, p.position.z = bx, by, self.z
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.linear.y = -self.w * self.rear[0]   # base_link 在后轴前方，转向时有横向速度
        odom.twist.twist.angular.z = self.w
        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'world', 'base_link'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = bx, by, self.z
        t.transform.rotation = p.orientation
        self.tf.sendTransform(t)

        js = JointState()
        js.header.stamp = stamp
        if self.differential:
            footprint = TransformStamped()
            footprint.header.stamp, footprint.header.frame_id = stamp, 'base_link'
            footprint.child_frame_id = 'base_footprint'
            footprint.transform.translation.z = -self.base_height
            footprint.transform.rotation.w = 1.0
            self.tf.sendTransform(footprint)

            differential_speed = self.w * self.track / 2
            wheel_speeds = np.array([self.v - differential_speed, self.v + differential_speed])
            self.wheel_angles += wheel_speeds * dt / 0.10
            wheel_positions = dict(zip(('wheel_left_Joint', 'wheel_right_Joint'), map(float, self.wheel_angles)))
            js.name = self.joint_names
            js.position = [wheel_positions.get(name, 0.0) for name in js.name]
            wheels = WheelFbArray()
            wheels.header.stamp = stamp
            wheels.wheels = [WheelFb(name=f'{side}_wheel', frame_id=f'{side}_wheel_link', vel_mps=float(speed))
                             for side, speed in zip(('left', 'right'), wheel_speeds)]
            self.wheel_pub.publish(wheels)
        else:
            js.name = ['left1_joint', 'right1_joint', 'lf_wheel_joint', 'rf_wheel_joint', 'lb_wheel_joint', 'rb_wheel_joint']
            js.position = [self.steer, self.steer] + [self.wheel_angle] * 4
        self.joint_pub.publish(js)

        if self.set_state.service_is_ready():
            req = SetEntityState.Request()
            req.state = EntityState(name=self.entity, reference_frame='world')
            req.state.pose = p
            self.set_state.call_async(req)


def main():
    rclpy.init()
    rclpy.spin(KinematicVehicle())


if __name__ == '__main__':
    main()
