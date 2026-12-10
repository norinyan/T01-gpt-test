#!/usr/bin/env python3
"""103 独立底盘响应实验；经原速度桥发令，B 接管、反馈超时与位移超限立即清零。"""
import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import signal
import time


@dataclass
class Stage:
    name: str
    duration: float
    start_v: float
    end_v: float
    start_w: float
    end_w: float


def plan(profile, limits, target_speed=.15, requested_acceleration=None):
    """在活动车型的限幅内生成固定阶梯；只测前进或原地左转，不自动倒车复位。"""
    for key in ('max_speed', 'max_yaw_rate', 'acceleration', 'deceleration',
                'angular_acceleration', 'angular_deceleration'):
        value = limits[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError('invalid configured motion limit: ' + key)
    stages = [Stage('zero_baseline', 4., 0., 0., 0., 0.)]
    acceleration = min(.15, limits['acceleration'])
    if requested_acceleration is not None:
        if not math.isfinite(requested_acceleration) or not 0 < requested_acceleration <= acceleration:
            raise ValueError('requested acceleration exceeds experiment/configuration bound')
        acceleration = requested_acceleration
    angular_acceleration = min(.3, limits['angular_acceleration'])
    if profile == 'speed':
        trials = [(v, 0., acceleration) for v in (.05, .10, .15, .20)]
    elif profile == 'acceleration':
        trials = [(.15, 0., a) for a in (.05, .10, .15) if a <= limits['acceleration']]
    elif profile == 'rotation':
        trials = [(0., w, acceleration) for w in (.05, .10, .15, .20)]
    elif profile == 'steady':
        # 长保持用于区分响应滞后和持续振荡；不超过首组已测试的最高指令速度。
        if not math.isfinite(target_speed) or not 0 < target_speed <= .20:
            raise ValueError('steady target must be in (0, 0.20] m/s')
        trials = [(target_speed, 0., acceleration)]
    else:
        raise ValueError('unknown profile')
    for index, (v, w, a) in enumerate(trials):
        if v > limits['max_speed'] or w > limits['max_yaw_rate']:
            raise ValueError('trial exceeds configured speed limit')
        label = f'trial_{index + 1}_v{v:.2f}_w{w:.2f}_a{a:.2f}'
        ramp = max(v / a, w / angular_acceleration)
        stop = max(v / limits['deceleration'], w / limits['angular_deceleration'])
        stages.extend([
            Stage(label + '_ramp', ramp, 0., v, 0., w),
            Stage(label + '_hold', 6. if profile == 'steady' else 2., v, v, w, w),
            Stage(label + '_brake', stop, v, 0., w, 0.),
            Stage(label + '_zero', 3., 0., 0., 0., 0.),
        ])
    stages.append(Stage('zero_final', 3., 0., 0., 0., 0.))
    return stages


def command_at(stages, elapsed):
    """以单调时间线性爬升；调度延迟不会通过补发一串命令追赶时间。"""
    for stage in stages:
        if elapsed < stage.duration:
            fraction = max(0., elapsed / stage.duration)
            return (stage.name, stage.start_v + fraction * (stage.end_v - stage.start_v),
                    stage.start_w + fraction * (stage.end_w - stage.start_w))
        elapsed -= stage.duration
    return 'complete', 0., 0.


def abort_reason(now, state, origin, profile):
    """独立于 ROS 的互锁；真实轮速不做死区裁剪，防止掩盖底盘摆动。"""
    if state.get('b_pressed'):
        return 'B takeover'
    for topic, maximum_age in (('joy', .4), ('odom', .2), ('wheels', .15), ('bridge', .2)):
        age = now - state.get(topic + '_time', -math.inf)
        if not 0 <= age <= maximum_age:
            return topic + ' feedback timeout'
    if not state.get('wheel_valid'):
        return 'invalid wheel feedback'
    if state.get('navigation_enabled'):
        return 'navigation became enabled'
    values = [*state['position'], state['yaw'], state['wheel_v'], state['odom_w'],
              state['bridge_v'], state['bridge_w']]
    if not all(math.isfinite(value) for value in values):
        return 'non-finite motion feedback'
    if abs(state['wheel_v']) > .5 or abs(state['odom_w']) > .8:
        return 'measured speed exceeded experiment bound'
    if origin is not None:
        distance = math.hypot(state['position'][0] - origin[0], state['position'][1] - origin[1])
        angle = abs(math.atan2(math.sin(state['yaw'] - origin[2]), math.cos(state['yaw'] - origin[2])))
        if distance > (.20 if profile == 'rotation' else 1.8):
            return 'experiment displacement limit'
        if angle > (1.5 if profile == 'rotation' else .30):
            return 'experiment heading limit'
    return ''


def run(args):
    # 只针对本次获准的 103；读取活动限幅，拒绝对其他机器人直接运行。
    if os.environ.get('T01_SN') != 'T01PA00200001':
        raise RuntimeError('experiment is restricted to T01PA00200001')
    import yaml
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Joy
    from std_msgs.msg import Bool
    from yy_msgs.msg import Twist as VelocityCommand, WheelFbArray

    limits = yaml.safe_load(Path(args.config).read_text())['robots']['T01PA002']['limits']
    stages = plan(args.profile, limits, args.target_speed, args.acceleration)
    # 必须先由操作者隔离现有发令进程；本工具不自行暂停或恢复其他进程。
    for pid, executable in ((args.mode_pid, 'navigation_mode_node'), (args.local_pid, 'local_node')):
        status = Path(f'/proc/{pid}/status').read_text()
        command = Path(f'/proc/{pid}/cmdline').read_bytes()
        if '\nState:\tT ' not in status or executable.encode() not in command:
            raise RuntimeError(f'{executable} must already be stopped with SIGSTOP')

    rclpy.init()
    node = rclpy.create_node('wheelmode_response_experiment', enable_rosout=False,
                            start_parameter_services=False)
    sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(Twist, '/planning/cmd_vel', 1)
    # 两个发令进程已核对为暂停；暂停的 DDS 写端可能无法回应新的锁存订阅。
    # 若任何进程被提前恢复并重新启用导航，后续 Bool 回调仍立即触发停止。
    state = {'navigation_enabled': False}
    armed = False
    interrupted = False
    subscriptions = []

    def stop_signal(signum, frame):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, stop_signal)
    signal.signal(signal.SIGTERM, stop_signal)

    def stamp(value):
        return value.sec + value.nanosec * 1e-9

    def odom(message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        # shortcut: 仅适用本次103的重合IMU/base_link标定，外参变更时改用TF转换。
        if (message.header.frame_id != 'world' or message.child_frame_id not in ('base_link', 'imuMain_link') or
                not math.isfinite(norm) or not .9 <= norm <= 1.1):
            state['odom_time'] = -math.inf
            return
        state.update(position=[p.x, p.y, p.z], yaw=math.atan2(2*(q.w*q.z + q.x*q.y), norm-2*(q.y*q.y+q.z*q.z)),
                     odom_v=message.twist.twist.linear.x, odom_w=message.twist.twist.angular.z,
                     odom_time=stamp(message.header.stamp))

    def wheels(message):
        matched = [w for w in message.wheels if w.name in ('left_wheel', 'right_wheel')]
        valid = (len(matched) == 2 and len({w.name for w in matched}) == 2 and
                 all(not w.stale and math.isfinite(w.vel_mps) for w in matched))
        state.update(wheel_valid=valid, wheels={w.name: w.vel_mps for w in matched},
                     wheel_v=sum(w.vel_mps for w in matched)/2 if valid else math.nan,
                     wheels_time=stamp(message.header.stamp))

    def joy(message):
        if (len(message.axes) != 8 or len(message.buttons) != 11 or
                any(b not in (0, 1) for b in message.buttons) or
                any(not math.isfinite(a) or abs(a) > 1.001 for a in message.axes)):
            state['joy_time'] = -math.inf
            return
        state.update(joy_time=time.time(), a_pressed=bool(message.buttons[0]),
                     b_pressed=bool(message.buttons[1]))

    def bridge(message):
        state.update(bridge_time=time.time(), bridge_v=message.linear.x, bridge_w=message.angular.z)

    subscriptions.extend([
        node.create_subscription(Odometry, '/fusion_odom', odom, sensor),
        node.create_subscription(WheelFbArray, '/wheel_status', wheels, sensor),
        node.create_subscription(Joy, '/joy_stick', joy, sensor),
        node.create_subscription(VelocityCommand, '/vel_cmd', bridge, sensor),
        node.create_subscription(Bool, '/navigation/enabled',
                                 lambda m: state.update(navigation_enabled=m.data), latched),
    ])

    def send(v, w):
        message = Twist()
        message.linear.x, message.angular.z = float(v), float(w)
        publisher.publish(message)

    reason = 'waiting for A'
    origin = None
    ready_printed = False
    last_a = True
    start = None
    deadline = time.monotonic() + 150.
    next_tick = time.monotonic()
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    try:
        with output.open('x', buffering=1) as stream:
            stream.write(json.dumps({'type': 'metadata', 'profile': args.profile, 'limits': limits,
                                     'stages': [vars(stage) for stage in stages], 'created': time.time()}) + '\n')
            while rclpy.ok() and time.monotonic() < deadline and not interrupted:
                rclpy.spin_once(node, timeout_sec=.002)
                now = time.monotonic()
                if now < next_tick:
                    continue
                delay = now - next_tick
                next_tick = now + .02
                checked = state if armed else {**state, 'b_pressed': False}
                problem = abort_reason(time.time(), checked, origin, args.profile)
                if not armed:
                    send(0., 0.)
                    # B 可以在等待阶段保持按下；A 必须先释放，且所有反馈有效后才接入。
                    a = state.get('a_pressed', False)
                    if not problem and not ready_printed:
                        print('READY: release all buttons, then press A; B aborts', flush=True)
                        ready_printed = True
                    if ready_printed and not problem and a and not last_a and not state.get('b_pressed'):
                        armed = True
                        start = now
                        origin = [*state['position'][:2], state['yaw']]
                        print('ARMED: zero baseline first', flush=True)
                    last_a = a
                    continue
                if delay > .10:
                    problem = 'experiment scheduling delay'
                phase, v, w = command_at(stages, now - start)
                if problem:
                    reason = problem
                    break
                send(v, w)
                stream.write(json.dumps({'type': 'sample', 'time': time.time(), 'elapsed': now-start,
                                         'phase': phase, 'command': [v, w], **state}) + '\n')
                if phase == 'complete':
                    reason = 'complete'
                    break
            if interrupted:
                reason = 'signal interruption'
            elif reason == 'waiting for A':
                reason = 'experiment time limit' if armed else 'A not received before time limit'
            stream.write(json.dumps({'type': 'result', 'reason': reason, 'time': time.time()}) + '\n')
    finally:
        # 经现有独立速度桥持续清零；进程异常消失时，桥的 0.5 s 看门狗仍然有效。
        until = time.monotonic() + 1.
        while time.monotonic() < until:
            send(0., 0.)
            rclpy.spin_once(node, timeout_sec=.02)
        node.destroy_node()
        rclpy.shutdown()
    print('FINISHED:', reason, str(output), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', choices=('speed', 'acceleration', 'rotation', 'steady'), required=True)
    parser.add_argument('--target-speed', type=float, default=.15)
    parser.add_argument('--acceleration', type=float)
    parser.add_argument('--mode-pid', type=int, required=True)
    parser.add_argument('--local-pid', type=int, required=True)
    parser.add_argument('--config', default='/home/agx/hfun_runtime/config/planning/robot.yaml')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    run(args)


if __name__ == '__main__':
    main()
