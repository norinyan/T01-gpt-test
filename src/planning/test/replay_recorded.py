#!/usr/bin/env python3
"""以原始时间回放现场输入；只比较规划输出，不将旧里程计当作新版闭环结果。"""
import argparse
import collections
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time


def stop(process):
    """只回收本脚本创建的独立进程组，确保回放中断后不遗留节点。"""
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', type=Path, required=True)
    parser.add_argument('--segment', default='bag_segment_02')
    parser.add_argument('--node', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--domain', type=int, default=226)
    args = parser.parse_args()
    assert 1 <= args.domain <= 232, 'Use a dedicated non-production DDS domain'
    case, output = args.case.resolve(), args.output.resolve()
    bag = case / args.segment
    assert (bag / 'metadata.yaml').is_file() and args.node.is_file()
    output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1')

    import rclpy
    from geometry_msgs.msg import Twist, TransformStamped
    from planning_interfaces.msg import LocalStatus
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Bool
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from tf2_ros import StaticTransformBroadcaster

    inputs = ['/fusion_odom', '/wheel_status', '/tf', '/tf_static',
              '/navigation/enabled', '/planning/global_path',
              '/map_builder/static_occupied_points', '/map_builder/static_obstacles',
              '/map_builder/dynamic_obstacles', '/map_builder/dynamic_occupied_points',
              '/map_builder/observation_status']
    # 仅在录制已停止后核对输入；绝不查询正在写入的SQLite。
    with sqlite3.connect('file:' + str(next(bag.glob('*.db3'))) + '?mode=ro', uri=True) as db:
        available = {r[0] for r in db.execute('SELECT name FROM topics')}
        assert set(inputs) <= available, set(inputs) - available
    rclpy.init()
    observer = rclpy.create_node('recorded_planning_observer')
    data = {'case': str(case), 'segment': args.segment, 'node': str(args.node),
            'node_sha256': hashlib.sha256(args.node.read_bytes()).hexdigest(),
            'platform': os.uname().machine,
            'domain': args.domain, 'mode_changes': [], 'commands': [], 'statuses': [],
            'limitation': 'Recorded state is open-loop; timing is host-specific.'}
    clock, mode, seen_enabled, takeover = 0., None, False, False

    def on_clock(message):
        nonlocal clock
        clock = message.clock.sec + message.clock.nanosec * 1e-9

    def on_mode(message):
        nonlocal mode, seen_enabled, takeover
        if mode != message.data:
            data['mode_changes'].append([clock, message.data])
        mode = message.data
        takeover = seen_enabled and not mode
        seen_enabled = seen_enabled or mode

    observer.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
    observer.create_subscription(Bool, '/navigation/enabled', on_mode,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    observer.create_subscription(Twist, '/replay/cmd_vel',
                                 lambda m: data['commands'].append([clock, m.linear.x, m.angular.z, mode]), 100)
    observer.create_subscription(LocalStatus, '/local_planning/status',
                                 lambda m: data['statuses'].append([clock, m.state, m.reason, mode]), 100)
    # 途中录制可能错过其他发布者的静态TF；只用同次启动的真实URDF补齐固定关节。
    supplemental = case / 'fixed_transforms.json'
    broadcaster = StaticTransformBroadcaster(observer)
    if supplemental.is_file():
        source = json.loads(supplemental.read_text())
        data['supplemental_fixed_tf_source'] = source['source']
        transforms = []
        for entry in source['transforms']:
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = entry['parent'], entry['child']
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = entry['xyz']
            roll, pitch, yaw = (angle * .5 for angle in entry['rpy'])
            cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
            rotation = transform.transform.rotation
            rotation.x, rotation.y = sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy
            rotation.z, rotation.w = cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy
            transforms.append(transform)
        broadcaster.sendTransform(transforms)
    node = player = None
    began = time.monotonic()
    try:
        # 输出与真实执行器隔离；仅此节点消费bag里的全局路径，不另起全局规划。
        with (output / 'node.log').open('w') as node_log, (output / 'player.log').open('w') as player_log:
            command = [str(args.node), '--ros-args', '-p', 'use_sim_time:=true',
                       '-p', 'robot_type:=T01PA002', '-p', 'base_height_from_tf:=true',
                       '-p', 'require_navigation_mode:=true',
                       '-p', 'config_dir:=' + str(case / 'config/planning'),
                       '-p', 'maps_dir:=' + str(case / 'maps'), '-r', '/cmd_vel:=/replay/cmd_vel']
            node = subprocess.Popen(command, stdout=node_log, stderr=subprocess.STDOUT, start_new_session=True)
            # 等待DDS发现，避免丢失bag开始处唯一的锁存TF和路径。
            for _ in range(50):
                rclpy.spin_once(observer, timeout_sec=.02)
                assert node.poll() is None, 'planner exited; see node.log'
            player = subprocess.Popen(['ros2', 'bag', 'play', str(bag), '--clock', '100',
                                       '--rate', '1.0', '--disable-keyboard-controls', '--topics', *inputs],
                                      stdout=player_log, stderr=subprocess.STDOUT, start_new_session=True)
            while player.poll() is None and not takeover:
                rclpy.spin_once(observer, timeout_sec=.02)
                assert node.poll() is None, 'planner exited; see node.log'
                assert time.monotonic() - began < 220, 'replay exceeded bounded run time'
            data['ended_on_takeover'] = takeover
            data['player_returncode_before_stop'] = player.poll()
            if not takeover:
                assert player.returncode == 0, 'bag playback failed; see player.log'
            assert data['commands'] and data['statuses'] and seen_enabled, 'no active planning observations'
            assert clock > 0., 'observer did not receive the bag clock'
            assert any(row[3] and row[2] != '等待新鲜定位' for row in data['statuses']), 'missing replay odometry/TF'
    finally:
        stop(player)
        stop(node)
        data['wall_seconds'] = time.monotonic() - began
        (output / 'trace.json').write_text(json.dumps(data, ensure_ascii=False) + '\n')
        observer.destroy_node()
        rclpy.shutdown()
    active = [row for row in data['commands'] if row[3]]
    reasons = collections.Counter(row[2] for row in data['statuses'] if row[3])
    summary = {'active_command_samples': len(active),
               'zero_forward_samples': sum(abs(row[1]) < .001 for row in active),
               'active_reason_samples': dict(reasons), 'ended_on_takeover': takeover}
    (output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(summary, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
