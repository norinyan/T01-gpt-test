#!/usr/bin/env python3
"""保存统一起点和目标，并通过现有 /goal_pose 入口复跑测试。"""
import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformListener


def pose_values(values):
    x, y, yaw = (float(value) for value in values)
    if not all(math.isfinite(value) for value in (x, y, yaw)):
        raise ValueError('x、y、yaw 必须为有限数值')
    return x, y, yaw


def wait_for(node, condition, failure):
    deadline = time.monotonic() + 5.0
    while not condition():
        if time.monotonic() >= deadline:
            raise RuntimeError(failure)
        rclpy.spin_once(node, timeout_sec=0.1)


def planar_pose(p, q):
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-8:
        raise ValueError('底盘位姿的四元数无效')
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    return pose_values((p.x, p.y, math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))


def read_pose(node, topic):
    if not topic:
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        try:
            wait_for(node, lambda: buffer.can_transform('world', 'base_link', Time()),
                     '未收到 world → base_link 的底盘 TF')
            transform = buffer.lookup_transform('world', 'base_link', Time()).transform
            return planar_pose(transform.translation, transform.rotation)
        finally:
            listener.unregister()

    position = None

    def receive(msg):
        nonlocal position
        if msg.header.frame_id == 'world' and msg.child_frame_id == 'base_link':
            position = planar_pose(msg.pose.pose.position, msg.pose.pose.orientation)

    subscription = node.create_subscription(Odometry, topic, receive, qos_profile_sensor_data)
    try:
        wait_for(node, lambda: position is not None, f'{topic} 未收到 world → base_link 的底盘里程计')
        return position
    finally:
        node.destroy_subscription(subscription)


def save_case(node, args):
    start = read_pose(node, args.odom)
    goal = pose_values(args.goal)
    with args.case.open('x') as stream:
        yaml.safe_dump({'start': list(start), 'goal': list(goal)}, stream, sort_keys=False)
    print(f'已保存 {args.case}，起点 {start}，目标 {goal}')


def start_case(node, args):
    case = yaml.safe_load(args.case.read_text())
    if not isinstance(case, dict):
        raise ValueError('测试路线需要包含 start 和 goal')
    start = pose_values(case['start'])
    gx, gy, yaw = pose_values(case['goal'])
    if not (math.isfinite(args.position_tolerance) and args.position_tolerance > 0
            and math.isfinite(args.yaw_tolerance) and 0 < args.yaw_tolerance <= math.pi):
        raise ValueError('起点容差需要为有限正数，航向容差不超过 π')
    publisher = node.create_publisher(PoseStamped, '/goal_pose', 10)
    wait_for(node, lambda: publisher.get_subscription_count() > 0, '/goal_pose 未找到订阅者')
    x, y, heading = read_pose(node, args.odom)
    distance = math.hypot(x - start[0], y - start[1])
    angle = abs(math.remainder(heading - start[2], math.tau))
    if distance > args.position_tolerance or angle > args.yaw_tolerance:
        raise RuntimeError(f'请先回到标记起点，当前相差 {distance:.3f} m、{math.degrees(angle):.1f}°')
    goal = PoseStamped()
    goal.header.frame_id = 'world'
    goal.pose.position.x, goal.pose.position.y = gx, gy
    goal.pose.orientation.z = math.sin(yaw / 2)
    goal.pose.orientation.w = math.cos(yaw / 2)
    publisher.publish(goal)
    if not publisher.wait_for_all_acked(Duration(seconds=2.0)):
        raise RuntimeError('未收到目标话题的 DDS 确认，请核对导航状态')
    print(f'已发送 {args.case} 的目标 ({gx:.3f}, {gy:.3f}, {yaw:.3f} rad)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='action', required=True)
    save = commands.add_parser('save', help='用当前位姿和指定目标保存测试路线')
    save.add_argument('--goal', type=float, nargs=3, metavar=('X', 'Y', 'YAW'), required=True)
    start = commands.add_parser('start', help='核对起点并发送同一个目标')
    start.add_argument('--position-tolerance', type=float, default=0.10, help='起点位置容差，m')
    start.add_argument('--yaw-tolerance', type=float, default=math.radians(5), help='起点航向容差，rad')
    for command in (save, start):
        command.add_argument('case', type=Path)
        command.add_argument('--odom', help='指定底盘里程计话题；默认使用 world → base_link 的 TF')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('control_plot_run')
    try:
        (save_case if args.action == 'save' else start_case)(node, args)
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, yaml.YAMLError) as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
