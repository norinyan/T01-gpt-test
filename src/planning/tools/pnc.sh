#!/usr/bin/env bash
set -e

usage() {
  printf '用法：bash pnc.sh {record|info}\n' >&2
  exit 2
}

[[ $# -eq 1 ]] || usage
case "$1" in
  record)
    bag="/opt/data/T01_PNC_Debug_$(date +%H%M%S_%m%d%Y)"
    printf '录包目录：%s\n' "$bag"

    exec ros2 bag record -s sqlite3 -o "$bag" \
      /joy_stick /navigation/enabled /navigation/control_status /goal_pose \
      /planning/global_path /global_planning/status \
      /planning/local_trajectory /planning/local_motion /local_planning/status /planning/tracking_debug \
      /planning/cmd_vel /vel_cmd /wheel_status /joint_status \
      /initialpose /fusion_odom /localization/health /imu_data /tf /tf_static \
      /map_builder/static_obstacles /map_builder/static_occupied_points \
      /map_builder/dynamic_obstacles /map_builder/dynamic_occupied_points /map_builder/observation_status \
      /rosout
    ;;
  info)
    exec python3 - <<'PNC_INFO_PY'
"""Live T01 telemetry. Print one five-line snapshot per second."""

from datetime import datetime
import json
import math
import os
import shutil
import sys
from time import monotonic
from unicodedata import combining, east_asian_width

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from planning_interfaces.msg import LocalStatus, TrackingSample
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from yy_msgs.msg import JointFbArray


GLOBAL_LABELS = {
    'idle': 'IDLE', 'planning': 'PLANNING', 'replanning': 'REPLANNING',
    'path': 'READY', 'arrived': 'READY', 'failed': 'ERROR',
}
LOCAL_LABELS = {
    LocalStatus.IDLE: 'IDLE', LocalStatus.PREPARING: 'PREPARING',
    LocalStatus.FOLLOWING: 'FOLLOWING', LocalStatus.ARRIVED: 'ARRIVED',
    LocalStatus.BLOCKED: 'BLOCKED', LocalStatus.FAILED: 'ERROR',
}


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def vw(v, w):
    return f'({v:.2f},{w:.2f})' if math.isfinite(v) and math.isfinite(w) else '--'


def pose_vw(yaw, v, w):
    return f'({math.degrees(yaw):.0f},{v:.2f},{w:.2f})' if all(map(math.isfinite, (yaw, v, w))) else '--'


def clip(text, width):
    # ROS failure reasons may contain Chinese characters, which use two columns.
    result = []
    for char in text:
        if not char.isprintable():
            continue
        width -= 0 if combining(char) else (2 if east_asian_width(char) in 'WF' else 1)
        if width < 0:
            break
        result.append(char)
    return ''.join(result)


class Telemetry(Node):
    def __init__(self):
        super().__init__('pnc_telemetry')
        self.latest = {}
        self.separator = ''
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        cmd_topic = os.environ.get('PNC_CMD_TOPIC', '/planning/cmd_vel')
        for key, msg_type, topic, qos in (
            ('global', String, '/global_planning/status', latched),
            ('path', Path, '/planning/global_path', latched),
            ('enabled', Bool, '/navigation/enabled', latched),
            ('local', LocalStatus, '/local_planning/status', 1),
            ('tracking', TrackingSample, '/planning/tracking_debug', qos_profile_sensor_data),
            ('cmd', Twist, cmd_topic, qos_profile_sensor_data),
            ('joints', JointFbArray, '/joint_status', qos_profile_sensor_data),
        ):
            self.create_subscription(msg_type, topic, lambda msg, name=key: self.receive(name, msg), qos)
        self.create_timer(1.0, self.draw)

    def receive(self, key, msg):
        if key == 'global':
            try:
                msg = json.loads(msg.data)
            except ValueError:
                return
            if not isinstance(msg, dict):
                return
        elif key == 'path':
            msg = (stamp_ns(msg.header.stamp), len(msg.poses))
        self.latest[key] = (monotonic(), msg)

    def get(self, key, max_age=None):
        received, msg = self.latest.get(key, (0.0, None))
        return msg if max_age is None or monotonic() - received <= max_age else None

    def draw(self):
        global_status = self.get('global', 3.0) or {}
        global_state = global_status.get('state')
        path = self.get('path')
        local = self.get('local', 1.0)
        tracking = self.get('tracking', 0.5)
        command = self.get('cmd', 0.5)
        joints = self.get('joints', 0.5)
        enabled = self.get('enabled', 1.0)
        enabled = enabled.data if enabled is not None else global_status.get('navigation_enabled')

        global_label = GLOBAL_LABELS.get(global_state, '--')
        path_stamp = global_status.get('path_stamp', 0)
        global_detail = ''
        if path and path_stamp and path[0] == path_stamp:
            global_detail = f'points={path[1]}'
        if global_state == 'failed':
            global_detail = str(global_status.get('reason') or '')

        local_state = local.state if local is not None else None
        same_path = local is not None and path_stamp and stamp_ns(local.path_stamp) == path_stamp
        if global_state == 'arrived' or (same_path and local_state == LocalStatus.ARRIVED):
            nav = 'DONE'
        elif enabled and (global_state == 'failed' or (same_path and local_state == LocalStatus.FAILED)):
            nav = 'ERROR'
        elif enabled is None:
            nav = '--'
        else:
            active = global_status.get('task_active') or (local is not None and local.navigation_active)
            nav = 'RUNNING' if enabled and active else 'IDLE'

        body, reference, preview = '--', '--', []
        if tracking is not None:
            age_ns = stamp_ns(tracking.header.stamp) - stamp_ns(tracking.odom_stamp)
            if stamp_ns(tracking.odom_stamp) > 0 and 0 <= age_ns <= 500_000_000:
                body = pose_vw(tracking.actual_yaw, tracking.actual_v, tracking.actual_w)
            if tracking.reference_valid:
                reference = vw(tracking.reference_v, tracking.reference_w)
                preview = [pose_vw(*point) for point in zip(tracking.preview_yaw, tracking.preview_v, tracking.preview_w)]
        output = vw(command.linear.x, command.angular.z) if command is not None else '--'
        rpm = {}
        if joints is not None:
            rpm = {joint.name: f'{joint.vel * 60 / math.tau:+.1f}' for joint in joints.joints
                   if not joint.stale and math.isfinite(joint.vel)}
        wheels = f"({rpm.get('left_wheel', '--')},{rpm.get('right_wheel', '--')})"

        width = (shutil.get_terminal_size().columns or 80) - 1 if sys.stdout.isatty() else math.inf
        local_label = LOCAL_LABELS.get(local_state, '--')
        if local_state == LocalStatus.FOLLOWING and not local.has_executable_trajectory:
            local_label = 'WAITING'
        local_line = f'Local    {local_label:<11} ref/{TrackingSample.PREVIEW_STEP:g}s='
        shown = []
        for point in preview:
            if len(local_line) + len(' '.join([*shown, point])) > width:
                break
            shown.append(point)
        rows = (
            f'Time     {datetime.now():%H:%M:%S}',
            f'Global   {global_label:<11} {global_detail}',
            f'States   {nav:<11} body={body:<18} wheel_rpm={wheels}',
            local_line + (' '.join(shown) if shown else '--'),
            f'Control  {"":11} ref={reference:<18} cmd={output}',
        )
        print(self.separator + '\n'.join(clip(row.rstrip(), width) for row in rows), flush=True)
        self.separator = '\n' + '-' * 37 + '\n\n'


def main():
    if not hasattr(TrackingSample, 'PREVIEW_STEP'):
        raise SystemExit('telemetry needs the updated planning_interfaces; source the rebuilt ROS setup first')
    rclpy.init()
    node = Telemetry()
    try:
        node.draw()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
PNC_INFO_PY
    ;;
  *) usage ;;
esac
