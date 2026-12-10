#!/usr/bin/env python3
"""隔离测量语音节点的单核CPU百分比/RSS/PSS；audioService仅模拟受理。"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

os.environ.update(ROS_DOMAIN_ID='208', ROS_LOCALHOST_ONLY='1')
import rclpy
from ament_index_python.packages import get_package_prefix
from planning_interfaces.msg import LocalStatus
from robot_interfaces.msg import RobotHealth
from yy_msgs.srv import AudioService
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String


def usage(pid):
    # CPU按单核100%计；RSS包含共享库，PSS按共享比例计入实际内存压力。
    stat = Path(f'/proc/{pid}/stat').read_text().split(') ', 1)[1].split()
    cpu = (int(stat[11]) + int(stat[12])) / os.sysconf('SC_CLK_TCK')
    memory = {}
    for line in Path(f'/proc/{pid}/smaps_rollup').read_text().splitlines():
        if ':' in line:
            name, value = line.split(':', 1)
            if name in ('Rss', 'Pss'): memory[name.lower() + '_mib'] = int(value.split()[0]) / 1024
    return cpu, memory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=20.)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.seconds < 5: parser.error('--seconds must be at least 5')
    rclpy.init(); node = rclpy.create_node('navigation_voice_cpu_fixture')
    health = node.create_publisher(RobotHealth, '/localization/health', 1)
    local = node.create_publisher(LocalStatus, '/local_planning/status', 1)
    global_pub = node.create_publisher(String, '/global_planning/status',
        QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    calls = []
    def audio(request, response):
        calls.append(request.text); response.result_code = AudioService.Response.OK; return response
    node.create_service(AudioService, '/audioService', audio)
    next_local = next_summary = 0.
    navigating = False
    def spin():
        nonlocal next_local, next_summary
        t = time.monotonic(); stamp = node.get_clock().now().to_msg()
        if t >= next_local:
            message = LocalStatus(); message.header.stamp = stamp
            message.ready = message.inputs_valid = True
            message.navigation_active = navigating; message.stationary = navigating
            message.route_obstructed = message.dynamic_route_obstructed = navigating
            message.path_stamp.sec = 1; local.publish(message); next_local = t + .2
        if t >= next_summary:
            message = RobotHealth(); message.header.stamp = stamp; message.level = message.OK
            health.publish(message)
            state = dict(state='path' if navigating else 'idle', task_id='benchmark' if navigating else '',
                stamp=stamp.sec + stamp.nanosec * 1e-9, ready=True, task_active=navigating,
                navigation_enabled=navigating, path_stamp=1000000000)
            global_pub.publish(String(data=json.dumps(state))); next_summary = t + 1.
        rclpy.spin_once(node, timeout_sec=.02)
    def measure(pid, seconds):
        began = time.monotonic(); cpu0, _ = usage(pid); parent0, _ = usage(os.getpid())
        while time.monotonic() - began < seconds: spin()
        elapsed = time.monotonic() - began; cpu1, memory = usage(pid); parent1, _ = usage(os.getpid())
        return dict(seconds=elapsed, cpu_percent_one_core=100 * (cpu1-cpu0)/elapsed,
                    fixture_cpu_percent_one_core=100 * (parent1-parent0)/elapsed, **memory)
    process = None
    try:
        baseline = measure(os.getpid(), args.seconds)
        executable = Path(get_package_prefix('bringup')) / 'lib/bringup/navigation_voice_node'
        with tempfile.TemporaryFile() as log:
            process = subprocess.Popen([str(executable)], stdout=log, stderr=subprocess.STDOUT)
            warmup = time.monotonic() + 4
            while time.monotonic() < warmup: spin()
            idle = measure(process.pid, args.seconds)
            navigating = True
            active = measure(process.pid, args.seconds)
            assert process.poll() is None
            result = dict(platform=os.uname().machine, ros_domain=208, source_rates_hz=dict(local=5, health=1, global_status=1),
                fixture_baseline=baseline, idle=idle, blocked_navigation=active, accepted_texts=calls,
                below_one_percent_one_core=max(idle['cpu_percent_one_core'], active['cpu_percent_one_core']) < 1.)
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
            print(json.dumps(result, ensure_ascii=False, indent=2))
            return 0 if result['below_one_percent_one_core'] else 1
    finally:
        if process is not None:
            process.terminate()
            try: process.wait(timeout=5)
            except subprocess.TimeoutExpired: process.kill(); process.wait()
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
