#!/usr/bin/env python3
"""103 导航诊断录制；仅订阅，独立于导航部署进程，保留版本/配置/日志。"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time

# 只录制诊断所需输入输出，不引入相机/原始雷达的带宽和压缩负载。
TOPICS = '''/fusion_odom /imu_data /wheel_status /joint_status /joint_tf /tf /tf_static
/planning/cmd_vel /vel_cmd /joy_stick /navigation/enabled /navigation/control_status
/goal_pose /initialpose /planning/global_path /planning/local_trajectory /planning/local_motion
/planning/local_heading /planning/local_obstacles /planning/collision_debug /planning/tracking_debug
/local_planning/status /global_planning/status /localization/health
/map_builder/static_occupied_points /map_builder/static_obstacles
/map_builder/dynamic_occupied_points /map_builder/dynamic_obstacles
/map_builder/observation_status /rosout /parameter_events'''.split()


def stop_reason(elapsed, size, free, duration, maximum, reserve):
    """达到任一资源边界就结束录包，单位均为秒或字节。"""
    if free < reserve:
        return 'disk_reserve'
    if size >= maximum:
        return 'size_limit'
    if elapsed >= duration:
        return 'duration_limit'
    return ''


def processes():
    """仅提取导航进程信息和允许的 ROS 环境项，不保存整个环境。"""
    result = []
    for path in Path('/proc').glob('[0-9]*'):
        try:
            command = (path/'cmdline').read_bytes().replace(b'\0', b' ').decode()
            if 'hfun_runtime/install/' not in command and 'full_robot.launch.py' not in command:
                continue
            allowed = {'T01_SN', 'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'CYCLONEDDS_URI'}
            env = dict(item.decode().split('=', 1) for item in (path/'environ').read_bytes().split(b'\0')
                       if b'=' in item and item.split(b'=')[0].decode() in allowed)
            result.append({'pid': int(path.name), 'command': command, 'environment': env})
        except (OSError, UnicodeError):
            continue
    return sorted(result, key=lambda entry: entry['pid'])


def snapshot(output, runtime, entries, name):
    """部署前后均留配置与二进制哈希；日志按 PID 收集，保留原文件名。"""
    destination = output/name
    destination.mkdir()
    config = destination/'config'
    config.mkdir()
    patterns = ['planning/*.yaml', 'control/t01_velocity.yaml', 'navigation_mode.yaml',
                'robot/joint_tf.yaml', 'sensors/calibration.yaml']
    for pattern in patterns:
        for source in (runtime/'config').glob(pattern):
            target = config/source.relative_to(runtime/'config')
            target.parent.mkdir(parents=True, exist_ok=True)
            try:
                shutil.copy2(source, target)
            except FileNotFoundError:
                pass  # 部署原子替换配置时，下一次快照再保存。
    hashes = {}
    for relative in ['local_planning/lib/local_planning/_local_pa002_node',
                     'bringup/lib/bringup/navigation_mode_node',
                     'bringup/lib/bringup/t01_velocity_bridge.py']:
        path = runtime/'install'/relative
        try:
            hashes[relative] = hashlib.sha256(path.read_bytes()).hexdigest()
        except FileNotFoundError:
            hashes[relative] = 'absent_during_deployment'
    (destination/'metadata.json').write_text(json.dumps({
        'time': datetime.now(timezone.utc).isoformat(), 'processes': entries,
        'binary_sha256': hashes}, indent=2)+'\n')
    logs = destination/'logs'
    logs.mkdir()
    pids = {entry['pid'] for entry in entries}
    for path in (Path.home()/'.ros/log').glob('*'):
        match = re.search(r'_(\d+)_', path.name)
        if path.is_file() and match and int(match[1]) in pids:
            shutil.copy2(path, logs/path.name)
        elif path.is_dir() and any(path.name.endswith('-'+str(pid)) for pid in pids):
            if (path/'launch.log').is_file():
                shutil.copy2(path/'launch.log', logs/(path.name+'-launch.log'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--runtime', default='/home/agx/hfun_runtime', type=Path)
    parser.add_argument('--duration', type=float, default=5400.)
    parser.add_argument('--max-gib', type=float, default=8.)
    parser.add_argument('--min-free-gib', type=float, default=15.)
    args = parser.parse_args()
    if os.environ.get('T01_SN') != 'T01PA00200001':
        parser.error('this capture is restricted to T01PA00200001')
    if not all(0. < value < float('inf') for value in [args.duration, args.max_gib, args.min_free_gib]):
        parser.error('resource limits must be positive and finite')
    if shutil.disk_usage(args.output.parent).free < args.min_free_gib*1024**3:
        parser.error('insufficient free disk space for capture')
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'recorder.pid').write_text(str(os.getpid())+'\n')
    (args.output/'topics.json').write_text(json.dumps(TOPICS, indent=2)+'\n')
    # Explicit QoS preserves cached mode/paths and accepts best-effort sensors.
    qos = args.output/'qos.yaml'
    latched = ['/tf_static', '/navigation/enabled', '/navigation/control_status',
               '/planning/global_path', '/planning/local_trajectory', '/planning/local_motion', '/planning/local_heading']
    sensors = ['/fusion_odom', '/wheel_status', '/imu_data', '/joint_status', '/joint_tf', '/joy_stick',
               '/planning/tracking_debug']
    qos.write_text(''.join(f'{topic}:\n  reliability: reliable\n  durability: transient_local\n  history: keep_last\n  depth: 100\n'
                           for topic in latched)+''.join(
        f'{topic}:\n  reliability: best_effort\n  durability: volatile\n  history: keep_last\n  depth: 100\n' for topic in sensors))
    running = True
    def stop(_signal, _frame):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    start = time.monotonic()
    entries = processes()
    snapshot(args.output, args.runtime, entries, 'start')
    # timeout supplies a second time limit if the supervising process dies.
    command = ['timeout', '--foreground', '--signal=INT', '--kill-after=30s', str(args.duration),
               'ros2', 'bag', 'record', '-o', str(args.output/'bag'), '-s', 'sqlite3',
               '--max-bag-size', str(256*1024**2), '--max-cache-size', str(32*1024**2),
               '--qos-profile-overrides-path', str(qos), *TOPICS]
    reason = 'requested'
    restarts = 0
    with (args.output/'rosbag.log').open('w') as log, (args.output/'resources.jsonl').open('w') as resources:
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while running:
                size = sum(path.stat().st_size for path in args.output.rglob('*.db3'))
                free = shutil.disk_usage(args.output).free
                resources.write(json.dumps({'time': time.time(), 'elapsed': time.monotonic()-start,
                                            'bag_bytes': size, 'free_bytes': free,
                                            'loadavg': os.getloadavg()})+'\n')
                resources.flush()
                reason = stop_reason(time.monotonic()-start, size, free, args.duration,
                                     args.max_gib*1024**3, args.min_free_gib*1024**3)
                if reason:
                    break
                if child.poll() is not None:
                    resources.write(json.dumps({'time': time.time(), 'recorder_exit': child.returncode,
                                                'restart': restarts})+'\n');resources.flush()
                    if child.returncode == 0 or restarts >= 3:
                        reason = 'recorder_exited'
                        break
                    # 异常退出的原卷保留；新卷重启，绝不覆盖或在线读写旧数据库。
                    restarts += 1
                    command[command.index('-o')+1] = str(args.output/f'bag-retry-{restarts}')
                    child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                current = processes()
                if current != entries:
                    snapshot(args.output, args.runtime, entries, f'before-change-{int(time.time())}')
                    entries = current
                    snapshot(args.output, args.runtime, entries, f'after-change-{int(time.time())}')
                time.sleep(5.)
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)  # timeout 只向 recorder 转发一次，等待写完 metadata。
                try:
                    child.wait(timeout=30.)
                except subprocess.TimeoutExpired:
                    child.send_signal(signal.SIGTERM)
                    child.wait(timeout=10.)
            snapshot(args.output, args.runtime, entries, 'end')
            (args.output/'finished.json').write_text(json.dumps({
                'time': time.time(), 'reason': reason or 'requested', 'returncode': child.returncode}, indent=2)+'\n')


if __name__ == '__main__':
    main()
