#!/usr/bin/env python3
"""运行全部规划测试；要求先 source 新安装环境，只使用本机隔离 DDS。"""
import argparse
import hashlib
import json
import os
import signal
import shutil
from pathlib import Path
import subprocess
import sys
import time


def stop_children(marker):
    """仅回收带本轮唯一标记的本机测试进程组，包括另开session的ROS launch。"""
    groups = set()
    needle = ('PLANNING_TEST_OUTPUT=' + str(marker)).encode()
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        try:
            if needle in entry.joinpath('environ').read_bytes().split(b'\0'):
                group = os.getpgid(int(entry.name))
                if group != os.getpgrp():
                    groups.add(group)
        except (OSError, ProcessLookupError):
            continue
    for group in groups:
        try:
            os.killpg(group, signal.SIGINT)
        except ProcessLookupError:
            pass
    if groups:
        time.sleep(3)  # allow ROS launch to shut down children and flush logs
    for group in groups:
        try:
            os.killpg(group, signal.SIGKILL)
        except ProcessLookupError:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-root', type=Path, default=Path('build'))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--recorded-scene', type=Path, default=os.environ.get('T01_RECORDED_SCENE'),
                        help='实录场景JSON；兼容T01_RECORDED_SCENE，未提供时该用例明确跳过')
    args = parser.parse_args()
    project = Path(__file__).resolve().parents[1]
    scene = args.recorded_scene.resolve() if args.recorded_scene else None
    if scene and not scene.is_file():
        parser.error('recorded scene does not exist: ' + str(scene))
    build = args.build_root.resolve()
    # 缺少构建时ctest可能以“No tests were found”成功退出，提前拒绝空测试。
    for name in ('motion_test', 'collision_markers_test', 't01_regression_test'):
        if not (build / 'local_planning' / name).is_file():
            parser.error('missing planning test binary: ' + str(build / 'local_planning' / name))
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    odometry = output / 'odometry_build'
    environment = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='221',
                       PLANNING_TEST_OUTPUT=str(output))
    if scene:
        environment['T01_RECORDED_SCENE'] = str(scene)
    # 每轮固定源码版本、输入快照和执行环境，保留给下一轮同条件比较。
    manifest = {'source_commit': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=project, text=True).strip(),
                'source_dirty': bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=project, text=True)),
                'build_root': str(build), 'platform': os.uname().machine,
                'recorded_scene': str(scene) if scene else None,
                'recorded_scene_sha256': hashlib.sha256(scene.read_bytes()).hexdigest() if scene else None,
                'recorded_scene_enabled': bool(scene), 'ROS_LOCALHOST_ONLY': '1'}
    (output / 'run_manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    print('Recorded scene: ' + (str(scene) if scene else 'not supplied; recorded-map case will be skipped'), flush=True)
    # 不在第一个失败处退出；保留所有组的真实输出，避免只报通过的子集。
    stages = [
        ('planning_cpp', ['ctest', '--test-dir', str(build / 'local_planning'), '--output-on-failure']),
        ('odometry_configure', ['cmake', '-S', str(project / 'test/odometry'), '-B', str(odometry), '-DCMAKE_BUILD_TYPE=Release']),
        ('odometry_build', ['cmake', '--build', str(odometry), '-j4']),
        ('odometry_cpp', ['ctest', '--test-dir', str(odometry), '--output-on-failure']),
        ('python_interfaces', [sys.executable, '-u', '-m', 'unittest', 'discover', '-s', str(project / 'test'), '-p', 'test_*.py', '-v']),
        ('model_dispatch', [sys.executable, '-u', str(project / 'test/test_model_dispatch.py'), '--output', str(output / 'dispatch')]),
        ('company_interface', [sys.executable, '-u', str(project / 'test/test_t01_company_interface.py'), '--output', str(output / 'interface')]),
    ]
    results = []
    for name, command in stages:
        began = time.monotonic()
        log = output / (name + '.log')
        with log.open('w') as stream:
            process = subprocess.Popen(command, cwd=project, env=environment, stdout=stream,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            try:
                code = process.wait(timeout=240)
            except (subprocess.TimeoutExpired, KeyboardInterrupt) as error:
                # SIGINT lets ROS fixtures run their finally cleanup first;
                # never leave publishers alive after a timed-out stage.
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                # rclpy can consume SIGINT and continue a later subTest.
                # Reap its independently grouped launch children as well.
                stop_children(output)
                if isinstance(error, KeyboardInterrupt):
                    raise
                code = 124
        results.append({'stage': name, 'passed': code == 0, 'returncode': code,
                        'seconds': round(time.monotonic() - began, 3), 'log': str(log)})
        print(('PASS ' if code == 0 else 'FAIL ') + name, flush=True)
        if code:
            print(log.read_text()[-1800:], flush=True)
        # 每组完成即保存；中断后也能明确哪些测试尚未运行。
        (output / 'results.json').write_text(json.dumps(results, ensure_ascii=False, indent=2) + '\n')
        if name == 'planning_cpp' and (build / 'local_planning/test_results').is_dir():
            # CTest下次会覆盖构建目录；本轮XML必须随日志独立保存。
            shutil.copytree(build / 'local_planning/test_results', output / 'planning_test_results')
    return 0 if all(r['passed'] for r in results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
