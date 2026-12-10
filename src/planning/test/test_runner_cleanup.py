"""中断测试时，新建session的模拟ROS子进程也必须被清理；不触及真实服务。"""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

from run_all import stop_children


class RunnerCleanupTest(unittest.TestCase):
    def test_missing_build_is_not_reported_as_success(self):
        # 未编译不能被ctest的空测试成功状态误判为整轮通过。
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / 'results'
            environment = dict(os.environ)
            environment.pop('T01_RECORDED_SCENE', None)
            result = subprocess.run([sys.executable, str(Path(__file__).with_name('run_all.py')),
                '--build-root', str(Path(temporary) / 'missing'), '--output', str(output)],
                env=environment, capture_output=True, text=True, timeout=5)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('missing planning test binary', result.stderr)
            self.assertFalse(output.exists())

    def test_missing_recorded_scene_is_not_silently_skipped(self):
        # 显式要求实录回归时，路径错误必须失败，不能悄悄降级为合成测试。
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / 'results'
            result = subprocess.run([sys.executable, str(Path(__file__).with_name('run_all.py')),
                '--recorded-scene', str(Path(temporary) / 'missing.json'), '--output', str(output)],
                capture_output=True, text=True, timeout=5)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('recorded scene does not exist', result.stderr)
            self.assertFalse(output.exists())

    def test_owned_new_session_children_are_reaped(self):
        with tempfile.TemporaryDirectory() as temporary:
            pid_file = Path(temporary) / 'child.pid'
            # A parent that ignores SIGINT models rclpy's signal interception;
            # its independently grouped child must not poison the next test.
            code = ('import signal,subprocess,sys,time;from pathlib import Path;'
                    'signal.signal(signal.SIGINT,signal.SIG_IGN);'
                    'p=subprocess.Popen([sys.executable,"-c","import time;time.sleep(60)"],start_new_session=True);'
                    'Path(sys.argv[1]).write_text(str(p.pid));time.sleep(60)')
            process = subprocess.Popen([sys.executable, '-c', code, str(pid_file)],
                env=dict(os.environ, PLANNING_TEST_OUTPUT=temporary), start_new_session=True)
            try:
                until = time.monotonic() + 5
                while not pid_file.exists() and time.monotonic() < until:
                    time.sleep(.02)
                self.assertTrue(pid_file.exists())
                child = int(pid_file.read_text())
                stop_children(temporary)
                process.wait(timeout=3)
                stat = Path('/proc') / str(child) / 'stat'
                self.assertTrue(not stat.exists() or stat.read_text().rsplit(')', 1)[1].split()[0] == 'Z')
            finally:
                if process.poll() is None:
                    stop_children(temporary)
                    process.wait(timeout=3)
