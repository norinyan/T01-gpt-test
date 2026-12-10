"""录制器边界检查，不启动 ROS 或访问机器人。"""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch
import tempfile
import json
from types import SimpleNamespace

spec = importlib.util.spec_from_file_location('wheelmode_record', Path(__file__).resolve().parents[1]/'tools/wheelmode_record.py')
record = importlib.util.module_from_spec(spec)
spec.loader.exec_module(record)


class CaptureTest(unittest.TestCase):
    def test_resource_stop_limits(self):
        self.assertEqual(record.stop_reason(1, 1, 100, 10, 10, 20), '')
        self.assertEqual(record.stop_reason(10, 1, 100, 10, 10, 20), 'duration_limit')
        self.assertEqual(record.stop_reason(1, 10, 100, 10, 10, 20), 'size_limit')
        self.assertEqual(record.stop_reason(1, 1, 19, 10, 10, 20), 'disk_reserve')

    def test_diagnostic_topics_are_present_without_raw_images_or_lidar(self):
        self.assertTrue({'/planning/cmd_vel', '/vel_cmd', '/fusion_odom', '/wheel_status',
                         '/local_planning/status', '/rosout', '/tf_static'} <= set(record.TOPICS))
        self.assertEqual(len(record.TOPICS), len(set(record.TOPICS)))
        self.assertNotIn('/lidar_rawdata', record.TOPICS)

    def test_failed_recorder_restarts_into_a_new_directory(self):
        # Fake a crash then a normal exit; no ROS process is launched and the
        # failed bag's output path must never be reused by the restart.
        commands=[]
        def launch(command, **_kwargs):
            commands.append(list(command))
            code=-6 if len(commands)==1 else 0
            return SimpleNamespace(returncode=code,poll=lambda:code)
        with tempfile.TemporaryDirectory() as temporary:
            output=Path(temporary)/'capture'
            with patch.dict(record.os.environ,T01_SN='T01PA00200001'), \
                 patch('sys.argv',['recorder','--output',str(output)]), \
                 patch.object(record,'snapshot'),patch.object(record,'processes',return_value=[]), \
                 patch.object(record.subprocess,'Popen',side_effect=launch), \
                 patch.object(record.time,'sleep'),patch.object(record.signal,'signal'):
                record.main()
            self.assertEqual(len(commands),2)
            self.assertEqual(commands[0][commands[0].index('-o')+1],str(output/'bag'))
            self.assertEqual(commands[1][commands[1].index('-o')+1],str(output/'bag-retry-1'))
            self.assertEqual(json.loads((output/'finished.json').read_text())['returncode'],0)


if __name__ == '__main__':
    unittest.main()
