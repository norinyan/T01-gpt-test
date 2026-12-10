"""隔离 ROS 域实测：两种 SN 标定、x86 配置选文件；文件位于 resource，版本可缺省。"""
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo
from tf2_msgs.msg import TFMessage
from ament_index_python.packages import get_package_prefix

ROOT = Path(__file__).resolve().parents[1]
# 独立运行时默认使用源码工作区，测试入口无需预先导出额外路径变量。
RESOURCE = Path(os.environ.get('HFUN_RUNTIME_ROOT', str(ROOT.parents[1]))) / 'resource'


def main():
    os.environ.update(ROS_DOMAIN_ID='89', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    os.environ.pop('CYCLONEDDS_URI', None)
    rclpy.init()
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    with tempfile.TemporaryDirectory(prefix='hfun-calibration-resource-') as temporary:
        directory = Path(temporary) / 'hfun_runtime'
        config, resource = directory / 'config', directory / 'resource'
        shutil.copytree(ROOT / 'config', config)
        # 另测 ARM 部署布局：复制安装包，去掉开发环境变量，完全不依赖源码目录名。
        relocated = directory / 'install/bringup'
        shutil.copytree(get_package_prefix('bringup'), relocated)
        for serial in ('T01PA00100001', 'T01PA00200001', ''):
            target = resource / 'calibration' / (serial or 'legacy')
            target.mkdir(parents=True)
            for role in ('extrinsics', 'intrinsics'):
                suffix = '_' + serial if serial else ''
                shutil.copy2(RESOURCE / 'calibration' / (serial or 'legacy') / (role + suffix + '.yaml'), target)
        for serial, automatic, installed in [('T01PA00100001', True, False), ('T01PA00100001', False, False),
                ('T01PA00200001', True, False), ('T01PA00200001', False, False),
                ('T01PA00100001', True, True), ('T01PA00200001', True, True),
                ('T01PA00200001', False, 'source'), (None, False, False), ('', False, False)]:
            document = {} if serial is None else {'robot_id': 'IGNORED_CONFIG_ID' if automatic else serial}
            (config / 'sensors/calibration.yaml').write_text(json.dumps(document))
            env = dict(os.environ, HFUN_CONFIG_ROOT=str(config), HFUN_RUNTIME_ROOT=str(directory))
            if installed == 'source':
                # 最后直接验证开发者的 Hfun_Navi/resource 和源码配置，无测试路径覆盖。
                env.pop('HFUN_CONFIG_ROOT', None)
                env.pop('HFUN_RUNTIME_ROOT', None)
                env['WORKSPACE'] = str(ROOT.parents[1])
            elif installed:
                for name in ('HFUN_CONFIG_ROOT', 'HFUN_RUNTIME_ROOT', 'WORKSPACE'):
                    env.pop(name, None)
                env['AMENT_PREFIX_PATH'] = str(relocated) + ':' + env.get('AMENT_PREFIX_PATH', '')
            env.pop('T01_SN', None)
            if automatic:
                env['T01_SN'] = serial
            with tempfile.TemporaryFile(mode='w+') as log:
                process = subprocess.Popen(['ros2', 'launch', 'bringup', 'robot.launch.py'], env=env,
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                node = rclpy.create_node('check_resource_calibration')
                frames, infos = {}, []
                node.create_subscription(TFMessage, '/tf_static', lambda msg: frames.update(
                    {tf.child_frame_id: tf for tf in msg.transforms}), qos)
                node.create_subscription(CameraInfo, '/forwardCamera/camera_info', infos.append, qos)
                try:
                    deadline = time.monotonic() + 12
                    while time.monotonic() < deadline and (not infos or 'imuMain_link' not in frames):
                        rclpy.spin_once(node, timeout_sec=.1)
                        if process.poll() is not None:
                            log.seek(0)
                            raise AssertionError(log.read())
                    if not infos or 'imuMain_link' not in frames:
                        log.seek(0)
                        raise AssertionError('缺少 TF/CameraInfo：' + log.read())
                    assert infos[-1].width > 0
                    label = 'x86 源码配置与工作区资源' if installed == 'source' else (
                        'ARM 部署目录模拟' if installed else 'SN 自动选择' if automatic else 'x86 config 文件选择')
                    if serial is None or serial == '':
                        label = '省略 robot_id 读取 legacy' if serial is None else '空 robot_id 读取 legacy'
                    print('PASS', serial or 'legacy', label, 'TF + CameraInfo')
                finally:
                    node.destroy_node()
                    os.killpg(process.pid, signal.SIGINT)
                    process.wait(timeout=8)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
