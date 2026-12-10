import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from pathlib import Path
import sys
# 标定初值与整机共享同一资源选择，不再要求复制一份包内外参。
sys.path.insert(0, str(Path(__file__).parent))
from _resources import Resources


def launch_setup(context, *args, **kwargs):
    share_dir = get_package_share_directory('bringup')
    extrinsic_share = get_package_share_directory('extrinsic_calibration')
    sensor = context.launch_configurations.get('sensor', 'airy')

    if sensor not in ('airy', 'yesense'):
        raise RuntimeError('sensor must be airy or yesense')
    initial_extrinsics = context.launch_configurations.get('initial_extrinsics', '')
    if sensor == 'yesense' and not initial_extrinsics.strip():
        initial_extrinsics = str(Resources().calibration_files()[0])

    li_init_launch = 'li_init_airy_builtin.launch.py' if sensor == 'airy' else 'li_init_yesense_imu_main.launch.py'

    return [
        # 同样通过 SN 校验入口加载标定，不再额外广播一套静态 TF。
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share_dir, 'launch', 'tf_static.launch.py')),
            launch_arguments=({'config_file': initial_extrinsics} if sensor == 'yesense' else {}).items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(extrinsic_share, 'launch', li_init_launch)),
            # 仅外置 IMU 使用人工指定的 imuMain→LiDAR 初值。
            launch_arguments={'initial_extrinsics': initial_extrinsics}.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'sensor',
            default_value='airy',
            description='LiDAR-IMU calibration target: airy or yesense',
        ),
        DeclareLaunchArgument('initial_extrinsics', default_value='', description='默认使用 resource 选中的外参，也可显式指定待验证的初值 YAML'),
        OpaqueFunction(function=launch_setup),
    ])
