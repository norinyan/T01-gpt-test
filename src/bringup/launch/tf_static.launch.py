"""机器人按 SN 选择标定；x86 从配置选文件，内外参通过同一身份握手。"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
# 共用代码随 launch 一起安装，不依赖额外 Python 包。
sys.path.insert(0, os.path.dirname(__file__))
from _resources import Resources


def start_sensors(context):
    resources = Resources()
    # SN 决定参数文件，YAML 作用域决定静态底盘/RSP，不能用 SN 前缀猜机器人型号。
    selected, intrinsics = resources.calibration_files(LaunchConfiguration('config_file').perform(context),
        LaunchConfiguration('intrinsics_file').perform(context))
    publisher = Path(get_package_share_directory('static_param_pub')) / 'launch/publish_extrinsics.launch.py'
    return resources.logs() + [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(publisher)), launch_arguments={
        'config_file': str(selected),
        'intrinsics_file': intrinsics,
    }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value='', description='默认从 resource 选取：机器人按 SN，x86 按 sensors/calibration.yaml'),
        DeclareLaunchArgument('intrinsics_file', default_value='auto', description='auto 按外参身份选择同目录内参；可指定文件或留空仅发 TF'),
        OpaqueFunction(function=start_sensors),
    ])
