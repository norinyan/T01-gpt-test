"""传感器配置复用统一入口，避免 robot/tf_static/calibration 三套发布逻辑分叉。"""
from pathlib import Path
import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
# 与标定和导航共用身份选择，无 SN 的 x86 使用 calibration.yaml 的 robot_id。
sys.path.insert(0, os.path.dirname(__file__))
from _resources import Resources


def start_joint_feedback(context):
    resources = Resources()
    if not resources.bindings['calibration']['robot_id'].startswith('T01PA002'):
        return []
    return [Node(package='robot_description', executable='joint_feedback_node', output='screen',
                 parameters=[str(resources.parameters('robot/joint_tf.yaml'))])]


def generate_launch_description():
    entry = Path(get_package_share_directory('bringup')) / 'launch/tf_static.launch.py'
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(entry))),
                              OpaqueFunction(function=start_joint_feedback)])
