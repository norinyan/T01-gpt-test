"""单独启动左右视觉测距，供已有 YOLOE/定位链路或隔离录包回放使用。"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(__file__))
from _resources import Resources


def generate_launch_description():
    resources = Resources()
    settings = resources.config['module_settings'].get('perception/yoloe.yaml', {}).get(
        'yoloe_segmentation', {}).get('ros__parameters', {})
    # 开发时可显式选择 00003；默认仍使用当前激活的机器人标定，不能硬编码跨机器共用。
    return LaunchDescription([
        DeclareLaunchArgument('calibration_dir', default_value=str(resources.path('calibration'))),
        DeclareLaunchArgument('robot_id', default_value=resources.bindings['calibration']['robot_id']),
        DeclareLaunchArgument('config_file', default_value=str(resources.parameters('perception/visual_obstacles.yaml'))),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='visual_obstacle_ranging', executable='visual_obstacle_ranging_node',
             name='visual_obstacle_ranging', output='screen',
             parameters=[LaunchConfiguration('config_file'), {
                 'calibration_dir': LaunchConfiguration('calibration_dir'),
                 'robot_id': LaunchConfiguration('robot_id'),
                 'rectify_balance': settings.get('rectify_balance', 0.5),
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
             }]),
        Node(package='rviz2', executable='rviz2', name='visual_obstacles_rviz',
             arguments=['-d', os.path.join(get_package_share_directory('bringup'), 'config', 'visual_obstacles.rviz')],
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
