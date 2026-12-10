"""按 robot.yaml 当前型号选择 T01 ROS 速度契约或原阿克曼 LCM 桥。"""
import os
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(__file__))
from _resources import Resources


def start_control(context):
    resources = Resources()
    robot_type, robot = resources.planning_robot()
    dry_run = ParameterValue(LaunchConfiguration('dry_run'), value_type=bool)
    command_topic = LaunchConfiguration('cmd_topic')
    if robot_type == 'T01PA002':
        # 上限复用同一车型参数；不在速度桥配置中再维护一套车辆能力。
        return [Node(package='bringup', executable='t01_velocity_bridge.py', output='screen',
            parameters=[str(resources.parameters('control/t01_velocity.yaml')), {
                'input_topic': command_topic, 'dry_run': dry_run,
                'max_linear_speed': float(robot['limits']['max_speed']),
                'max_angular_speed': float(robot['limits']['max_yaw_rate']),
            }])]
    return [Node(package='bringup', executable='ros2_to_lcm.py', name='ros2_lcm_bridge', output='screen',
                 parameters=[{'cmd_vel_topic': command_topic, 'dry_run': dry_run}])]


def generate_launch_description():
    return LaunchDescription([
        # 单独启动默认只演练；整机入口显式传入已有的演练开关。
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('cmd_topic', default_value='/cmd_vel'),
        OpaqueFunction(function=start_control),
    ])
