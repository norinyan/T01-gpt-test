"""按 SN 选择阿克曼或差速导航；由 full_robot.launch.py 包含。"""
import os

import sys
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
# 共用代码随 launch 一起安装，不依赖额外 Python 包。
sys.path.insert(0, os.path.dirname(__file__))
from _resources import Resources


def generate_launch_description():
    resources = Resources()
    # 与标定使用同一身份：车端 T01_SN 优先，无 SN 的 x86 使用 calibration.yaml。
    serial = resources.bindings['calibration']['robot_id']
    robot_type, robot = resources.planning_robot()
    # 按完整 SN 从同一运行配置目录选择按键；不在程序中写死机器人的升级状态。
    button_file = resources.parameters('navigation_mode.yaml')
    button_config = yaml.safe_load(button_file.read_text())
    if not isinstance(button_config, dict) or not isinstance(button_config.get('robots'), dict):
        raise ValueError(f'{button_file} 必须配置 default 和 robots 按键映射')
    buttons = button_config['robots'].get(serial, button_config.get('default'))
    if (not isinstance(buttons, dict) or set(buttons) != {'start_button', 'manual_button'} or
            any(type(value) is not int or not 0 <= value < 11 for value in buttons.values()) or
            buttons['start_button'] == buttons['manual_button']):
        raise ValueError(f'{button_file} 的 {serial or "default"} 按键无效：启动键和接管键须为不同的 0~10 整数下标')
    pa002 = robot_type == 'T01PA002'
    # PA002 SDK 原生 Joy 发布在 /joy_stick；PA001/legacy 保留原手柄接口。
    joy_topic = '/joy_stick' if pa002 else '/gamepad_status'
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    common = {
        'use_sim_time': sim_time,
        'config_dir': LaunchConfiguration('config_dir'),
        'maps_dir': LaunchConfiguration('maps_dir'),
        'base_height_from_tf': pa002,
        'robot_type': robot_type,
    }
    local = {
        # 其余局部参数（含 odom_timeout）在 bringup/config/planning/local.yaml。
        'require_navigation_mode': True,
        # C++ 从 planning/wheelmode.yaml 按完整 SN 读取运控适配；独立启动默认关闭。
        'wheelmode_robot_id': serial if pa002 else '',
    }
    if pa002:
        local['tracking_debug'] = ParameterValue(LaunchConfiguration('tracking_debug'), value_type=bool)
    # 三个消费者使用同一融合定位入口，odom_topic 统一覆盖。
    remaps = [
        ('/fusion_odom', LaunchConfiguration('odom_topic')),
        ('/goal_pose', LaunchConfiguration('goal_topic')),
        ('/cmd_vel', LaunchConfiguration('cmd_topic')),
    ]
    # Preserve the deployed AGX DDS workaround for latched maps and mode state.
    dds = '/etc/cyclonedds/cyclonedds-static-param-pub.xml'
    env = {'CYCLONEDDS_URI': 'file://' + dds} if os.path.isfile(dds) else {}
    return LaunchDescription(resources.logs() + [
        LogInfo(msg=f'导航身份：{serial or "legacy"}；型号：{robot_type}；robot.yaml 模型：{robot["model"]}；离地高度来源：' +
                ('base_link → base_footprint TF（必需）' if pa002 else 'planning/robot.yaml（原配置）') +
                '；手柄入口：' + joy_topic +
                f'；启动键：buttons[{buttons["start_button"]}]；接管键：buttons[{buttons["manual_button"]}]'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('tracking_debug', default_value='false'),
        # 首版使用PA002明确的障碍/停稳摘要；其他车型保留原启动行为。
        DeclareLaunchArgument('voice', default_value='true' if pa002 else 'false'),
        DeclareLaunchArgument('config_dir', default_value=str(resources.config_root / 'planning')),
        DeclareLaunchArgument('maps_dir', default_value=str(resources.path('pnc_map'))),
        DeclareLaunchArgument('odom_topic', default_value='/fusion_odom'),
        DeclareLaunchArgument('goal_topic', default_value='/goal_pose'),
        DeclareLaunchArgument('cmd_topic', default_value='/cmd_vel'),
        Node(
            package='bringup', executable='navigation_mode_node', output='screen',
            additional_env=env, parameters=[{'use_sim_time': sim_time, **buttons}],
            remappings=remaps + [('/gamepad_status', joy_topic)]),
        Node(
            package='global_planning', executable='global_node', output='screen',
            additional_env=env, parameters=[common], remappings=remaps),
        Node(
            package='local_planning', executable='local_node', output='screen',
            additional_env=env, parameters=[common, local], remappings=remaps),
        Node(
            package='bringup', executable='navigation_voice_node', name='navigation_voice',
            output='screen', additional_env=env,
            parameters=[str(resources.config_root / 'navigation_voice.yaml'), {'use_sim_time': sim_time}],
            condition=IfCondition(LaunchConfiguration('voice'))),
    ])
