"""启动四路 YOLOE、楼梯点云筛选和独立的左右视觉测距。"""
import os
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
# 共用代码随 launch 一起安装，不依赖额外 Python 包。
sys.path.insert(0, os.path.dirname(__file__))
from _resources import Resources


def launch_node(context):
    """未显式传入 undistort 时保留 YAML 的值，兼容已有启动命令。"""
    resources = Resources()
    config = 'perception/yoloe.yaml'
    parameters = [str(resources.parameters(config))]
    yoloe = resources.model_parameters('yoloe')
    # 与导航共用语音配置；文件或新增字段缺失时，准备程序兼容并跳过不可用播报。
    yoloe['engine_voice_config'] = str(resources.config_root / 'navigation_voice.yaml')
    # 四路图像/内参来自同一机器人资源；频率仍由 bringup 的 YOLOE 配置指定。
    camera = {}
    for side, name in [('front', 'forwardCamera'), ('back', 'backCamera'),
                       ('left', 'leftCamera'), ('right', 'rightCamera')]:
        camera.update({side + '.' + key: value
                       for key, value in resources.camera_parameters(name).items()})
    calibration_dir = resources.path('calibration')
    robot_id = resources.bindings['calibration']['robot_id']
    cloud_parameters = {'calibration_dir': str(calibration_dir), 'robot_id': robot_id}
    yoloe_settings = resources.config['module_settings'].get(config, {}).get(
        'yoloe_segmentation', {}).get('ros__parameters', {})
    if 'rectify_balance' in yoloe_settings:
        cloud_parameters['rectify_balance'] = yoloe_settings['rectify_balance']
    parameters.extend([yoloe, camera])
    if LaunchConfiguration('undistort').perform(context):
        parameters.append({'undistort': ParameterValue(
            LaunchConfiguration('undistort'), value_type=bool)})
    return resources.logs() + [
        Node(
            package='object_detection',
            executable='yoloe_segmentation_node',
            name='yoloe_segmentation',
            parameters=parameters,
            output='screen',
        ),
        Node(
            package='stairs_detection_3d',
            executable='stairs_cloud_splitter',
            name='stairs_cloud_splitter',
            parameters=[cloud_parameters],
            output='screen',
        ),
        # 沿用当前机器人标定及 YOLOE 的校正像素系，不重复订阅 RGB 或运行模型。
        Node(
            package='visual_obstacle_ranging',
            executable='visual_obstacle_ranging_node',
            name='visual_obstacle_ranging',
            parameters=[str(resources.parameters('perception/visual_obstacles.yaml')), cloud_parameters,
                        {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
            output='screen',
        ),
        # 单独调试感知时可复用既有语音节点；整机仍由 navigation.launch.py 启动，避免重复播报。
        Node(
            package='bringup', executable='navigation_voice_node', name='navigation_voice',
            parameters=[str(resources.config_root / 'navigation_voice.yaml'),
                        {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration('perception_voice')),
            output='screen',
        ),
    ]


def generate_launch_description():
    # 原启动参数继续有效；单独感知的语音开关缺省关闭，不改变整机节点归属。
    return LaunchDescription([
        DeclareLaunchArgument('undistort', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('perception_voice', default_value='false'),
        OpaqueFunction(function=launch_node),
    ])
