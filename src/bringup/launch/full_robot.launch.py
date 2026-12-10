"""整机全量启动。"""
import os

from ament_index_python.packages import get_package_share_directory
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
# 共用代码随 launch 一起安装，不依赖额外 Python 包。
sys.path.insert(0, os.path.dirname(__file__))
from _resources import Resources, relative


def generate_launch_description():
    resources = Resources()
    robot_type, _ = resources.planning_robot()
    # T01 规划内部速度与底盘接口分开，演练不会向任何旧 /cmd_vel 接收者发送命令。
    command_topic = '/planning/cmd_vel' if robot_type == 'T01PA002' else '/cmd_vel'
    pnc = resources.path('pnc_map')
    # 地面文件名沿用 PNC 原生配置，与地图目录一起切换版本。
    ground_name = resources.config.get('module_settings', {}).get('planning/global.yaml', {}).get('map', {}).get('ground_file', 'ground.pcd')
    share_dir = get_package_share_directory('bringup')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('tracking_debug', default_value='false'),
        # 感知参考地图；须与 cfg_fusion_loc.yaml 中的定位地图保持同一 world 坐标。
        DeclareLaunchArgument('map_file', default_value=str(resources.path('perception_map',
            resources.path('localization_map')))),
        DeclareLaunchArgument('ground_file', default_value=str(pnc / relative(ground_name))),
        # 旧名称保留为安全兼容别名；PA002 的实际控制出口始终只有 ROS /vel_cmd。
        DeclareLaunchArgument('lcm_bridge_dry_run', default_value='false'),
        DeclareLaunchArgument('control_dry_run', default_value=LaunchConfiguration('lcm_bridge_dry_run')),
        # # 首次部署准备
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         os.path.join(share_dir, 'launch', 'bootstrap.launch.py'))),

        # # 包含 time_sync.launch.py
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         os.path.join(share_dir, 'launch', 'time_sync.launch.py'))),

        # 包含 robot.launch.py
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share_dir, 'launch', 'robot.launch.py'))),
        
        # 包含 perception.launch.py
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share_dir, 'launch', 'perception.launch.py')),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items()),

        # fusion_loc 的地图由其 YAML 配置指定；整机只转发统一时钟。
        GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(share_dir, 'launch', 'localization.launch.py')),
                launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items()),
        ]),

        # fusion_loc 只发里程计；由现有参考地图节点按安装外参发布唯一的 world→base TF。
        IncludeLaunchDescription(

            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('perception_3d'),
                                                       'launch','hfun_obstacles.launch.py')),
            launch_arguments={'map_file':LaunchConfiguration('map_file'),'ground_file':LaunchConfiguration('ground_file'),
                              'config_file':str(resources.parameters('perception/obstacles.yaml')),
                              'use_sim_time':LaunchConfiguration('use_sim_time'), 'odometry_topic':'/fusion_odom',
                              'publish_odometry_tf':'true'}.items(),
        ),

        # 包含 navigation.launch.py
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share_dir, 'launch', 'navigation.launch.py')),
            launch_arguments={'cmd_topic': command_topic,
                              'tracking_debug': LaunchConfiguration('tracking_debug')}.items()),

        # 包含 control.launch.py
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share_dir, 'launch', 'control.launch.py')),
            launch_arguments={'cmd_topic': command_topic,
                              'dry_run': LaunchConfiguration('control_dry_run')}.items()),

        # tools 中的共享配置随 bringup 安装，定位和规划共用此窗口。
        Node(
            package='rviz2', executable='rviz2', name='full_robot_rviz',
            arguments=['-d', os.path.join(share_dir, 'config', 'full_robot.rviz')],
            parameters=[{'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
        
    ])

