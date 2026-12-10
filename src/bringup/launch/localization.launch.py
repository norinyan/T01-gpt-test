"""通过 fusion_loc 启动融合定位，配置文件作为位置参数传入。"""
import os

from ament_index_python.packages import get_package_share_directory
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
# 共用代码随 launch 一起安装，不依赖额外 Python 包。
sys.path.insert(0, os.path.dirname(__file__))
from _resources import Resources, FusionConfig


def generate_launch_description():
    resources = Resources()
    config = LaunchConfiguration('config')
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    # AGX 先验地图超过共享内存消息池上限；保留原网络配置，沿用感知链路的 UDP 方式。
    transport_env = {'CYCLONEDDS_URI': ','.join(filter(None, [
        os.environ.get('CYCLONEDDS_URI', ''),
        '<CycloneDDS><Domain><SharedMemory><Enable>false</Enable></SharedMemory></Domain></CycloneDDS>']))}

    return LaunchDescription(resources.logs() + [
        DeclareLaunchArgument('config', default_value=os.path.join(
            str(resources.config_root), 'localization', 'cfg_fusion_loc.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        Node(
            package='fusion_loc',
            # 与 fusion_loc 的安装目标保持一致。
            executable='localization_node',
            output='screen',
            arguments=[FusionConfig(config, resources)],  # 普通 YAML 的路径在启动求值时统一解析。
            parameters=[clock],  # 定位与整机、rosbag 使用同一个 ROS 时钟。
            additional_env=transport_env,
            # 保留整机原有点云接口；融合定位位姿仍使用 /fusion_odom。
            remappings=[('/curr_cloud', '/lio/cloud_world'), ('/global_map', '/lio/global_map')],
        ),
    ])
