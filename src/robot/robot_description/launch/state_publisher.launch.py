"""读取唯一安装参数，发布静态 TF 及由 joint_tf 驱动的动态 TF。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from robot_description.model import load_model


def start_publisher(context):
    # 生产与仿真均先核对环境、文件名、内容的 SN；禁止回退到其他机器人的参数。
    path = LaunchConfiguration('extrinsics').perform(context)
    description = load_model(LaunchConfiguration('model').perform(context),
                             path)
    return [LogInfo(msg=f'标定身份握手通过，参数={path}'),
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 name='robot_state_publisher', output='screen',
                 # RSP 的原生订阅名固定为 joint_states，统一重映射到标准关节反馈入口。
                 remappings=[('joint_states', '/joint_tf')],
                 parameters=[{'robot_description': ParameterValue(description, value_type=str),
                              'publish_frequency': 50.0}])]


def generate_launch_description():
    package = Path(get_package_share_directory('robot_description'))
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value=str(package / 'urdf/T01_20261013.urdf')),
        DeclareLaunchArgument('extrinsics', description='bringup 中的具名外参文件；完整发布请使用 static_param_pub 启动入口'),
        OpaqueFunction(function=start_publisher),
    ])
