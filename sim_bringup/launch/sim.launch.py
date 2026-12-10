"""本地 Gazebo 仿真：真实地图场景 + wheel-akm（运动学模型 + Airy 雷达）+ RViz。

用法（容器内）：
  ros2 launch sim_bringup sim.launch.py
  ros2 launch sim_bringup sim.launch.py initial_x:=-36 initial_y:=1.5 initial_yaw:=0 gui:=false rviz:=true
键盘控制（另开终端）：
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""
import math
import os
from pathlib import Path
from xml.etree import ElementTree

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, OpaqueFunction, ExecuteProcess, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SIM_PROJECT_ROOT = Path(os.environ.get('SIM_PROJECT_ROOT', '/home/agx/Hfun_Navi'))


def tracking_map_bounds(maps_dir):
    """Keep the XY axes fixed to the map extent for the whole run."""
    try:
        metadata = yaml.safe_load((maps_dir / 'map.yaml').read_text())
        x, y = metadata['center']
        dx = metadata['size']['nx'] * metadata['resolution'] / 2
        dy = metadata['size']['ny'] * metadata['resolution'] / 2
        if dx > 0 and dy > 0 and all(math.isfinite(v) for v in (x, y, dx, dy)):
            return [float(x - dx), float(y - dy), float(x + dx), float(y + dy)]
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        pass
    return [-45.0, -8.0, 20.0, 20.0]


def dynamics_model(share, urdf_path, config_path):
    import xacro
    from scipy.spatial.transform import Rotation

    # 模拟轮式姿态：转腰后两轮的轴线沿 base_link 的 +Y，轮子的正转对应正向行驶。
    posture = {'body_up': -0.214, 'body_yaw_Joint': math.pi / 2}
    for side in ('L', 'R'):
        posture.update({f'{side}_hip_pitch_joint': 0.6, f'{side}_knee_pitch_joint': -1.5,
                        f'{side}_ankle_pitch_joint': 0.9})
    model = ElementTree.parse(urdf_path).getroot()
    drive = yaml.safe_load(config_path.read_text())['t01_dynamics']['ros__parameters']
    radius = float(drive['wheel_radius'])
    wheels = [model.find(f"joint[@name='wheel_{side}_Joint']") for side in ('left', 'right')]
    wheel_offsets = [list(map(float, joint.find('origin').get('xyz').split())) for joint in wheels]
    track = math.dist(*wheel_offsets)
    wheel_z = sum(xyz[2] for xyz in wheel_offsets) / 2
    base_height = radius - (wheel_z + posture['body_up'] + sum(
        float(model.find(f"joint[@name='{joint}']/origin").get('xyz').split()[2])
        for joint in ('body_up', 'body_yaw_Joint')))
    expanded = xacro.process_file(str(share / 'urdf/t01_dynamics.urdf.xacro'), mappings={
        'robot_urdf': str(urdf_path), 'controller_config': str(config_path), 'base_height': str(base_height),
    })
    model = ElementTree.fromstring(expanded.toxml())
    for joint in model.findall('joint'):
        kind = joint.get('type')
        if kind not in ('prismatic', 'revolute'):
            continue
        position = posture.get(joint.get('name'), 0.0)
        origin = joint.find('origin')
        axis = [float(value) for value in joint.find('axis').get('xyz').split()]
        rotation = Rotation.from_euler('xyz', [float(value) for value in origin.get('rpy').split()])
        if kind == 'prismatic':
            translation = rotation.apply([value * position for value in axis])
            xyz = [float(value) for value in origin.get('xyz').split()]
            origin.set('xyz', ' '.join(f'{a + b:.12g}' for a, b in zip(xyz, translation)))
        else:
            rotation *= Rotation.from_rotvec([value * position for value in axis])
            origin.set('rpy', ' '.join(f'{value:.12g}' for value in rotation.as_euler('xyz')))
        joint.set('type', 'fixed')
        for tag in ('axis', 'limit', 'dynamics'):
            child = joint.find(tag)
            if child is not None:
                joint.remove(child)

    for side in ('left', 'right'):
        link = model.find(f"link[@name='{side}_wheel_link']")
        inertia = link.find('inertial/inertia')
        rotor = float(drive['reflected_inertia'])
        # 在轮心叠加同轴等效转子，保留可由刚体实现的惯量张量。
        for axis, extra in (('ixx', rotor), ('iyy', rotor / 2), ('izz', rotor / 2)):
            inertia.set(axis, str(float(inertia.get(axis)) + extra))
        collision = link.find('collision')
        collision.find('origin').set('rpy', f'0 {math.pi / 2} 0')  # 圆柱的 Z 轴对准轮轴 X
        geometry = collision.find('geometry')
        geometry.clear()
        ElementTree.SubElement(geometry, 'cylinder', radius=str(radius), length='0.0464')
    return ElementTree.tostring(model, encoding='unicode'), base_height, track


def launch_vehicle(context):
    share = Path(get_package_share_directory('sim_bringup'))
    gazebo_ros = Path(get_package_share_directory('gazebo_ros'))
    robot_type = LaunchConfiguration('robot_type').perform(context)
    pa002 = robot_type == 'T01PA002'
    sim_mode = LaunchConfiguration('sim_mode').perform(context)
    dynamics = sim_mode == 'dynamics'
    if sim_mode in ('response', 'dynamics') and not pa002:
        raise RuntimeError(f'sim_mode:={sim_mode} 仅支持 robot_type:=T01PA002')
    robot_share = Path(get_package_share_directory('robot_description')) if pa002 else share
    config_override = LaunchConfiguration('planning_config_dir').perform(context)
    config_dir = Path(config_override) if config_override else (
        SIM_PROJECT_ROOT / 'src/bringup/config/planning' if pa002 else share / 'config/pa001')
    maps_dir = Path(os.environ.get('SIM_MAPS_DIR', SIM_PROJECT_ROOT / 'resource/simulation/pa001'))
    robot_yaml = str(config_dir / 'robot.yaml')
    ground_pcd = str(maps_dir / 'ground.pcd')
    obstacles_pcd = str(maps_dir / 'obstacles.pcd')
    entity = 't01_pa002' if pa002 else 'wheel_akm'
    urdf_path = robot_share / ('urdf/T01_20261013.urdf' if pa002 else 'urdf/wheel_akm.urdf')
    sim_time = {'use_sim_time': True}
    planning_params = {**sim_time, 'config_dir': str(config_dir), 'maps_dir': str(maps_dir),
                       'robot_type': robot_type, 'base_height_from_tf': pa002}
    vehicle_params = {'robot_config': robot_yaml, 'robot_type': robot_type, 'entity': entity,
                      'ground_pcd': ground_pcd, 'obstacles_pcd': obstacles_pcd}
    pose = {k: ParameterValue(LaunchConfiguration(k), value_type=float)
            for k in ('initial_x', 'initial_y', 'initial_yaw')}
    if dynamics:
        dynamics_config = share / 'config/t01_dynamics.yaml'
        urdf, base_height, track = dynamics_model(share, urdf_path, dynamics_config)
        vehicle = [
            Node(package='sim_bringup', executable='t01_dynamics.py', output='screen',
                 parameters=[str(dynamics_config), vehicle_params, pose, sim_time,
                             {'robot_description': urdf, 'base_height': base_height, 'wheel_track': track}]),
            Node(package='controller_manager', executable='spawner', output='screen',
                 arguments=['joint_state_broadcaster', 't01_wheel_effort',
                            '--controller-manager-timeout', '60', '--activate-as-group']),
        ]
    else:
        urdf = urdf_path.read_text()
        if pa002:
            # Gazebo 的字符串入口需要无编码声明的 XML；源 URDF 保持原样。
            model = ElementTree.parse(urdf_path).getroot()
            urdf = ElementTree.tostring(model, encoding='unicode')
            vehicle_params['joint_names'] = [joint.get('name') for joint in model.findall('joint')
                                             if joint.get('type') != 'fixed']
        kinematic_params = [vehicle_params, pose, sim_time]
        if sim_mode == 'response':
            kinematic_params.insert(0, str(share / 'config/t01_response.yaml'))
        vehicle = [
            Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-entity', entity, '-topic', 'robot_description',
                            '-x', LaunchConfiguration('initial_x'), '-y', LaunchConfiguration('initial_y'), '-z', '0.5']),
            Node(package='sim_bringup', executable='kinematic_vehicle.py', output='screen',
                 parameters=kinematic_params),
        ]
    model_path = ':'.join([str(share / 'models'), str(share.parent), str(robot_share.parent),
                           os.environ.get('GAZEBO_MODEL_PATH', '')])
    world = 'nav_map_dynamics.world' if dynamics else 'nav_map.world'
    replay = LaunchConfiguration('bag_replay')
    replay_script = SIM_PROJECT_ROOT / 'doc/tmp/p4_scene.py'

    def prepare_replay(context):
        if replay.perform(context).lower() != 'true':
            return []
        import importlib.util
        if not replay_script.is_file():
            raise RuntimeError(f'录包观察工具不存在：{replay_script}')
        spec = importlib.util.spec_from_file_location('p4_scene', replay_script)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        initial = module.initial_pose(replay_script.with_name('p4_inputs.sqlite'))
        return [SetLaunchConfiguration(k, str(v)) for k, v in zip(
            ('initial_x', 'initial_y', 'initial_yaw'), initial)]

    synthetic = IfCondition(PythonExpression(["'", replay, "'.lower() != 'true'"]))
    synthetic_obstacles = IfCondition(PythonExpression([
        "'", replay, "'.lower() != 'true' and '", LaunchConfiguration('obstacles'), "'.lower() == 'true'"]))

    return [
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),   # 不访问在线模型库
        OpaqueFunction(function=prepare_replay),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_ros / 'launch/gzserver.launch.py')),
            launch_arguments={'world': str(share / 'worlds' / world), 'verbose': LaunchConfiguration('verbose'),
                              'params_file': str(share / 'config/gazebo_params.yaml')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_ros / 'launch/gzclient.launch.py')),
            condition=IfCondition(LaunchConfiguration('gui'))),

        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': urdf}, sim_time]),
        *vehicle,
        *([] if pa002 else [Node(package='sim_bringup', executable='lidar_merge.py', output='screen',
                                parameters=[sim_time])]),
        Node(package='sim_bringup', executable='map_cloud_publisher.py', output='screen',
             parameters=[{'ground_pcd': ground_pcd, 'obstacles_pcd': obstacles_pcd}, sim_time]),
        Node(package='global_planning', executable='global_node', output='screen',
             parameters=[planning_params], remappings=[('/fusion_odom', '/robot/odom')]),
        Node(package='local_planning', executable='local_node', output='screen',
             parameters=[planning_params, {'require_navigation_mode': False, 'tracking_debug': pa002}],
             remappings=[('/fusion_odom', '/robot/odom')]),
        Node(package='tf2_ros', executable='static_transform_publisher', output='screen',
             arguments=['--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0',
                        '--frame-id', 'world', '--child-frame-id', 'map'], parameters=[sim_time]),
        # 仿真感知：按实车 local_mapping_node 的规则发布 /map_builder/* 障碍物话题（frame world）。
        # 普通模式始终启动；录包模式改用原始配对观测，避免重复发布。
        Node(package='sim_bringup', executable='sim_perception.py', output='screen',
             parameters=[{'ground_pcd': ground_pcd, 'obstacles_pcd': obstacles_pcd,
                          'static_invalid_ratio': ParameterValue(LaunchConfiguration('static_invalid_ratio'), value_type=float),
                          'dynamic_invalid_ratio': ParameterValue(LaunchConfiguration('dynamic_invalid_ratio'), value_type=float)},
                         sim_time], condition=synthetic),
        Node(package='sim_bringup', executable='sim_obstacles.py', output='screen',
             parameters=[{'config': LaunchConfiguration('obstacles_config'), 'robot_config': robot_yaml,
                          'robot_type': robot_type, 'project_root': str(SIM_PROJECT_ROOT)}, sim_time],
             condition=synthetic_obstacles),
        ExecuteProcess(cmd=['python3', str(replay_script), '--ros-args', '-p', 'use_sim_time:=true'],
                       output='screen', condition=IfCondition(replay)),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', str(share / 'rviz/sim.rviz')],
             parameters=[sim_time, {'tracking_plots.map_bounds': tracking_map_bounds(maps_dir)}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('sim_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('robot_type', default_value='T01PA001', choices=['T01PA001', 'T01PA002']),
        DeclareLaunchArgument('sim_mode', default_value='ideal', choices=['ideal', 'response', 'dynamics'],
                              description='车辆仿真：ideal 运动学，response PA002 底盘响应，dynamics PA002 轮力矩'),
        DeclareLaunchArgument('planning_config_dir', default_value='',
                              description='规划配置目录，用于隔离各组测试的 local.yaml'),
        DeclareLaunchArgument('initial_x', default_value='-36.0', description='起始位置 x，m'),
        DeclareLaunchArgument('initial_y', default_value='1.5', description='起始位置 y，m'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0', description='起始朝向，rad（-45° = -0.785）'),
        DeclareLaunchArgument('obstacles', default_value='false',
                              description='是否启动障碍物场景（config/sim_obstacles.yaml）'),
        DeclareLaunchArgument('obstacles_config', default_value=str(share / 'config/sim_obstacles.yaml'),
                              description='障碍物场景文件'),
        DeclareLaunchArgument('static_invalid_ratio', default_value='0.3',
                              description='仿真感知：静态作废帧比例'),
        DeclareLaunchArgument('dynamic_invalid_ratio', default_value='0.1',
                              description='仿真感知：动态作废帧比例'),
        DeclareLaunchArgument('gui', default_value='true', description='是否打开 Gazebo 图形界面'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('bag_replay', default_value='false',
                              description='回放 yanfg_1116_143603 录包片段并自动设置原起点'),
        DeclareLaunchArgument('verbose', default_value='false', description='Gazebo 输出详细日志'),
        OpaqueFunction(function=launch_vehicle),
    ])
