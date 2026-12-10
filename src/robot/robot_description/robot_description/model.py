"""一份 YAML 保存关节安装参数；实际运动交给 robot_state_publisher。"""
import hashlib
import math
import os
from pathlib import Path
import re
import warnings
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


LEGACY_CONFIGS = ('extrinsics_body_yaw_pos_1p57.yaml', 'extrinsics_body_yaw_zero.yaml',
                  'extrinsics_body_yaw_neg_1p57.yaml')
# 传感器别名与 bringup 保持熟悉的写法，其余变换直接使用 child frame。
TRANSFORM_ALIASES = {'lidar_link': 'lidar', 'imuMain_link': 'imuMain',
                     'forward_rgb_link': 'forwardCamera', 'back_rgb_link': 'backCamera',
                     'right_rgb_link': 'rightCamera', 'left_rgb_link': 'leftCamera',
                     'd435i_color_optical_frame': 'forwardRGBD', 's11_color_optical_frame': 'S11'}


def robot_serial(value=None):
    """运行时只信本机 T01_SN；导出时也允许显式指定目标 SN，拒绝路径字符。"""
    value = os.environ.get('T01_SN') if value is None else value
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', value):
        raise ValueError('必须设置有效的 T01_SN 机器人识别码，只能包含字母、数字、下划线或连字符')
    return value


def resolve_config(directory, selected=''):
    """未指定文件时必须按本机 SN 选取；没有环境变量的工作站应显式指定文件。"""
    return Path(selected) if selected else Path(directory) / f'extrinsics_{robot_serial()}.yaml'


def vector(values, size=3):
    """拒绝错误维度、布尔值及非有限数，避免向 TF 传入无效安装参数。"""
    if not isinstance(values, (list, tuple)) or len(values) != size:
        raise ValueError(f'安装参数必须是 {size} 维数组')
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
        raise ValueError('安装参数必须是有限数值')
    return [float(v) for v in values]


def rotation_rpy(entry):
    """沿用 bringup 的 quat > matrix > rpy 优先级，统一转为 URDF 固定轴 RPY。"""
    if 'rotation_quat' in entry:
        quaternion = vector(entry['rotation_quat'], 4)
        norm = math.hypot(*quaternion)
        if norm == 0 or not math.isfinite(norm):
            raise ValueError('rotation_quat 必须是可归一化的非零四元数 [x,y,z,w]')
        rotation = Rotation.from_quat([value / norm for value in quaternion])
    elif 'rotation_matrix' in entry:
        matrix = np.array(vector(entry['rotation_matrix'], 9)).reshape(3, 3)
        if (np.max(np.abs(matrix)) > 1.0001
                or not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-4, rtol=0)
                or abs(np.linalg.det(matrix) - 1) > 1e-4):
            raise ValueError('rotation_matrix 必须满足 R^T R=I、det(R)=1')
        rotation = Rotation.from_matrix(matrix)
    elif 'rotation_rpy' in entry:
        return vector(entry['rotation_rpy'])
    else:
        raise ValueError('外参必须提供 rotation_quat、rotation_matrix 或 rotation_rpy')
    # 万向节锁只使欧拉角表示不唯一，SciPy 返回的旋转仍正确，不能误报为标定失败。
    with warnings.catch_warnings():
        warnings.filterwarnings('ignore', message='Gimbal lock detected', category=UserWarning)
        return rotation.as_euler('xyz').tolist()


def read_joints(urdf):
    """验证模型是单根树；父子关系、轴和关节类型继续由 URDF 定义。"""
    root = urdf if isinstance(urdf, ET.Element) else ET.parse(urdf).getroot()
    joints = {j.attrib['name']: j for j in root.findall('joint')}
    links = {link.attrib['name'] for link in root.findall('link')}
    children = [j.find('child').attrib['link'] for j in joints.values()]
    if (len(joints) != len(root.findall('joint')) or len(links) != len(root.findall('link'))
            or len(set(children)) != len(children) or links - set(children) != {'base_link'}):
        raise ValueError('URDF 必须是一棵以 base_link 为根、名称不重复的树')
    connected, pending = {'base_link'}, list(joints.values())
    while pending:
        ready = [j for j in pending if j.find('parent').attrib['link'] in connected]
        if not ready:
            raise ValueError('URDF 存在断链或环')
        for joint in ready:
            child = joint.find('child').attrib['link']
            if child not in links or joint.attrib['type'] not in {'fixed', 'prismatic', 'revolute', 'continuous'}:
                raise ValueError('URDF 包含未知 link 或不支持的关节类型')
            connected.add(child)
            pending.remove(joint)
    if connected != links:
        raise ValueError('URDF 存在未连接的 link')
    return root, joints


class FlowLists(yaml.SafeDumper):
    """位置和 RPY 使用行内数组，方便人工核对米、弧度。"""


FlowLists.add_representer(list, lambda dumper, values: dumper.represent_sequence(
    'tag:yaml.org,2002:seq', values, flow_style=True))


def export(urdf, output, serial=None):
    """导出关节 origin，不保存某一转腰姿态的 base_link 展开矩阵。"""
    serial = robot_serial(serial)
    urdf, output = Path(urdf), Path(output)
    root, joints = read_joints(urdf)
    entries = {}
    for joint in joints.values():
        origin = joint.find('origin')
        attributes = origin.attrib if origin is not None else {}
        child = joint.find('child').attrib['link']
        name = TRANSFORM_ALIASES.get(child, child.replace(' ', '_'))
        entries[name] = {
            'parent_frame': joint.find('parent').attrib['link'],
            'child_frame': child,
            'translation': vector([float(v) for v in attributes.get('xyz', '0 0 0').split()]),
            'rotation_rpy': vector([float(v) for v in attributes.get('rpy', '0 0 0').split()]),
        }
    data = {'schema_version': 2, 'robot_id': serial, 'model': root.attrib['name'],
            'urdf_sha256': hashlib.sha256(urdf.read_bytes()).hexdigest(),
            'length_unit': 'm', 'angle_unit': 'rad',
            'transform_names': list(entries), 'transforms': entries}
    header = (
        '# 机器人识别码必须与本机环境变量 T01_SN 及参数文件名一致，握手通过后才发布 TF。\n'
        '# 参考 bringup/config/sensors/extrinsics.yaml 的 ROS 参数、别名及旋转格式。\n'
        '# 此处由 robot_state_publisher 启动器读取，不能交给静态节点冻结运动关节。\n'
        '# transform_names 选择要应用的安装参数；完整运动链仍由 URDF 定义。\n'
        '# 变换方向：p_parent = R * p_child + translation；单位米、弧度。\n'
        '# 旋转优先级 rotation_quat [x,y,z,w] > rotation_matrix [行优先9维] > rotation_rpy。\n'
        '# 启动时加载进 URDF；fixed 段发 /tf_static，可动段由 /joint_tf 驱动 /tf。\n'
        '# S11 和轮子保留 waist_joint_link 父系，升降、转腰、自转由运动链组合。\n'
        '# optical_frame 为指定名称；数值沿用 CAD，尚未实测光学轴标定。\n')
    output.mkdir(parents=True, exist_ok=True)
    target = output / f'extrinsics_{serial}.yaml'
    # 已有文件可能包含实测标定，重新导出不能静默覆盖。
    with target.open('x') as stream:
        stream.write(header + yaml.dump({'robot_state_publisher': {'ros__parameters': data}},
                                       Dumper=FlowLists, sort_keys=False, allow_unicode=True))
    # 仅移除已知的三份旧导出，保留用户另存的其他文件。
    for name in LEGACY_CONFIGS:
        (output / name).unlink(missing_ok=True)
    print(target)
    return target


def add_t01_footprint(root):
    """PA002 的两轮同时接地：轮心 Z 减 0.095 m，地面系随升降而不随转腰。"""
    by_child = {joint.find('child').get('link'): joint for joint in root.findall('joint')}
    if root.find("link[@name='base_footprint']") is not None:
        raise ValueError('T01PA002 的 base_footprint 由轮心和轮径自动生成，不能手动覆盖')
    waist = by_child['waist_joint_link']
    wheels = [by_child[name] for name in ('left_wheel_link', 'right_wheel_link')]
    # 仅对当前竖直升降、绕 Z 转腰的结构成立；安装轴改变时不能继续发布错误地面。
    angles = vector([float(v) for v in waist.find('origin').get('rpy', '0 0 0').split()])
    axis = vector([float(v) for v in waist.find('axis').get('xyz').split()])
    if (waist.find('parent').get('link') != 'waist_lift_link'
            or waist.get('type') != 'revolute' or not np.allclose(axis, [0, 0, 1], atol=1e-9, rtol=0)
            or not np.allclose(Rotation.from_euler('xyz', angles).apply([0, 0, 1]), [0, 0, 1], atol=1e-9, rtol=0)
            or any(wheel.find('parent').get('link') != 'waist_joint_link' for wheel in wheels)):
        raise ValueError('T01PA002 的轮子/转腰安装链不满足接地高度计算条件')
    wheel_z = [vector([float(v) for v in wheel.find('origin').get('xyz').split()])[2] for wheel in wheels]
    if not math.isclose(*wheel_z, abs_tol=1e-9):
        raise ValueError('两轮轮心高度不一致，不能按同时接地生成 base_footprint')
    waist_z = vector([float(v) for v in waist.find('origin').get('xyz').split()])[2]
    # 挂在转腰之前，复用 body_up 的实时运动；不冻结升降，也不再增加 TF 发布者。
    ET.SubElement(root, 'link', name='base_footprint')
    joint = ET.SubElement(root, 'joint', name='base_footprint_joint', type='fixed')
    ET.SubElement(joint, 'parent', link='waist_lift_link')
    ET.SubElement(joint, 'child', link='base_footprint')
    ET.SubElement(joint, 'origin', xyz=f'0 0 {waist_z + sum(wheel_z) / 2 - 0.095:.17g}', rpy='0 0 0')


def load_model(urdf, extrinsics):
    """SN 握手后应用安装参数；父系和运动链统一由 URDF 定义。"""
    extrinsics = Path(extrinsics)
    urdf = Path(urdf)
    root, joints = read_joints(urdf)
    document = yaml.safe_load(extrinsics.read_text())
    node = document.get('robot_state_publisher') if isinstance(document, dict) else None
    data = node.get('ros__parameters') if isinstance(node, dict) else None
    if (not isinstance(data, dict) or type(data.get('schema_version')) is not int
            or data['schema_version'] != 2):
        raise ValueError('外参必须使用 robot_state_publisher.ros__parameters，schema_version=2')
    # 环境存在时严格匹配本机；环境缺失时，仅允许从已明确选定的文件取得身份。
    serial = robot_serial() if 'T01_SN' in os.environ else robot_serial(data.get('robot_id'))
    if extrinsics.name != f'extrinsics_{serial}.yaml':
        raise ValueError(f'标定握手失败：T01_SN/robot_id={serial} 与参数文件名 {extrinsics.name} 不匹配')
    if data.get('robot_id') != serial:
        raise ValueError(f'标定握手失败：T01_SN={serial} 与文件内 robot_id={data.get("robot_id")} 不匹配')
    if (data.get('model') != root.attrib['name'] or data.get('length_unit') != 'm'
            or data.get('angle_unit') != 'rad'
            or data.get('urdf_sha256') != hashlib.sha256(urdf.read_bytes()).hexdigest()):
        raise ValueError('安装参数与 URDF 型号、版本或单位不匹配；请核对后重新导出')
    entries = data.get('transforms')
    if not isinstance(entries, dict):
        raise ValueError('transforms 必须是按别名组织的外参字典')
    names = data.get('transform_names', list(entries))
    if (not isinstance(names, list) or any(not isinstance(name, str) or not name for name in names)
            or len(set(names)) != len(names) or any(name not in entries for name in names)):
        raise ValueError('transform_names 必须是不重复且在 transforms 中存在的别名列表')
    by_child = {joint.find('child').attrib['link']: joint for joint in joints.values()}
    seen = set()
    for name in names:
        entry = entries[name]
        required = {'parent_frame', 'child_frame', 'translation'}
        if (not isinstance(entry, dict) or not required <= set(entry)
                or set(entry) - required - {'rotation_rpy', 'rotation_quat', 'rotation_matrix'}):
            raise ValueError('外参字段错误：' + name)
        child = entry['child_frame']
        if not isinstance(child, str) or child in seen or child == 'base_link':
            raise ValueError('外参 child_frame 必须是非根 frame 且不能重复：' + name)
        if child not in by_child:
            # Airy 内置 IMU、S11 深度系等无网格 frame，由同一个 RSP 发布，避免第二个静态节点。
            if (not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', child)
                    or not isinstance(entry['parent_frame'], str)
                    or 'calibration_' + child in joints):
                raise ValueError('新增固定 frame 的名称或父系无效：' + name)
            ET.SubElement(root, 'link', name=child)
            joint = ET.SubElement(root, 'joint', name='calibration_' + child, type='fixed')
            ET.SubElement(joint, 'parent', link=entry['parent_frame'])
            ET.SubElement(joint, 'child', link=child)
            by_child[child] = joint
        joint = by_child[child]
        parent = joint.find('parent')
        if entry['parent_frame'] != parent.attrib['link']:
            raise ValueError('外参不能修改 URDF 父系或跨过运动关节：' + name)
        seen.add(child)
        origin = joint.find('origin')
        if origin is None:
            origin = ET.SubElement(joint, 'origin')
        origin.set('xyz', ' '.join(format(v, '.17g') for v in vector(entry['translation'])))
        origin.set('rpy', ' '.join(format(v, '.17g') for v in rotation_rpy(entry)))
    # 只用于 PA002；阿克曼的 static_param_pub 流程、安装外参和原始 URDF 均不改动。
    if serial.startswith('T01PA002'):
        add_t01_footprint(root)
    read_joints(root)  # 新增固定段也必须连接到 base_link，不能产生断链、环或重复名称。
    return ET.tostring(root, encoding='unicode')
