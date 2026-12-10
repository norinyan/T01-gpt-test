"""从已应用标定的 URDF 碰撞几何计算 PA002 零位外廓，长度单位为米。"""
from pathlib import Path
import struct
from urllib.parse import unquote
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_share_directory

from .model import read_joints, vector


def origin(element):
    """URDF 固定轴 RPY：p_parent = R * p_child + xyz。"""
    attributes = element.attrib if element is not None else {}
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler('xyz', vector([float(v) for v in attributes.get('rpy', '0 0 0').split()])).as_matrix()
    pose[:3, 3] = vector([float(v) for v in attributes.get('xyz', '0 0 0').split()])
    return pose


def body_geometry(description):
    """零关节位下的最高点相对 base_link；接地高度复用模型自动生成的 base_footprint。"""
    root, joints = read_joints(ET.fromstring(description))
    poses, pending = {'base_link': np.eye(4)}, list(joints.values())
    while pending:
        for joint in pending[:]:
            parent = joint.find('parent').get('link')
            if parent in poses:
                poses[joint.find('child').get('link')] = poses[parent] @ origin(joint.find('origin'))
                pending.remove(joint)
    top = -np.inf
    for link in root.findall('link'):
        # 碰撞几何优先；缺失时才使用可视几何，避免重复读取同一组 STL。
        for shape in link.findall('collision') or link.findall('visual'):
            pose = poses[link.get('name')] @ origin(shape.find('origin'))
            geometry = shape.find('geometry')
            if geometry is None or len(geometry) != 1:
                raise ValueError('URDF 外廓缺少唯一 geometry：' + link.get('name'))
            item = geometry[0]
            if item.tag == 'mesh':
                filename = item.get('filename', '')
                if not filename.startswith('package://'):
                    raise ValueError('URDF 外廓 mesh 必须为 package:// 路径：' + filename)
                package, relative = filename[len('package://'):].split('/', 1)
                path = Path(get_package_share_directory(package)) / unquote(relative)
                with path.open('rb') as stream:
                    header = stream.read(84)
                    count = struct.unpack_from('<I', header, 80)[0] if len(header) == 84 else 0
                    # shortcut: 当前 CAD 均为二进制 STL；更换为其他网格格式时需扩展读取器。
                    if count == 0 or path.stat().st_size != 84 + count * 50:
                        raise ValueError('URDF 外廓需要有效的二进制 STL：' + str(path))
                    dtype = np.dtype({'names': ['vertices'], 'formats': [('<f4', (3, 3))], 'offsets': [12], 'itemsize': 50})
                    vertices = np.fromfile(stream, dtype=dtype, count=count)['vertices'].reshape(-1, 3).astype(float)
                scale = np.array(vector([float(v) for v in item.get('scale', '1 1 1').split()]))
                if np.any(scale <= 0) or not np.isfinite(vertices).all():
                    raise ValueError('URDF mesh 比例或顶点无效：' + str(path))
                maximum = np.max((vertices * scale) @ pose[2, :3])
            elif item.tag == 'box':
                size = np.array(vector([float(v) for v in item.get('size', '').split()]))
                if np.any(size <= 0):
                    raise ValueError('URDF box 尺寸必须为正数')
                maximum = np.abs(pose[2, :3]) @ size / 2
            elif item.tag in ('sphere', 'cylinder'):
                radius = float(item.get('radius', 'nan'))
                length = float(item.get('length', 'nan')) if item.tag == 'cylinder' else radius
                if not np.isfinite([radius, length]).all() or min(radius, length) <= 0:
                    raise ValueError('URDF 球/圆柱尺寸必须为有限正数')
                maximum = radius if item.tag == 'sphere' else radius * np.linalg.norm(pose[2, :2]) + length * abs(pose[2, 2]) / 2
            else:
                raise ValueError('不支持的 URDF 外廓几何：' + item.tag)
            top = max(top, float(maximum + pose[2, 3]))
    if 'base_footprint' not in poses:
        raise ValueError('URDF 外廓缺少轮子接地生成的 base_footprint')
    base = -float(poses['base_footprint'][2, 3])
    if not np.isfinite([top, base]).all() or min(top, base) <= 0:
        raise ValueError('URDF 车顶/离地高度必须为有限正数')
    return {'top_from_base': top, 'base_height': base, 'height': top + base}
