"""launch 共用的配置解析；无版本手工数据可用，已知版本不一致只告警。"""
import copy
import json
import os
from pathlib import Path, PurePosixPath
import re
import tempfile

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import LogInfo
from launch.substitution import Substitution

# 路径直接使用模块原有字段；版本信息仅在已知时附加在同一节中。
RESOURCE_FIELDS = {
    'localization_map': ('localization/cfg_fusion_loc.yaml', ('map_engine',), 'map_path', 'map'),
    'scan_context': ('localization/cfg_fusion_loc.yaml', ('map_engine',), 'scan_contexts_dir_path', 'scan_context'),
    'visual_map': ('localization/cfg_fusion_loc.yaml', ('map_engine',), 'visual_map_path', 'visual_map'),
    'pnc_map': ('planning/global.yaml', ('map',), 'directory', 'map'),
    'yoloe': ('perception/yoloe.yaml', ('yoloe_segmentation', 'ros__parameters'), 'model', 'model'),
    'perception_map': ('perception/obstacles.yaml', ('perception_3d', 'ros__parameters'), 'map_file', 'map'),
}
MODULE_CONFIGS = ('sensors/calibration.yaml', *dict.fromkeys(value[0] for value in RESOURCE_FIELDS.values()))


def module_config(key):
    if key != 'calibration' and key not in RESOURCE_FIELDS:
        raise ValueError('没有该资源的模块配置入口：' + str(key))
    return MODULE_CONFIGS[0] if key == 'calibration' else RESOURCE_FIELDS[key][0]


def section(document, keys):
    """读写原生参数节，结构错误时明确报错，避免覆盖开发者的配置。"""
    for key in keys:
        document = document.setdefault(key, {})
        if not isinstance(document, dict):
            raise ValueError(key + ' 必须是 YAML 映射')
    return document


def prune_section(document, keys):
    # 去掉提取路径后留下的空壳，使事务比较与实际配置往返一致。
    for length in range(len(keys), 0, -1):
        parent = section(document, keys[:length-1])
        if parent.get(keys[length-1]) == {}:
            parent.pop(keys[length-1])


def resource_info(resource_root, key, path):
    """版本只取资源自己的描述文件；旧配置里的版本字段仅作无描述文件时的兼容。"""
    base = Path(resource_root)
    parts = relative(path).parts
    directory = base / relative(path)
    depth = 2 if parts[0] in ('models', 'calibration') else 1
    if parts[0] in ('locmaps','pncmaps','scan_context','visualmaps','models','calibration') and len(parts) >= depth:
        group = base.joinpath(*parts[:depth])
        if (group / 'resource.json').is_file():
            directory = group  # 活动模块的描述优先于数据子目录中的其他描述文件。
    while directory != base:
        marker = directory / 'resource.json'
        if marker.is_file():
            info = json.loads(marker.read_text())
            expected = 'model' if key == 'yoloe' else 'localization_map' if key == 'perception_map' else key
            allowed = ('localization_map', 'pnc_map') if key == 'perception_map' else (expected,)
            if not isinstance(info, dict) or info.get('kind') not in allowed:
                raise ValueError(str(marker) + ' 的资源用途不匹配')
            if expected == 'model' and info.get('name') != key:
                raise ValueError(str(marker) + ' 的模型用途不匹配')
            if not isinstance(info.get('version', ''), str):
                raise ValueError(str(marker) + ' 的 version 必须是字符串，可留空')
            return info
        directory = directory.parent
    return None


def binding_metadata(resource_root, key, binding):
    info = resource_info(resource_root, key, binding['path'])
    if info is not None:
        for field, source in (('version', 'version'), ('name', 'name'), ('resource_id', 'id')):
            binding.pop(field, None)
            if info.get(source) not in (None, ''):
                binding[field] = info[source]
    return binding


def calibration_binding(document, resource_root):
    """T01_SN 优先，其次 robot_id；新目录不含版本，旧目录仍可读取和回退。"""
    configured = document.pop('robot_id', '')
    serial = os.environ['T01_SN'] if 'T01_SN' in os.environ else configured
    if serial is None and 'T01_SN' not in os.environ:
        serial = ''
    if not isinstance(serial, str) or (serial or 'T01_SN' in os.environ) and not re.fullmatch('[A-Za-z0-9_-]{1,64}', serial):
        raise ValueError('T01_SN/robot_id 已设置但为空或格式无效')
    version = document.pop('version', '')
    if version is None:
        version = ''
    if not isinstance(version, str) or version and not re.fullmatch('[A-Za-z0-9][A-Za-z0-9_.-]{0,95}', version):
        raise ValueError('标定 version 必须是有效版本名，省略时读取 manual')
    path = 'calibration/' + (serial or 'legacy')
    suffix = '_' + serial if serial else ''
    # 兼容升级前已部署的数据；新资源始终使用 calibration/<robot_id>/。
    if not (resource_root / path / 'resource.json').is_file() and not (resource_root / path / ('extrinsics'+suffix+'.yaml')).is_file():
        old = path + '/' + (version or 'manual')
        if (resource_root / old).is_dir():
            path = old
    binding = {'path': path, 'robot_id': serial}
    if version:
        binding['version'] = version
    info = resource_info(resource_root, 'calibration', path)
    if info is not None and info.get('sn', '') != serial:
        raise ValueError('标定 resource.json 的 SN 与 robot_id 不一致')
    return binding_metadata(resource_root, 'calibration', binding)


def read_config(config_root, resource_root):
    """汇总同一套原生配置供事务与 launch 使用，不生成另一套配置文件。"""
    config = {'resources': {}, 'module_settings': {}}
    for name in MODULE_CONFIGS:
        file = config_root / name
        document = (yaml.safe_load(file.read_text()) or {}) if file.exists() else {}
        if not isinstance(document, dict):
            raise ValueError(name + ' 必须是 YAML 映射')
        if name == MODULE_CONFIGS[0]:
            config['resources']['calibration'] = calibration_binding(document, resource_root)
        for key, (filename, keys, field, prefix) in RESOURCE_FIELDS.items():
            if filename != name:
                continue
            values = section(document, keys)
            if values.get(field):
                path = values.pop(field)
                relative(path)
                binding = {'path': path}
                for attribute in ('version', 'resource_id', 'name'):
                    if prefix + '_' + attribute in values:
                        value = values.pop(prefix + '_' + attribute)
                        if value not in (None, ''):
                            binding[attribute] = value
                if binding.get('version') is not None and not isinstance(binding['version'], str):
                    raise ValueError(key + ' 的 version 必须是字符串')
                config['resources'][key] = binding_metadata(resource_root, key, binding)
            prune_section(document, keys)
        if document:
            config['module_settings'][name] = document
    return config


def relative(value):
    if not isinstance(value, str):
        raise ValueError('资源文件路径必须是字符串')
    path = PurePosixPath(value)
    if not isinstance(value, str) or '\\' in value or path.is_absolute() or '..' in path.parts or not path.parts:
        raise ValueError('资源文件路径必须是目录内的相对路径')
    return path



def default_config_root():
    """显式目录优先，正式运行副本其次；未部署时读取 bringup 包内配置。"""
    if os.environ.get('HFUN_CONFIG_ROOT'):
        return Path(os.environ['HFUN_CONFIG_ROOT']).expanduser().resolve()
    prefix = Path(get_package_prefix('bringup'))
    runtime = Path(os.environ['HFUN_RUNTIME_ROOT']) if os.environ.get('HFUN_RUNTIME_ROOT') else (
        prefix.parent.parent if prefix.parent.name == 'install' else prefix.parent)
    active = runtime / 'config'
    if any((active / relative).is_file() for relative in MODULE_CONFIGS):
        return active
    # Docker 的编译产物位于外部目录，开发时仍直接读取工作区中的源码配置。
    workspace = os.environ.get('WORKSPACE')
    # 原生源码工作区可从 install 或 .release/install 回溯，不依赖 Docker 的 WORKSPACE。
    if not workspace and prefix.parent.name == 'install':
        native = prefix.parent.parent
        if native.name == '.release':
            native = native.parent
        if (native / 'src/bringup/config' / MODULE_CONFIGS[0]).is_file():
            workspace = str(native)
    source = Path(workspace) / 'src/bringup/config' if workspace else Path(__file__).resolve().parents[1] / 'config'
    if source.parent.parent.name == 'src' and (source / MODULE_CONFIGS[0]).is_file():
        return source
    return Path(get_package_share_directory('bringup')) / 'config'


def default_resource_root(config_root):
    """x86 使用工作区，ARM 使用部署根目录；资源相对路径保持相同。"""
    if os.environ.get('HFUN_RUNTIME_ROOT'):
        return Path(os.environ['HFUN_RUNTIME_ROOT']).expanduser() / 'resource'
    if config_root.parent.name == 'bringup' and config_root.parent.parent.name == 'src':
        return config_root.parents[2] / 'resource'
    if config_root.parent.name == 'bringup' and config_root.parent.parent.name == 'share':
        prefix = config_root.parents[2]
        runtime = prefix.parent.parent if prefix.parent.name == 'install' else prefix.parent
        return runtime / 'resource'
    return config_root.parent / 'resource'


class Resources:
    def __init__(self, config_root=None):
        self.config_root = Path(config_root or default_config_root()).expanduser().resolve()
        self.root = default_resource_root(self.config_root).resolve()
        self.config = read_config(self.config_root, self.root)
        self.bindings = self.config['resources']

    def path(self, key, default=None, required=True):
        binding = self.bindings.get(key)
        if binding is None:
            if default is None and required:
                raise ValueError('缺少资源配置：' + key + '；请在 bringup/config 的对应模块中选择 resource 文件')
            return Path(default) if default is not None else None
        if not isinstance(binding, dict) or not isinstance(binding.get('path'), str) or not binding['path'].strip():
            raise ValueError(key + ' 必须配置非空 path')
        path = Path(binding['path']).expanduser()
        if path.is_absolute() or '..' in path.parts:
            raise ValueError(key + ' 必须填写 resource 内的相对路径')
        path = (self.root / path).resolve()
        if required and not path.exists():
            raise FileNotFoundError(key + ' 资源不存在：' + str(path))
        return path

    def version(self, key):
        binding = self.bindings[key]
        version = binding.get('version') or None
        if version is not None and not isinstance(version, str):
            raise ValueError(key + ' 的 version 必须是字符串或留空')
        return version

    def warnings(self):
        # 不比较未知版本；它不能被误报成“与其他版本相同”。
        known = {key: self.version(key) for key in ('localization_map', 'pnc_map', 'scan_context', 'visual_map')
                 if key in self.bindings and self.version(key)}
        return ['地图资源版本不一致（仍允许运行）：' + ', '.join(k + '=' + v for k, v in known.items())] \
            if len(set(known.values())) > 1 else []

    def logs(self):
        result = [LogInfo(msg='[resource] ' + key + ': ' + str(self.path(key, required=False)) +
                          '；版本=' + (self.version(key) or '未知（手动资源允许使用）')) for key in self.bindings]
        # LogInfo 的消息保留 WARN 标记，ROS launch 日志和 Docker 日志都可直接检索。
        return result + [LogInfo(msg='[resource][WARN] ' + warning) for warning in self.warnings()]

    def parameters(self, relative):
        path = self.config_root / relative
        if not path.is_file():
            raise FileNotFoundError('模块配置不存在：' + str(path))
        return path

    def planning_robot(self):
        """返回机器人型号及其完整参数；有 SN 则自动识别，无 SN 则使用 robot_type。"""
        path = self.parameters('planning/robot.yaml')
        document = yaml.safe_load(path.read_text())
        if not isinstance(document, dict):
            raise ValueError(f'机器人配置 {path} 必须是 YAML 映射；请按 bringup/config/planning/robot.yaml 模板修正。')
        profiles = document.get('robots')
        # Web 保留车端已有配置；旧版顶层 model/geometry 不能误报成 SN 未知。
        if not isinstance(profiles, dict) or not profiles or any(not isinstance(k, str) or not k for k in profiles):
            raise ValueError(f'机器人配置格式过旧或无效：{path} 缺少有效的 robots 型号参数。'
                             '请先备份此文件，再按安装包 bringup/share/bringup/config/planning/robot.yaml 模板，'
                             '更新为 robot_type + robots 下两套完整参数；更新 install 不会覆盖已有运行配置。')
        robot_type = document.get('robot_type')
        if 'T01_SN' in os.environ:
            # 标定绑定已校验 SN 非空；拒绝未知或歧义型号，不能默默套用另一套参数。
            serial = self.bindings['calibration']['robot_id']
            matching = [name for name in profiles if serial.startswith(name)]
            if not matching:
                raise ValueError(f'尚未配置机器人 {serial} 的型号：{path}；已有型号：{", ".join(profiles)}。'
                                 '请在此文件的 robots 中补齐对应机器人型号的完整参数。')
            if len(matching) > 1:
                raise ValueError(f'机器人 {serial} 在 {path} 匹配到多个型号：{", ".join(matching)}。'
                                 '请修正这些型号名称，使该 SN 只匹配一个型号。')
            robot_type = matching[0]
        if not isinstance(robot_type, str) or robot_type not in profiles:
            raise ValueError(f'{path} 的 robot_type={robot_type!r} 无效；请选择：{", ".join(profiles)}。')
        if not isinstance(profiles[robot_type], dict):
            raise ValueError('robot.yaml 的机器人参数必须是映射：' + robot_type)
        return robot_type, copy.deepcopy(profiles[robot_type])

    def calibration_files(self, extrinsics='', intrinsics='auto'):
        """所有标定入口共用配置选择；SN 及 YAML 内容仍由发布节点交叉验证。"""
        # 文件名及内参配对由身份唯一确定，不让用户配置派生选项。
        binding = self.bindings['calibration']
        suffix = '_' + binding['robot_id'] if binding['robot_id'] else ''
        selected = Path(extrinsics).expanduser() if extrinsics else self.path('calibration') / ('extrinsics' + suffix + '.yaml')
        return selected, intrinsics

    def robot_body_geometry(self):
        """与 PA002 的 RSP 使用相同 URDF 和具名标定；不另存一份手填车高。"""
        from ament_index_python.packages import get_package_share_directory
        from robot_description.model import load_model
        from robot_description.geometry import body_geometry
        package = Path(get_package_share_directory('robot_description'))
        extrinsics, _ = self.calibration_files()
        return body_geometry(load_model(package / 'urdf/T01_20261013.urdf', extrinsics))

    def calibration_parameters(self, role):
        """算法与发布器使用同一身份的资源文件，独立启动模块也不能绕过 SN 校验。"""
        serial = self.bindings['calibration']['robot_id']
        suffix = '_' + serial if serial else ''
        path = self.path('calibration') / (role + suffix + '.yaml')
        document = yaml.safe_load(path.read_text())
        if not isinstance(document, dict):
            raise ValueError(str(path) + ' 必须是 ROS 标定参数映射')
        scope = 'robot_state_publisher' if role == 'extrinsics' and 'robot_state_publisher' in document else 'static_param_pub'
        parameters = document.get(scope, {}).get('ros__parameters')
        if not isinstance(parameters, dict):
            raise ValueError(str(path) + ' 缺少 ' + scope + '.ros__parameters')
        if parameters.get('robot_id', '') != serial:
            raise ValueError(str(path) + ' 的 robot_id 与 T01_SN/标定配置不一致')
        return parameters

    def calibration_transform(self, parent, child):
        """组合或反转 YAML 的固定安装链：p_parent = T_parent_child * p_child。"""
        import numpy as np
        from scipy.spatial.transform import Rotation
        from robot_description.model import rotation_rpy, vector
        parameters = self.calibration_parameters('extrinsics')
        edges = {}
        for name in parameters['transform_names']:
            entry = parameters['transforms'][name]
            frame, ancestor = entry['child_frame'], entry['parent_frame']
            if (not isinstance(frame, str) or not isinstance(ancestor, str)
                    or not frame or not ancestor or frame == ancestor or frame in edges):
                raise ValueError('标定父子坐标系为空、重复或自连接：' + name)
            matrix = np.eye(4)
            matrix[:3, :3] = Rotation.from_euler('xyz', rotation_rpy(entry)).as_matrix()
            matrix[:3, 3] = vector(entry['translation'])
            edges[frame] = ancestor, matrix

        def to_root(frame):
            matrix, seen = np.eye(4), set()
            while frame in edges:
                if frame in seen:
                    raise ValueError('标定坐标系存在环：' + frame)
                seen.add(frame)
                frame, mounting = edges[frame]
                matrix = mounting @ matrix
            return frame, matrix

        parent_root, root_parent = to_root(parent)
        child_root, root_child = to_root(child)
        if parent_root != child_root:
            raise ValueError('标定未连接 ' + parent + ' 与 ' + child)
        return np.linalg.inv(root_parent) @ root_child

    def camera_parameters(self, camera_name='forwardCamera'):
        """按相机键读取当前机器人内参；定位调用仍默认选择前向相机。"""
        parameters = self.calibration_parameters('intrinsics')
        if camera_name not in parameters['camera_names']:
            raise ValueError('resource 内参缺少 ' + camera_name)
        camera = parameters['intrinsics'][camera_name]
        result = {key: camera[key] for key in ('image_topic', 'camera_info_topic')}
        if any(not isinstance(topic, str) or not topic.startswith('/') for topic in result.values()):
            raise ValueError('resource 内参的 ' + camera_name + ' 话题必须以 / 开头')
        return result

    def model_parameters(self, key):
        """外部 ONNX 使用现有车端 engine 准备流程，类别/尺寸取同版本旁车文件。"""
        path = self.path(key)
        if path.suffix != '.onnx':
            return {'model': str(path),
                    'backend': 'pytorch' if path.suffix == '.torchscript' else 'tensorrt'}
        metadata = json.loads(path.with_suffix('.onnx.json').read_text())
        size = metadata.get('imgsz')
        if not isinstance(size, list) or len(size) != 2 or size[0] != size[1] or not isinstance(size[0], int) or size[0] <= 0:
            raise ValueError('模型 ONNX 旁车文件必须提供正方形 imgsz')
        result = {'model': str(path.with_suffix('.engine')), 'imgsz': size[0]}
        names = metadata['names']
        if isinstance(names, dict):
            names = [names[str(i)] for i in range(len(names))]
        if not isinstance(names, list) or not names or not all(isinstance(name, str) and name for name in names):
            raise ValueError('模型 ONNX 旁车文件类别无效')
        joint = len(names) == 27 and names[0] == 'stairs' and names[-1] == 'stairs_visual'
        # 视觉楼梯是内部通道；ROS 输出与连续帧确认使用公共 stairs 类别。
        result.update(backend='tensorrt', classes=names[:-1] if joint else names)
        return result

    def fusion_config(self, source):
        """定位使用普通 YAML；只生成临时运行副本，不改写开发者的配置文件。"""
        source = Path(source)
        config = copy.deepcopy(yaml.safe_load(source.read_text()))
        engine = config.setdefault('map_engine', {})
        for key, field in [('localization_map', 'map_path'), ('scan_context', 'scan_contexts_dir_path'),
                           ('visual_map', 'visual_map_path')]:
            if engine.get(field):
                # 只解析本次传入配置中的原生路径，不能被另一份配置覆盖。
                relative_path = relative(engine[field])
                # 固定本次启动的完整快照，部署切换后运行中的节点继续读取原地图/扫描上下文。
                path = (self.root / relative_path).resolve()
                if not path.exists():
                    raise FileNotFoundError(key + ' 资源不存在：' + str(path))
                engine[field] = str(path)
        # 直接启动定位也从同一标定生成初值；旧配置里的重复矩阵不能覆盖 resource。
        wrapper = config.setdefault('wrapper', {})
        wrapper['T_imu_lidar'] = self.calibration_transform('imuMain_link', 'lidar_link').reshape(-1).tolist()
        wrapper['image_topic'] = self.camera_parameters()['image_topic']
        # 按内容命名，多个 launch 复用同一副本且不会覆盖不同资源的配置。
        import hashlib
        data = yaml.safe_dump(config, allow_unicode=True, sort_keys=False)
        directory = Path(tempfile.gettempdir()) / ('hfun-runtime-config-' + str(os.getuid()))
        directory.mkdir(mode=0o700, exist_ok=True)
        path = directory / (hashlib.sha256(data.encode()).hexdigest() + '.yaml')
        if not path.exists():
            with tempfile.NamedTemporaryFile(mode='w', dir=directory, delete=False) as stream:
                stream.write(data)
                temporary = Path(stream.name)
            os.replace(temporary, path)
        return str(path)


class FusionConfig(Substitution):
    """保留已有 config:= 覆盖入口，求值时再填入资源配置的路径。"""
    def __init__(self, source, resources):
        super().__init__()
        self.source, self.resources = source, resources

    def perform(self, context):
        return self.resources.fusion_config(self.source.perform(context))
