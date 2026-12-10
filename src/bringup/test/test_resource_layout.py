"""生产接口配置唯一；固定算法示例、工具配置与 RViz 保留原模块。"""
from pathlib import Path
import unittest

from ament_index_python.packages import get_package_prefix, PackageNotFoundError

WORKSPACE = Path(__file__).resolve().parents[3]
LEGACY = {
    'global_planning': ('config', 'maps'), 'object_detection': ('config', 'model'),
    'perception_3d': ('config/hfun_airy.yaml', 'config/perception_3d_ros.yaml',
                      'config/speed_limit_layer.yaml', 'config/no_entry_layer.yaml'),
    'terrain_perception': ('config',), 'fusion_loc': ('config/cfg_fusion_loc.yaml',),
    'super_lio': ('config',)}


class ResourceLayoutTest(unittest.TestCase):
    def test_business_source_has_no_model_map_data_or_duplicate_runtime_config(self):
        # 固定参数可以留在模块；地图/模型数据统一归 resource。
        for module in ('planning', 'perception', 'mapping', 'localization', 'state_estimation'):
            for path in (WORKSPACE/'src'/module).rglob('*'):
                if any(part in ('.git', 'third_party', 'thirdparty', '3rdparty') for part in path.parts):
                    continue
                if path.is_file():
                    self.assertNotIn(path.suffix, ('.pcd', '.onnx', '.engine', '.pt', '.torchscript'), str(path))
        for retired in ('planning/config', 'perception/stairs_detection',
                        'perception/object_detection/config',
                        'perception/perception_3d/config/hfun_airy.yaml',
                        'localization/fusion_localization/config/cfg_fusion_loc.yaml'):
            self.assertFalse((WORKSPACE/'src'/retired).exists(), retired)
        # 明确保留固定模板和工具配置，防止再次不加区分地搬走整个 config。
        for retained in ('perception/perception_3d/config/depth_camera_demo/multi_depth_camera_3d_ros.yaml',
                         'perception/perception_3d/rviz/hfun_obstacles.rviz',
                         'mapping/global_mapping/config/config.yaml',
                         'localization/fused_localization/config/ekf_wheel_only.yaml',
                         'calibration/camera_calibration/config/calibration.yaml',
                         'drivers/livox_ros_driver2/config/MID360_config.json'):
            self.assertTrue((WORKSPACE/'src'/retained).is_file(), retained)

    def test_incremental_install_does_not_retain_retired_assets(self):
        for package, folders in LEGACY.items():
            try:
                share = Path(get_package_prefix(package))/'share'/package
            except PackageNotFoundError:
                continue  # 独立检出 bringup 时不要求安装全部可选工具。
            for folder in folders:
                self.assertFalse((share/folder).exists(), str(share/folder))
        share = Path(get_package_prefix('bringup'))/'share/bringup/config'
        for path in ('planning/global.yaml', 'localization/cfg_fusion_loc.yaml',
                     'perception/terrain_perception/terrain.yaml'):
            self.assertTrue((share/path).is_file(), str(share/path))


if __name__ == '__main__':
    unittest.main()
