#!/usr/bin/env python3
"""从 T01 URDF 导出一份保留关节链的安装参数。"""
import argparse
from pathlib import Path
import sys

# 源码目录可直接运行；安装后由 ament 的 Python 环境找到同一模块。
source_package = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(source_package))
from robot_description.model import export


def main():
    package = source_package
    if not (package / 'urdf').is_dir():
        from ament_index_python.packages import get_package_share_directory
        package = Path(get_package_share_directory('robot_description'))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, default=package / 'urdf/T01_20261013.urdf')
    # 标定参数归属 bringup，显式要求输出目录，防止重新生成到模型包里。
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--robot-id', help='目标机器人 SN；默认读取 T01_SN。已有标定文件不会覆盖')
    args = parser.parse_args()
    export(args.urdf, args.output, args.robot_id)


if __name__ == '__main__':
    main()
