#!/usr/bin/env bash
# 把 PCD 转成标准格式（FIELDS x y z intensity，全部 float32，DATA binary）。
# 修图软件（如 CloudCompare）导出的 binary_compressed 或字段顺序不同的 PCD，仿真的 Python 读取脚本读不了，先用它转换。
#
#   bash sim_bringup/tools/pcd_to_standard.sh <输入.pcd> <输出.pcd>
#
# 在宿主机上运行时自动进入 planning-dev 容器；两个文件都必须在本工程目录里。第一次运行时编译到 /tmp。
set -eo pipefail
die() { echo "错误：$*" >&2; exit 1; }
[[ $# -eq 2 ]] || { sed -n '2,8p' "$0"; exit 1; }

PROJECT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
IN=$(realpath -e -- "$1") || die "找不到输入文件：$1"
OUT=$(realpath -m -- "$2")

if [[ ${HFUN_DEV_CONTAINER:-} != 1 ]]; then
  [[ $IN == "$PROJECT/"* && $OUT == "$PROJECT/"* ]] || die "输入和输出都要放在本工程目录里，容器只能看到工程目录"
  [[ $(docker inspect planning-dev --format '{{.State.Running}}' 2>/dev/null) == true ]] || die "planning-dev 容器没有运行"
  WORKSPACE=/home/agx/Hfun_Navi
  exec docker exec planning-dev bash "$WORKSPACE/sim_bringup/tools/pcd_to_standard.sh" "$WORKSPACE/${IN#"$PROJECT/"}" "$WORKSPACE/${OUT#"$PROJECT/"}"
fi

BIN=/tmp/pcd_to_standard
SRC="$PROJECT/sim_bringup/tools/pcd_to_standard.cpp"
if [[ ! -x $BIN || $SRC -nt $BIN ]]; then
  echo "编译 $BIN ..."
  g++ -O2 -o "$BIN" "$SRC" $(pkg-config --cflags --libs pcl_io-1.12)
fi
"$BIN" "$IN" "$OUT"
