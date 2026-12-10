#!/usr/bin/env bash
# 查看实录 bag 里的动态障碍物轨迹：打印轨迹表，并把轨迹画在我们的地图上（图片放在 bag 目录旁边）。
#
#   bash sim_bringup/tools/bag_tracks.sh bags/<bag目录>
#
# 在宿主机上运行时自动进入 planning-dev 容器执行；bag 必须放在本工程目录里（例如 bags/）。
set -eo pipefail
die() { echo "错误：$*" >&2; exit 1; }
[[ $# -ge 1 ]] || { sed -n '2,6p' "$0"; exit 1; }

PROJECT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
BAG=$(realpath -e -- "$1") || die "找不到 bag 目录：$1"
shift
[[ -f "$BAG/metadata.yaml" ]] || die "$BAG 不是完整的 bag 目录（缺 metadata.yaml）"

if [[ ${HFUN_DEV_CONTAINER:-} != 1 ]]; then
  # 宿主机：换成容器里的路径后进容器执行
  [[ $BAG == "$PROJECT/"* ]] || die "请把 bag 放到本工程目录里（例如 bags/），容器只能看到工程目录"
  [[ $(docker inspect planning-dev --format '{{.State.Running}}' 2>/dev/null) == true ]] || die "planning-dev 容器没有运行"
  FLAGS=(); [[ -t 1 ]] && FLAGS+=(-t)
  WORKSPACE=/home/agx/Hfun_Navi
  exec docker exec "${FLAGS[@]}" -w "$WORKSPACE" planning-dev bash "$WORKSPACE/sim_bringup/tools/bag_tracks.sh" "$WORKSPACE/${BAG#"$PROJECT/"}" "$@"
fi

source "$PROJECT/docker/sim-env.sh"
python3 "$PROJECT/sim_bringup/tools/bag_tracks.py" "$BAG" "$@" 2> >(grep -v "rosbag2_storage\|Glyph" >&2)
