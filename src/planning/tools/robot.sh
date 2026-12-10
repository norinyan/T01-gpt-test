#!/usr/bin/env bash
# 实车测试脚本：在实车 ROS 工作空间根目录执行（即平时 .release/ 所在的目录）。
#
#   bash <planning 仓库>/tools/robot.sh setup     第一次：记录三个仓库原分支，切到 Yanfg-planning，编译到 .yanfg/
#   bash <planning 仓库>/tools/robot.sh update    之后每次：三个仓库 pull，重新编译到 .yanfg/
#   bash <planning 仓库>/tools/robot.sh dry-run   启动整机，底盘桥只打印不下发（第一次先用它看输出）
#   bash <planning 仓库>/tools/robot.sh run       启动整机（实际测试）
#   bash <planning 仓库>/tools/robot.sh record    另开终端录包（Ctrl+C 结束）
#   bash <planning 仓库>/tools/robot.sh restore   测完复原：三个仓库切回原分支；之后只 source .release 即为原版本
#
# 原则：.release/ 从不修改；新版本只编译到 .yanfg/，作为叠加层（overlay）使用，复原无需重新编译。
set -eo pipefail

BRANCH=Yanfg-planning
DIR=.yanfg
PACKAGES=(planning_interfaces mapping_interfaces global_planning local_planning bringup)
WS=$PWD

die() { echo "错误：$*" >&2; exit 1; }

underlay() {
  set +u
  source /opt/ros/humble/setup.bash
  if [ -f "$WS/.release/install/setup.bash" ]; then source "$WS/.release/install/setup.bash"
  elif [ -f "$WS/install/setup.bash" ]; then source "$WS/install/setup.bash"
  else die "在 $WS 下找不到 .release/install 或 install，请在实车工作空间根目录执行"; fi
}

package_repo() {
  local dir
  dir=$(colcon list 2>/dev/null | awk -v p="$1" '$1==p {print $2; exit}')
  [ -n "$dir" ] || die "工作空间里找不到包 $1"
  git -C "$dir" rev-parse --show-toplevel
}

find_repos() {
  PLANNING_REPO=$(package_repo global_planning)
  INTERFACES_REPO=$(package_repo planning_interfaces)
  BRINGUP_REPO=$(package_repo bringup)
}

build() {
  export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-4}
  colcon --log-base "$DIR/log" build \
    --base-paths "$PLANNING_REPO" "$INTERFACES_REPO" "$BRINGUP_REPO" \
    --build-base "$DIR/build" --install-base "$DIR/install" \
    --packages-select "${PACKAGES[@]}" --executor sequential \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
  source "$DIR/install/setup.bash"
  echo "编译完成，以下路径应在 $WS/$DIR/install 中："
  for p in global_planning local_planning bringup; do ros2 pkg prefix "$p"; done
}

overlay() {
  underlay
  [ -f "$DIR/install/setup.bash" ] || die "还没编译，先执行 setup"
  source "$DIR/install/setup.bash"
}

case "${1:-}" in
  setup)
    underlay; find_repos
    [ ! -e "$DIR/rollback.env" ] || die "$DIR/rollback.env 已存在：已经 setup 过，用 update；或先 restore"
    [ ! -e .planning-11-09/rollback.env ] || echo "提示：存在旧的 .planning-11-09/rollback.env，若仓库仍在旧测试分支，请先按旧 README 回退"
    for r in "$PLANNING_REPO" "$INTERFACES_REPO" "$BRINGUP_REPO"; do
      [ -z "$(git -C "$r" status --porcelain)" ] || die "$r 有未提交的修改，先处理干净再切换"
    done
    mkdir -p "$DIR"
    {
      printf 'PLANNING_REPO=%q\nINTERFACES_REPO=%q\nBRINGUP_REPO=%q\n' "$PLANNING_REPO" "$INTERFACES_REPO" "$BRINGUP_REPO"
      for name in PLANNING INTERFACES BRINGUP; do
        var="${name}_REPO"
        ref=$(git -C "${!var}" symbolic-ref --short -q HEAD || git -C "${!var}" rev-parse HEAD)
        printf 'OLD_%s_REF=%q\n' "$name" "$ref"
      done
    } > "$DIR/rollback.env"
    echo "已记录原分支："; cat "$DIR/rollback.env"
    for r in "$PLANNING_REPO" "$INTERFACES_REPO" "$BRINGUP_REPO"; do
      git -C "$r" fetch origin "$BRANCH"
      if git -C "$r" show-ref --verify --quiet "refs/heads/$BRANCH"; then
        git -C "$r" switch "$BRANCH" && git -C "$r" merge --ff-only "origin/$BRANCH"
      else
        git -C "$r" switch --track "origin/$BRANCH"
      fi
      git -C "$r" log -1 --format="  $r: %h %s"
    done
    build
    ;;
  update)
    underlay
    [ -f "$DIR/rollback.env" ] || die "还没 setup"
    source "$DIR/rollback.env"
    for r in "$PLANNING_REPO" "$INTERFACES_REPO" "$BRINGUP_REPO"; do
      [ "$(git -C "$r" symbolic-ref --short -q HEAD)" = "$BRANCH" ] || die "$r 不在 $BRANCH 分支"
      git -C "$r" pull --ff-only origin "$BRANCH"
      git -C "$r" log -1 --format="  $r: %h %s"
    done
    build
    ;;
  dry-run)
    overlay; exec ros2 launch bringup full_robot.launch.py lcm_bridge_dry_run:=true "${@:2}" ;;
  run)
    overlay; exec ros2 launch bringup full_robot.launch.py "${@:2}" ;;
  record)
    underlay   # 只需 ROS 环境和消息类型：source .release（或 install），不依赖 .yanfg
    mkdir -p bags
    TOPICS=(
      # 定位、坐标变换
      /fusion_odom /tf /tf_static
      # 操作：目标、2D Pose Estimate 重定位、手柄、导航模式
      /goal_pose /initialpose /gamepad_status /joy_stick /navigation/enabled /navigation/control_status
      # 感知 → 局部规划：动态框、静态点云 + 有效标志、作废原因；动态点云（RViz 黄色，对照用）
      /map_builder/dynamic_obstacles /map_builder/static_obstacles /map_builder/static_clusters_above_ground
      /map_builder/observation_status /map_builder/dynamic_clusters_above_ground
      # 规划输出：全局路线、局部轨迹、局部正在避让的障碍、规划地图与可停车区域（锁存，各一帧）
      /planning/global_path /planning/local_trajectory /planning/local_obstacles /planning/map /planning/parking_area
      # 两种车型的状态与指令；T01 同时保存规划内部速度和带来源/优先级的实际出口。
      /global_planning/status /local_planning/status /cmd_vel /planning/cmd_vel /vel_cmd
    )
    exec ros2 bag record -o "bags/yanfg_$(date +%m%d_%H%M%S)" "${TOPICS[@]}" ;;
  restore)
    [ -f "$DIR/rollback.env" ] || die "没有 $DIR/rollback.env，无需复原"
    source "$DIR/rollback.env"
    for name in PLANNING INTERFACES BRINGUP; do
      repo_var="${name}_REPO"; ref_var="OLD_${name}_REF"
      git -C "${!repo_var}" switch "${!ref_var}" 2>/dev/null || git -C "${!repo_var}" switch --detach "${!ref_var}"
      git -C "${!repo_var}" log -1 --format="  ${!repo_var}: %h %s"
    done
    mv "$DIR/rollback.env" "$DIR/rollback.env.restored.$(date +%m%d_%H%M%S)"
    echo "已复原。新终端只 source .release/install/setup.bash（不要 source $DIR）即为原版本，无需重新编译。"
    ;;
  *)
    sed -n '2,12p' "$0"; exit 1 ;;
esac
