#!/usr/bin/env bash
# 一键动态障碍物测试：按场景文件的起点启动仿真，自动发送终点，按场景触发障碍物（仿真行人或实录 bag 轨迹）。
#
#   bash sim_bringup/tools/obstacle_test.sh <场景.yaml> [--headless] [--exit]
#     --headless  不打开 Gazebo 界面和 RViz，只看终端输出
#     --exit      到达、被堵（BLOCKED）或失败后自动结束（配合 --headless 做无人值守测试）
#
# Ctrl+C 结束，结束时打印测试汇总（每个障碍物何时出现、离车身最近多少、车停了多久）。
# 场景文件格式见 sim_bringup/config/scenarios/bag_test02_example.yaml。
# 在宿主机上运行时自动进入 planning-dev 容器；场景文件和 bag 都必须放在本工程目录里。
set -eo pipefail
die() { echo "错误：$*" >&2; exit 1; }
[[ $# -ge 1 ]] || { sed -n '2,11p' "$0"; exit 1; }

PROJECT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
SCENARIO=$(realpath -e -- "$1") || die "找不到场景文件：$1"
shift
HEADLESS=false; AUTO_EXIT=false
for a in "$@"; do
  case $a in
    --headless) HEADLESS=true ;;
    --exit) AUTO_EXIT=true ;;
    *) die "未知参数：$a" ;;
  esac
done

if [[ ${HFUN_DEV_CONTAINER:-} != 1 ]]; then
  [[ $SCENARIO == "$PROJECT/"* ]] || die "请把场景文件放到本工程目录里"
  [[ $(docker inspect planning-dev --format '{{.State.Running}}' 2>/dev/null) == true ]] || die "planning-dev 容器没有运行"
  FLAGS=(-i); [[ -t 0 && -t 1 ]] && FLAGS+=(-t)
  WORKSPACE=/home/agx/Hfun_Navi
  exec docker exec "${FLAGS[@]}" -w "$WORKSPACE" planning-dev bash "$WORKSPACE/sim_bringup/tools/obstacle_test.sh" "$WORKSPACE/${SCENARIO#"$PROJECT/"}" "$@"
fi

source "$PROJECT/docker/sim-env.sh"
if ps -eo comm= | grep -qE '^(gzserver|global_node|local_node)$'; then
  die "已经有仿真在运行（gzserver/global_node/local_node），先关掉再测试"
fi
read -r SX SY SYAW GX GY < <(python3 - "$SCENARIO" <<'PY'
import math, sys, yaml
c = yaml.safe_load(open(sys.argv[1]))
s, g = c['start'], c['goal']
print(s[0], s[1], math.radians(s[2]), g[0], g[1])
PY
) || die "场景文件缺少 start: [x, y, 朝向(度)] 或 goal: [x, y]"

LAUNCH_ARGS=(initial_x:="$SX" initial_y:="$SY" initial_yaw:="$SYAW" obstacles:=true obstacles_config:="$SCENARIO")
$HEADLESS && LAUNCH_ARGS+=(gui:=false rviz:=false)
echo "场景：$SCENARIO"
echo "起点 ($SX, $SY)，终点 ($GX, $GY)；Ctrl+C 结束并打印汇总"
# 打开作业控制：仿真在自己的进程组里运行，并保持正常的 Ctrl+C 处理（非交互 shell 的后台进程默认忽略 SIGINT，
# 而且会遗传给 launch 启动的所有节点）。结束时向整个进程组发 SIGINT，等同于在 launch 终端按 Ctrl+C。
set -m
ros2 launch sim_bringup sim.launch.py "${LAUNCH_ARGS[@]}" &
LAUNCH=$!
set +m
stop_launch() { kill -INT -- "-$LAUNCH" 2>/dev/null || true; wait "$LAUNCH" 2>/dev/null || true; }
trap 'stop_launch; exit 130' INT TERM

# 等全局、局部规划就绪后自动发送终点，并在终端打印局部规划状态的变化
set +e
python3 - "$GX" "$GY" "$AUTO_EXIT" <<'PY'
import sys, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from planning_interfaces.msg import LocalStatus
from nav_msgs.msg import Odometry
gx, gy, auto_exit = float(sys.argv[1]), float(sys.argv[2]), sys.argv[3] == 'true'
NAMES = {0: '空闲', 1: '准备', 2: '行驶', 3: '到达', 4: '被堵', 5: '失败'}
rclpy.init()
node = Node('obstacle_test_goal', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = node.create_publisher(PoseStamped, '/goal_pose', 10)
state = {'odom': None, 'sent': False, 'last': None, 'result': None}
node.create_subscription(Odometry, '/robot/odom', lambda m: state['odom'] or state.__setitem__('odom', time.monotonic()), 10)   # 记第一条定位的时刻
def on_status(m):
    key = (m.state, m.reason)
    if key != state['last']:
        state['last'] = key
        print(f'[局部规划] {NAMES.get(m.state, m.state)} {m.reason}', flush=True)
    if state['sent'] and m.state in (3, 4, 5):
        state['result'] = NAMES[m.state]
node.create_subscription(LocalStatus, '/local_planning/status', on_status, 10)
code = 0
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        if not state['sent'] and state['odom'] and time.monotonic() - state['odom'] > 8 and pub.get_subscription_count() > 0:
            g = PoseStamped()
            g.header.frame_id = 'world'
            g.header.stamp = node.get_clock().now().to_msg()
            g.pose.position.x, g.pose.position.y = gx, gy
            g.pose.orientation.w = 1.0
            pub.publish(g)
            state['sent'] = True
            print(f'[测试] 已发送终点 ({gx}, {gy})', flush=True)
        if state['result'] and auto_exit:
            print(f'[测试] 结果：{state["result"]}', flush=True)
            code = 0 if state['result'] == '到达' else 1
            break
except KeyboardInterrupt:
    pass
node.destroy_node()
rclpy.try_shutdown()
sys.exit(code)
PY
RESULT=$?
set -e
stop_launch
exit $RESULT
