# 历次回归与采集记录（归档）

以下保留当时的场景、采集过程和验证结果。当前入口、数量与数据索引以 [README.md](README.md) 为准。

## 2026-11-30：107窄门接续与终点定向

从planning main@d765176修复。新增7例：窄门中间旋转受阻时前进接续、封死出口停车、终点前0.26m重新接近后完成正/负90°与180°定向、最终旋转不得前进旁路、600ms迟到窄门几何复用及新障碍拒绝。旧版相同夹具的前5例中4例失败；修复后新增7例全部通过。

Release构建及`run_all.py`全部7阶段通过：68项规划C++、9项坐标转换、8项Python用例、6项车型分发和21项公司ROS接口检查，共112项具名用例/检查。103真实地图及798点用例实际运行，未skip。原后方目标、起步摇摆、延迟/死区、人工接管和终点朝向断言继续通过。完整名单见[TEST_CASES.txt](TEST_CASES.txt)。

0.71m合成通道闭环中，首次前进0.28s，抵达x>0.9m检查线用时3.8s，首动后非终点停顿0s；每步验证完整车体碰撞，保持原0.15m位置、0.025rad最终朝向及速度/加速度限制。该合成场景来自107日志暴露的状态，并非107该次原始点云回放，不能据此承诺实车提速比例。

本机证据保存在`hfun_docker/analysis/t01_door_goal_fix_20261130/`：修复前后的XML、`full_suite/results.json`、独立CTest XML、节点闭环轨迹、`validation.json`和源代码补丁。仅x86_64隔离DDS验证；未部署、重启或向107发送运动命令，AGX实际耗时和过门效果仍需上车验证。

PA002 新用例直接运行 `t01/src/local_node.cpp` 的回调、滚动规划、接入和执行验收，复用生产 PCT/SCAN。使用隔离 DDS 域 219、私有 ROS 时钟及内存运动积分，不启动执行器或底盘桥。正常140 ms、困难场景600 ms的后台期限使用真实时间；普通场景等待线程后推进仿真，另有专用600 ms未完成future场景持续推进真实节点的50 Hz tick，检查计算期间不断开已有安全执行。

## PA002 场景与验收

| 场景 | 验收内容 |
| --- | --- |
| 轮速接口 | 按轮名查找，顺序任意；前进为正；±0.001 m/s 为零；真实后退保留；过期、缺轮、重复轮、NaN、stale 和乱序不得成为有效反馈 |
| 零速起步 | 定位线速度带 −0.06 m/s 偏差，轮速噪声 ±0.0008 m/s，执行延迟 40 ms；及时起步，滚动重规划后持续加速 |
| 目标在后方 | 原地转向期间不平移；方向对齐后前进；到点后保留目标朝向并停住；不发布倒车命令 |
| 终点收尾 | 前进后分别转 +90°、−90°；短距离接近后转 180°；满足原位置容差和 0.025 rad 朝向界限；到达后不重新补位 |
| 近处正前方障碍 | 原地调整、向前绕行、回归参考、按终点朝向到达；逐步检查完整车体扫掠 |
| 观测短时中断 | 保留原测量时间，超过 0.5 s 制动；保留动作几何和求解代际；有效观测恢复后重新验收和起步 |
| 起点落入余量 | 可以退出已有安全余量接触；不能加深接触、侵入真实车体、放行新接触或在退出后重新进入 |
| 转向接续 | 避障区域关联清除、求解预算到期均不丢失原目标和引导；已完成转向可接入前进，避免重播转向 |
| 旧引导被新障碍阻断 | 固定端点已占据时不重复优化同一条曲线；新搜索可接管，旧转向本身不安全时可取消 |
| 后台长求解 | 未完成future期间继续沿已验轨迹行驶；同目标刷新不取消计算，新目标仍使其失效；迟到几何重新定时，当前有碰撞时拒绝复用 |
| 小角速度无响应 | 正反终点转向在0.22 rad/s模拟死区下完成；补偿有界，按真实姿态和原有容差确认到达 |
| 后方180°与死区组合 | 补偿不跨越±π而改变已接受方向；保持16秒起步上限和原终点验收 |
| 模式与参考刷新 | 手动接管输出零速；同一终点的路径刷新不重新捕获终点方向和接近过程 |

旧 `motion_test` 的 30 个数值用例继续保留，改读 `fixtures/legacy/robot.yaml`（bringup@b567e14 的原始测试尺寸/约束），避免活动 bringup 的 PA002 尺寸变化破坏历史测试夹具。PA002 真实 T01 实现由新增用例使用 103 的半车宽 0.29 m 验证，部署模板保持原值。

## 执行

在已有 ROS 环境及接口依赖上编译：

```bash
# 在工作空间根目录构建两个生产包和测试。
colcon build --packages-select global_planning local_planning --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select local_planning --event-handlers console_direct+
colcon test-result --verbose
```

完整测试矩阵（包含全部 Python 接口、真实 TF/消息桥闭环及车型分发）：

```bash
# 使用新安装的生产节点；每次选择一个不存在的输出目录。
source install/setup.bash
python3 src/planning/test/run_all.py --build-root build --output /tmp/planning-full-results
```

执行器分别保存日志及 `results.json`，即使一组失败也继续其他组。TF/消息桥用例覆盖0、150、300 ms执行延迟、速度噪声、小角度3 m行驶及0.22 rad/s死区；每种情况为独立subTest，失败不隐藏后续场景。输出目录的 `height_traces/` 保留完成场景的实际位姿轨迹。

仅查看 PA002 用例或定位单个失败：

```bash
# 使用刚编译的节点和库；不会连接机器人。
source install/setup.bash
build/local_planning/t01_regression_test --gtest_list_tests
build/local_planning/t01_regression_test --gtest_filter='LocalNodeTest.GoalBehind*'
```

`test_t01_company_interface.py` 另做真实 DDS 接口烟测，`test/odometry` 验证 IMU 到 base_link 的转换。合成闭环、接口烟测和实机验证分别记录；本测试集不是 103 历史点云的完整回放，也不覆盖轮胎打滑或未建模的执行延迟。

## 前一轮验证（2026-11-27，现场17:01复验前）

Release 构建通过。45 个 C++ 用例（30 个历史运动用例、1 个碰撞显示用例、14 个 PA002 新用例）、9 个定位转换用例及 19 项真实 ROS 接口检查全部通过。接口检查包含实际 `/wheel_status` 订阅，确认定位线速度 −0.06 m/s、轮速在零速噪声范围内时，规划采用零线速度并能起步。

结果在本机 `hfun_docker/analysis/t01_nearfield_20261127/`，包括 CTest XML、节点日志及 `interface_verified/result.json`。这是本机 x86 验证；未交叉编译 ARM 或部署机器人。部署时需配套更新本分支的 `global_planning` 与 `local_planning` 两个包。

## 现场17:01复验后的全量验证（2026-11-27）

最终 Release 构建及完整测试通过：52 个规划 C++ 用例（30 个历史运动、1 个碰撞显示、21 个 PA002）、9 个定位转换用例、6 个 Python 用例、6 个车型分发场景、19 项真实 DDS 接口检查。Python用例包含多个真实节点子场景：0/150/300 ms执行延迟、±0.008 m/s反馈噪声、3 m小角度行驶、0.22 rad/s角速度死区、PA001原高度、PA002动态/真实关节TF高度、手动接管及失效恢复。没有跳过失败场景或放宽到达/轨迹偏差断言。

600 ms未完成future期间持续推进50 Hz节点与模拟运动；迟到结果只作几何提示，再按当前状态重定时；旧后段端点占据、旧转向变得不安全、没有新出口时的转向阶段保持及新任务取消均有独立回归。另补测试器中断清理用例，防止遗留隔离域节点的TF和锁存路径污染后续结果。

最终报告及原始日志：`hfun_docker/analysis/t01_solver_continuation_20261127/clean_verification/`。本轮为x86本机验证，未部署103，未做ARM交叉构建或17:01原始现场点云回放。

## 现场数据回归：后续近障起步与接续修改

下一轮先保存能在旧版复现问题的数据，再改规划；新版必须回放相同数据、运行现有全量测试，并分别报告输入回放、闭环模拟和AGX实测结果。18:06～18:09的日志已保存在本机 `hfun_docker/analysis/agx103_navigation_20261127_1813/`；该快照没有原始话题消息，不能据此重建当时完整的障碍输入。

### 采集

在103的实际ROS环境中、导航启用和发送目标之前开始录制；覆盖零速起步、近障转向、前进接续及到达/人工接管，停车后用Ctrl-C正常结束。保持原始发布频率和消息时间戳，不对轮速、感知有效性消息或TF降采样。

```bash
# 使用一个尚不存在的输出目录；这里只订阅已有话题。
ros2 bag record -o "$HOME/planning_case_20261127_01/bag" \
  /fusion_odom /wheel_status /tf /tf_static \
  /goal_pose /navigation/enabled /planning/global_path \
  /map_builder/static_occupied_points /map_builder/static_obstacles \
  /map_builder/dynamic_obstacles /map_builder/dynamic_occupied_points \
  /map_builder/observation_status \
  /planning/cmd_vel /planning/local_trajectory /planning/local_motion \
  /planning/local_heading /local_planning/status /global_planning/status /rosout
```

这里的话题已按103当前节点的真实订阅和发布核对；如部署重映射发生变化，以实际启动参数为准。静态点云必须和同时间戳的有效性数组一起录；动态框必须和细分点云一起录。`/tf_static`、全局路径和导航模式包含锁存数据，录完必须检查bag中的消息数和QoS元数据，确认成功收到了这些话题；接管后才启动录制会丢失任务起点与模式切换。

每个case同时归档实际生效的 `planning/*.yaml`、地图目录（包含`.bin`、YAML及其引用的PCD）、`hfun-build-info.json`、规划进程启动参数和完整节点日志。记录人工接管时间、障碍物是否移动、实车问题发生时间。构建信息中的dirty源码需保留对应diff/源码摘要，不能只记录分支名。已有只读日志采集器可继续用于保存参数、构建来源和节点日志。

### 同输入回放

仅启动待测的local_node，输入录下的全局路径；不同时启动global_node生成另一份路径。使用独立DDS域、本机发现、仿真时钟，命令输出重映射到测试话题。以下三个终端使用同一套隔离环境，`CASE`为上面归档后的完整case目录。

```bash
# 每个终端均执行；config/planning和maps来自本次case，保持参数一致。
export ROS_DOMAIN_ID=226 ROS_LOCALHOST_ONLY=1
export CASE=/absolute/path/to/planning_case_20261127_01

# 终端一：加载待比较版本的安装环境后启动生产局部规划节点。
ros2 run local_planning local_node --ros-args \
  -p use_sim_time:=true -p robot_type:=T01PA002 \
  -p config_dir:="$CASE/config/planning" -p maps_dir:="$CASE/maps" \
  -p base_height_from_tf:=true -p require_navigation_mode:=true \
  -r /cmd_vel:=/replay/cmd_vel

# 终端二：保存本版计算得到的输出，便于与旧版及原记录比较。
ros2 bag record -o "$CASE/replay_candidate" \
  /replay/cmd_vel /planning/local_trajectory /planning/local_motion \
  /planning/local_heading /local_planning/status /rosout

# 终端三：仅回放输入，保留原始消息时间戳与有效/失效间隔。
ros2 bag play "$CASE/bag" --clock 100 --rate 1.0 --topics \
  /fusion_odom /wheel_status /tf /tf_static \
  /navigation/enabled /planning/global_path \
  /map_builder/static_occupied_points /map_builder/static_obstacles \
  /map_builder/dynamic_obstacles /map_builder/dynamic_occupied_points \
  /map_builder/observation_status
```

旧版和新版分别冷启动、分别保存输出，不能把bag里原先的规划输出一起发布。先确认旧版重现了原地等待/接续失败，再比较新版的首次安全动作等待、转向到前进的间隔、重复转向、接入拒绝与求解超时。日志有节流，现有`SCAN`周期日志只能作为抽样；统计每次求解的P50/P95/max或35ms尾段重试时，应在对应阶段增加完整计时记录后再作结论。

### 闭环与耗时边界

输入回放中的定位和轮速来自旧版实际运动，新版输出不会改变它们，不能据此证明到达率、起步加速或终点朝向已经改善。下一次调整还需从失败时刻提取地图、障碍和车辆状态，复用现有 `t01_regression_test.cpp` 与TF/消息桥闭环测试，让新版指令驱动模拟车辆；固定世界中的静态点不能随模拟车辆平移。动态障碍按采集时间运动，若原始传感器视场不足，须明确该case的覆盖范围。

回归同时保留零速起步、目标在后方原地调头、近障绕行、观测中断、±0.001m/s轮速零带、终点±90°/180°定向和人工接管。不得通过放宽车体碰撞、制动检查或终点朝向容差获得提速。CPU/求解耗时对比在同一AGX、相同功耗/频率和后台负载下、1倍速重复运行；x86回放只作逻辑验证，不能代替103的140ms预算复验。

### 2026-11-27 实录复现入口

103实录保存在车端 `/opt/data/planning_103_20261127_182106/`，本机完整副本在 `hfun_docker/analysis/agx103_recording_20261127_182106/planning_103_20261127_182106/`。两段SQLite均通过quick_check，第一段已重建索引；实际缺口49.204秒，不能把缺口当作观测中断。第二段记录到18:23:36.928人工接管，后续数据只用于手动模式检查。

本次bag中的`/tf_static`只含一个发布者。已从AGX同次启动的robot_state_publisher实际launch参数补存URDF和`fixed_transforms.json`；回放脚本只补固定关节，动态车高仍由原始`/tf`计算。以后采集需同时归档机器人描述，不能只凭静态TF话题存在就认为树完整。禁止对录制中的SQLite做查询或完整性检查；录制期间只看进程、日志及文件增长，停止落盘后再检查数据库。

```bash
# 使用已source的待测安装环境和独立DDS域；遇到记录中的人工接管自动结束。
python3 src/planning/test/replay_recorded.py \
  --case /absolute/path/to/planning_103_20261127_182106 \
  --node /absolute/path/to/installed/_local_pa002_node \
  --output /tmp/planning-recorded-candidate --domain 226

# 真实地图与静态障碍快照的可选闭环用例；场景JSON引用完整地图，不进入源码仓库。
T01_RECORDED_SCENE=/absolute/path/to/182332_715.json \
  build/local_planning/t01_regression_test \
  --gtest_filter=LocalNodeTest.RecordedMapAndObstacleSceneJoinsSafeForward
```

`replay_recorded.py`仅回放输入，保存命令、状态、日志和版本摘要；输出命令固定重映射为`/replay/cmd_vel`。观察时钟使用与rosbag时钟兼容的best-effort QoS，缺少时钟或定位输入时测试失败，避免把全零输出误报为复现成功。完整bag的旧里程计不随新版指令改变，因此不同版本的整段停顿总数不能直接解释为实车收益。

真实静态快照用例从18:23:32.715提取地图、798个实时静态点、轮速、IMU角速度、0.32617m实际车高及最近已发布的前进曲线；旋转目标由原日志恢复，隐藏的求解器迭代状态未被录制。用例验证接续曲线和制动，再让新命令驱动模拟车辆，世界障碍固定在地图坐标中。它保留原终点位置/朝向验收，不能代替移动障碍或AGX调度负载的实车验证。`FieldSmallIntermediateTurnJoinsSafeForwardWithoutExactAlignment`另保留可随源码运行的现场状态派生用例；没有外部场景文件时，仅真实地图用例标记skip。

该快照闭环从旧转向及当时的发令值开始，不预先注入新版前进结果；另检查180ms预测产生非零角速度时的制动接续。提前移动仅用于实测角速度小于0.02rad/s、剩余中间转角不大于0.20rad的情况，候选仍需完整扫掠/制动验收。普通迟到移动曲线保留原几何锚点。`DelayedSmallCourseCorrectionKeepsOriginalHeadingBound`补充300ms执行延迟和±0.008m/s反馈扰动快测，继续使用原0.35rad航向误差上限；旧引导端点被占据但新参考可行时也必须能试算前进候选。


### 2026-11-27 19:25 起步摇摆回归

103该次日志中的摇摆发生在普通路径跟踪（`turning=0`），核心源码摘要与前轮测试一致。新增正负方向的普通跟踪闭环：前进尚未响应，转向延迟300ms且有0.22rad/s模拟死区。旧版对0.4rad朝向修正会越过目标0.1113rad并反向修正，两个方向均失败；这些参数用于压力测试，不是新的电机标定值，也不是该次实车完整话题回放。

普通跟踪在原朝向误差中减去 `响应时间 × (实测角速度 − 参考角速度)`，响应时间复用既有接入提前量与规划周期。这样实际转向已跟上时便提前减小转向修正，匹配曲线运动时保留原角速度前馈与线速度加速。请求预测、接入验收和执行制动预测均通过同一个跟踪入口使用该反馈；显式原地转向保留原控制。

回归覆盖两个符号的延迟转向、正确曲线前馈保持，以及300ms延迟、慢线速度响应和死区组合下的起步；原近障实录快照、后方目标、终点正负转向和全部碰撞/制动/到达断言继续运行。该次19:25摇摆没有完整原始bag，修复仍需在103复验，不能把模拟结果写成实车收益。
