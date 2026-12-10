# Planning 可复用测试集

下次修改从本目录继续，统一入口为 [run_all.py](run_all.py)，逐项名称见 [完整测试清单](TEST_CASES.txt)。测试代码、合成夹具、历史近障点和执行脚本随仓库提交；完整现场地图和bag保存在外部数据目录。当前用例基线为2026-11-30版本。

2026-12-04 `wheelmode` 新增 103 实验反馈回放 `wheelmode_feedback_test`，以及 20 项 `LocalNodeTest.Wheelmode*`：完整 SN 隔离、正负爬行与过期反馈、提前发令与延迟期间待执行运动、原 1.0/0.15 参数下的延迟直行及最终转向、终点前真实阻挡和同目标刷新、弱响应起步时保留加速衔接、先制动再确认零命令停稳、驱动门槛配置校验与旧配置兼容、8 组短距离/航向误差下的原目标验收、短距离前进后最终定向。终点微调新增正/反向 0.15 m/s 死区、实际位移结束、延迟/定位噪声、单向制动锁定、20 cm 范围、空间不足、真实阻挡、无响应超时、同目标刷新和人工接管，以及 107 原 0.10 m/s 和 Request 边界校验。另覆盖持续门槛下 5 秒连续加速、保持导航终点不变时对真实 SCAN 参考点的前后/左右/航向反馈、正反向微调的短轨迹横偏反馈、角速度噪声不得重置小角度收尾补偿、终点控制余量不得放宽原 2° 验收、未知延迟/死区与独立执行器斜坡下不得往返转向，以及长直段后接 6 cm 急弯的速度/曲率反例、0.16 参考下界、0.8 rad/s 角速度和 0.30 rad/s² 角加速度限制、最终转向位置超差后停稳重新接近原目标。回放数据见 [fixtures/wheelmode](fixtures/wheelmode/README.md)；延迟闭环使用合成的 0.2 s，起步低速不响应边界 0.12 m/s 也是合成条件。死区模型采用用户观察的持续驱动门槛 0.15 m/s，生产参考下界为 0.16 m/s，仍不能视为完整实车标定。配置 `response_delay` 默认 0。

实车诊断使用 [wheelmode_record.py](../tools/wheelmode_record.py)：在已加载 ROS/runtime 环境且 `T01_SN=T01PA00200001` 时传入 `--output` 数据盘目录。仅订阅规划输入输出、TF、状态与 `/rosout`；不录制相机和原始雷达。每卷 256 MiB，默认最多 90 分钟/8 GiB/保留 15 GiB；部署进程变化时留配置、二进制哈希和日志快照。用录制目录的 `recorder.pid` 对监督进程发 SIGINT，等待 `finished.json` 和 rosbag `metadata.yaml` 写完再复制完整记录；运行中的分卷不可冒称完整备份。资源与时长上限同样会自动结束录制。

## 本地差速接续回归的合并范围（2026-11-30）

保留公司 main 的全部用例，并合入本地13项转向与前进接续回归：普通换轨不中断无响应补偿；旧引导受阻后重新搜索；后台求解期间保持已验转向但不续播过期平移；迟到前进曲线按当前状态接管；同目标刷新不重复转向；真实50 Hz时钟下整车前进过门。新障碍仍须拒绝，车体扫掠、制动、运动及到达阈值保持不变。

正式验收仅使用公司 main 测试和当前 T01PA002 差速录包；旧阿克曼来源的 bend/turn/rejoin/goal_rejoin/corner/headon 及额外旧三障碍套件不计入。双车型公司接口/运动回归保留。缺失外部旧实录 `182332_715.json` 时单列未验证；冻结点云快照只作诊断，不冒称完整实录闭环。

## 全部测试入口

| 测试组 | 文件 | 当前覆盖 | run_all阶段 |
| --- | --- | --- | --- |
| 历史运动与安全约束 | [motion_test.cpp](motion_test.cpp) | 30例；PA001/旧差速、限速、制动、扫掠、接入、近场细点 | planning_cpp |
| 碰撞显示 | [collision_markers_test.cpp](collision_markers_test.cpp) | 1例；真实车体、安全余量、障碍与命中显示一致 | planning_cpp |
| PA002生产实现 | [t01_regression_test.cpp](t01_regression_test.cpp) | 原50例及20项wheelmode；真实回调、PCT/SCAN、滚动规划、跟踪、语音障碍证据、窄门、终点及前进接续 | planning_cpp |
| 103轮式反馈回放 | [wheelmode_feedback_test.cpp](wheelmode_feedback_test.cpp) | 两组实验的零命令/保持段，双向爬行、朝向跨±π、数据间断 | CTest |
| 定位坐标转换 | [odometry/odometry_test.cpp](odometry/odometry_test.cpp) | 9例；IMU杆臂、旋转、速度、TF高度、异常输入 | odometry_cpp |
| 感知细点接口 | [test_fine_obstacles.py](test_fine_obstacles.py) | 同帧配对、真实近点、缺云回退、调试快照 | python_interfaces |
| 定位与模式接口 | [test_fusion_odometry.py](test_fusion_odometry.py) | 3例；原生C++协调器无效输入、重映射、定位失效恢复 | python_interfaces |
| 真实节点闭环 | [test_sn_height.py](test_sn_height.py) | 3组身份/TF、8组PA002闭环；真实关节TF、模式、消息桥、延迟/噪声/0.15线速死区，以及弯道中的线速死区、独立角响应和延迟；直线航向保持和异向终点曲线接近分开验证，均按配置核对实际到达位置/航向 | python_interfaces |
| 执行器自检 | [test_runner_cleanup.py](test_runner_cleanup.py) | 3例；构建缺失、实录路径错误、中断后的子进程清理 | python_interfaces |
| 车型分发 | [test_model_dispatch.py](test_model_dispatch.py) | 6场景；配置、参数、SN优先级、未知SN拒绝、节点作用域 | model_dispatch |
| 公司ROS接口 | [test_t01_company_interface.py](test_t01_company_interface.py) | 21项；TF/定位、轮速、模式、接管、取消、超时、任务身份与话题契约 | company_interface |
| 原始数据回放 | [replay_recorded.py](replay_recorded.py) | 固定输入、隔离命令、原始时间、接管结束 | 单独执行 |

Python自动发现 `test_*.py`；多个例中还有独立subTest。C++ 和 Python 的本轮数量以测试报告为准。未提供外部场景时，实录地图用例明确 skip；`run_manifest.json` 记录本轮是否启用实录，不能把 skip 计作实录验证成功。

导航语音的模拟service用例与CPU基准见 [语音回归说明](../../bringup/test/README_navigation_voice.md)。`VoiceEvidenceOnlyMarksObstaclesInTheCurrentRoute`复用真实SCAN，覆盖路侧障碍、路线内动态障碍、起点重叠、静态点及预算超时；`test_t01_company_interface.py`还检查全局就绪和重规划保留任务身份。运动及安全验收阈值保持原有标准。

## PA002场景目录与验收

| 场景 | 用例定位 | 必须保留的判定 |
| --- | --- | --- |
| 轮速正负、零带与时效 | WheelNames…、WheelFeedback | 按名称取轮；±0.001m/s为零；真实后退保留；NaN、stale、乱序、缺轮拒绝 |
| 零速起步 | RestStartWithBiasedOdometry… | 带−0.06m/s定位偏差仍能起步，滚动规划持续加速 |
| 目标在后方 | GoalBehind…两例 | 原地调整后才前进，含角速度死区和±π方向连续性 |
| 终点正负转向与短接近 | ForwardApproach…、…FinalYaw…、ShortApproach… | 保留位置容差、0.025rad最终朝向界限和到达后停止 |
| 近障与车体包络 | Nearby…、PhysicalBody…、StartMargin… | 扫掠完整车体；已有余量接触可退出，不能加深、侵入车体或新接触 |
| 观测中断 | ObservationGap… | 超过0.5s制动；有效观测恢复后重新验收并接续 |
| 转向与后段衔接 | AcceptedTurn…、RejectedTail…、FieldSmall…、SmallUnfinished… | 区域清除/旧后段失败不丢失动作；可行前进可接续，新障碍仍拒绝 |
| 后台超时与新任务 | PendingBackground…、LateSolved…、NewObstacleOnOld… | 安全前缀持续执行；迟到几何按实测重定时；换目标/接管取消旧任务 |
| 手动接管和同目标刷新 | FinalYawRefresh… | 手动输出零；同目标刷新保留执行与终点动作 |
| 延迟、慢起步和普通跟踪摇摆 | DelayedSmall…、SlowLinear…、OrdinaryPositive/Negative… | 300ms延迟、速度噪声、死区；原0.35rad轨迹界限；正负转向无过冲/反向修正 |
| 正常曲线前馈 | MatchingCurve… | 正确跟上曲线时保持原线速度与角速度前馈 |
| 实录静态场景 | RecordedMapAndObstacleScene… | 真地图、798个静态点和0.32617m车高；首次前进<1s，非终点停顿<0.6s，保持到达验收 |
| 窄门旋转不可行 | NarrowDoor…两例 | 0.71m合成通道内旋转失败后接续已验前进；首次前进<1s、非终点停顿<0.6s；封死出口时不穿过车体包络 |
| 迟到窄门前进几何 | LateNarrowDoorConnection… | 600ms迟到后按当前状态重定时；新增障碍仍拒绝旧几何 |
| 终点前0.26m停住 | Positive/NegativeFinalRotationChord…、HalfTurnAtGoal… | 进度在转向锚点时先重新接近，再完成±90°/180°；保持原0.15m位置及0.025rad朝向验收 |
| 最终转向受阻 | BlockedFinalRotation… | 最终朝向不允许用向前逃离终点替代，保持安全停车 |

2026-11-30新增7例来自107日志暴露的状态和几何问题。窄门点云是固定world坐标的合成夹具，该次107未录制完整bag，不能把这些用例写成107原始点云回放。

### 已修复逻辑与对应断言

1. **窄门内中间旋转失败后的前进接续。** 旧实现拿到单点转向参考后，旋转不可行就结束求解。现在中间转向同时携带后续走廊预览；旋转失败后，沿该预览搜索移动连接。A*网格包含精确起点，并修正负坐标向零截断造成的一格偏移，起点使用实测朝向。后段曲线未完成时，可以先执行已经通过扫掠和独立制动验收的可见直段。节点在新轨迹通过当前世界的接入验收后，才消费被替代的中间转向，下一轮不会重新要求同一门内旋转。
2. **迟到几何复用。** 600ms求解可能超过原有接入窗口，结果只保留为几何提示。现在区分“只有转向的提示”和“带后续引导、但已经验过的前进段”，后者可按当前位姿、速度重新分配时间，再检查当前障碍。迟到几何重定时的尝试预算由35ms改为最多140ms，仍使用原180ms接入提前量和原600ms困难求解上限；不会播放过时的速度时间表。新参考连接失败时，仍安全的原走廊前进段可继续通过本轮验收接续。
3. **终点前停住后重新接近并转身。** 日志中的约0.26m尚未满足0.15m位置容差，因此没有进入最终定向。旧实现的进度已到转向锚点，仍只产生单点参考；现在实测位置在容差外时补回接近段。终点制动平面跳过原地旋转边，使用最后平移段的轮心方向，避免把旋转杆臂的微小位移当成行进方向。位置及预测停点合格后，再完成原目标朝向并停稳，才报告ARRIVED。

| 完整用例名（`LocalNodeTest.`前缀） | 固定输入和关键断言 |
| --- | --- |
| `NarrowDoorBlockedIntermediateRotationTakesSafeForwardConnection` | 0.71m通道、0.20rad中间旋转、后续目标；轨迹扫掠安全、首次前进<1s、首动后停顿<0.6s、通过检查线、原转向进度被消费、最终到达 |
| `NarrowDoorWithoutSafeExitNeverCrossesBodyEnvelope` | 同一通道加封闭出口；每步车体安全，不能为了前进指标强行通过 |
| `LateNarrowDoorConnectionRetimesAndRejectsNewObstacle` | 将几何提示推迟600ms；确认实际走重定时复用分支、能前进且扫掠安全；再加新障碍，旧几何复用须被拒绝 |
| `PositiveFinalRotationChordCannotBlockGoalApproach` | 进度在锚点、距目标0.26m；可以继续接近，真正越过终点仍拒绝，最终完成+90°并停稳 |
| `NegativeFinalRotationChordCannotBlockGoalApproach` | 同样输入，最终完成−90°并停稳 |
| `HalfTurnAtGoalStillRequiresPositionAndFinalYaw` | 同样输入，最终完成180°；位置、朝向和停稳必须同时满足 |
| `BlockedFinalRotationCannotBecomeAForwardEscape` | 最终目标、不可行旋转，同时故意提供前进预览；不得用离开终点的前进动作替代最终朝向 |

上述测试直接调用生产实现并驱动闭环，代码旁记录了旧问题、修复流程和断言目的。原车体、安全余量、速度/加速度限制及到达标准保持不变；不能通过放宽这些条件让回归通过。

PA002闭环直接使用生产`local_node.cpp`和SCAN，不替换求解器。默认40ms命令延迟；专项覆盖300ms、0.22rad/s模拟死区及慢线速度响应。140/600ms求解期限使用真实时间；专门用例在future未完成时持续推进50Hz tick。模拟参数用于压力测试，不能作为电机标定。

## 构建和一键运行

在manifest工作空间根目录执行，先准备ROS Humble和工作空间依赖：`bringup`、`robot_description`、`yy_msgs`、规划/建图消息及TF、PCL、gtest、Python测试依赖。必须加载包含当前C++模式协调器和消息桥的安装环境。

```bash
# 在已有依赖环境中构建并安装本轮生产节点和C++测试。
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select global_planning local_planning \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 基础矩阵；缺少外部实录时明确skip该地图用例。
python3 src/planning/test/run_all.py --build-root build \
  --output /tmp/planning-regression-$(date +%Y%m%d-%H%M%S)

# 完整矩阵；显式指定实录，路径错误直接失败，兼容原T01_RECORDED_SCENE环境变量。
python3 src/planning/test/run_all.py --build-root build \
  --recorded-scene /absolute/path/to/182332_715.json \
  --output /tmp/planning-full-$(date +%Y%m%d-%H%M%S)
```

当前开发容器`hfun-dev`内可复用已建好的目录：

```bash
# 在容器内加载当前安装环境，输出目录每轮使用新名称。
source /opt/ros/humble/setup.bash
source /hfun/analysis/t01_nearfield_20261127/install/setup.bash
python3 /home/agx/Hfun_Navi/src/planning/test/run_all.py \
  --build-root /hfun/analysis/t01_nearfield_20261127/build \
  --recorded-scene /hfun/analysis/t01_continuous_restart_20261127/scenes/182332_715.json \
  --output /hfun/analysis/planning-regression-$(date +%Y%m%d-%H%M%S)
```

生产代码有修改时先重新构建安装，再运行测试；执行器会拒绝缺少测试二进制的目录。一次运行独占本机DDS域91、92、216、217、219、221、228、229，原始回放另用226；全部设置`ROS_LOCALHOST_ONLY=1`。不要同时启动两轮矩阵。超时和中断仅回收带本轮标记的测试进程组。

## 单例排查

```bash
# 先source同一套安装环境；列出实际全部用例名，避免文档数量过时。
build/local_planning/t01_regression_test --gtest_list_tests

# 仅复验起步摇摆，随后仍需跑完整矩阵。
build/local_planning/t01_regression_test \
  --gtest_filter='LocalNodeTest.*HeadingDelay*:LocalNodeTest.DelayedSmall*:LocalNodeTest.SlowLinear*'

# 单独查看后方目标原地调头。
build/local_planning/t01_regression_test --gtest_filter='LocalNodeTest.GoalBehind*'
```

## 夹具和现场数据索引

| 数据 | 保存位置/用途 |
| --- | --- |
| 历史尺寸与限制 | [fixtures/legacy/robot.yaml](fixtures/legacy/robot.yaml)，bringup@b567e14；用于30个历史运动用例，避免活动配置污染旧基线 |
| 历史真实近障簇 | [fixtures/nearfield_20261124.yaml](fixtures/nearfield_20261124.yaml)，保留真实近点与簇框空隙 |
| 合成地图/车型模板 | [map_fixture.py](map_fixture.py)和各测试临时目录；PA002从`deployment/bringup/config/planning`读模板，测试半宽0.29m |
| 103原始bag | 主机`/home/ubuntu/hfun_docker/analysis/agx103_recording_20261127_182106/planning_103_20261127_182106`；车端`/opt/data/planning_103_20261127_182106` |
| 实录闭环JSON | 主机`/home/ubuntu/hfun_docker/analysis/t01_continuous_restart_20261127/scenes/182332_715.json` |
| 19:25起步摇摆日志 | 主机`/home/ubuntu/hfun_docker/analysis/agx103_start_sway_20261127_192823`；只有日志和版本快照，缺少该次完整bag |
| 本轮普通跟踪修复结果 | 主机`/home/ubuntu/hfun_docker/analysis/t01_start_sway_fix_20261127/validation.json`及`full_suite` |

容器中主机`/home/ubuntu/hfun_docker`对应`/hfun`。迁移数据时整体复制case目录，保留`config/planning`、`maps`、`fixed_transforms.json`、`robot_description.urdf`及两个bag段；将场景JSON的`case`字段指向测试进程可访问的目录。JSON同时包含当时状态、命令、引导、静态点和目标。

两段bag之间缺49.204s，不能拼成连续观测。第二段到18:23:36.928人工接管；回放脚本自动在接管时结束。原bag静态TF只录到一个发布者，固定关节由同次启动的真实URDF补存，动态车高仍使用bag内TF。

```bash
# 固定输入回放：仅运行local_node，命令输出隔离为/replay/cmd_vel。
python3 src/planning/test/replay_recorded.py \
  --case /absolute/path/to/planning_103_20261127_182106 \
  --segment bag_segment_02 \
  --node /absolute/path/to/install/local_planning/lib/local_planning/_local_pa002_node \
  --output /tmp/planning-replay-$(date +%Y%m%d-%H%M%S) --domain 226
```

新现场采集、原始话题列表、参数/地图归档和旧版失败证据的保存方法见[采集与历次验证记录](VALIDATION_HISTORY.md)。禁止查询录制中的SQLite，停止落盘后再检查。移动障碍按原始时间运动；静态障碍在闭环中固定在世界坐标，不能随模拟车一起移动。

## 输出与下一轮验收

每轮新建输出目录并保存：`run_manifest.json`（源码提交、dirty状态、平台、场景及SHA256）、`results.json`（7阶段结果）、`planning_test_results/`（独立保存的C++ XML）、各组日志、`height_traces/`（实际模拟运动）、`dispatch/result.json`和`interface/result.json`。即使某组失败仍继续其他组；完整通过要求7组都成功，实录模式还要确认XML中该用例未skip。

下一轮先用旧版复现并留存失败输入，再加回归、修复、跑同输入和完整矩阵。保留起步、近障、原地调头、终点方向、人工接管和碰撞/制动断言。输入回放中的旧里程计不随新命令改变，不能据此宣称到达率或实车提速；闭环和AGX实测分别记录。CPU及140ms预算需在同一AGX、相同功耗/频率和后台负载下比较。
