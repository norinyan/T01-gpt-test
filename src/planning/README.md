# planning：阿克曼与差速导航

全局与局部按现有车型配置选择实现。PA001 阿克曼保留 main@4a9f75d 的规划、控制和碰撞调试；PA002 差速使用本地 `d33ebf5` 的 PCT/SCAN 版本：以 `1e8bfbb` 为基础简化最终定向，取消自动补位与毫米级精确收尾。默认每0.2秒滚动规划、50 Hz持续控制。两个车型使用各自的模型约束，不混合链接两套内部数据结构。
实机仍通过 `ros2 launch bringup full_robot.launch.py` 启动定位、感知、规划、底盘桥和 RViz。规划参数来自 bringup/config/planning，地图来自统一 resource/pncmaps；global_node、local_node 缺少 config_dir 或 maps_dir 时直接报错，不回退包内地图。

## 103 轮式运控适配（wheelmode，2026-12-04）

仅完整 SN `T01PA00200001` 在 `bringup/config/planning/wheelmode.yaml` 启用；`00003` 和未列出的 SN 沿用原反馈与控制。独立启动未传 `wheelmode_robot_id` 时也保持原行为。巡航速度和加速度仍读取 `local.yaml` 的 `trajectory_speed`（1.0 m/s、0.15 m/s²），实验的 0.20/0.05 不覆盖导航参数。

新模式以规划运动中心最近 1 秒位移的有符号趋势为主，仅在时间对齐、与趋势差值不超过 0.05 m/s 时，用 15% 权重辅助轮速均值；加速时用短窗口机身 twist 相对长窗口的变化做时间对齐，抵消其常值偏置，避免把过去的趋势当作当前速度；零命令时不做该修正。角速度保留经坐标变换的定位反馈，朝向趋势用于停稳。保留原始定位 twist、轮速范围和标准差，当前命令/制动扫掠同时验算原始机身 twist 的完整延迟制动，并用轮速范围检查 100 ms 短时运动。趋势窗口会带来估计滞后，不能据此声称消除了底盘的实际摆动。

停稳不要求瞬时轮速为零：持续零命令至少 2 秒（另加已标定响应延迟），完整 2 秒及最近 1 秒的平移趋势均不超过 0.005 m/s，朝向趋势不超过 0.01 rad/s，位置/朝向散布受限，定位及轮速必须新鲜。非零命令、反馈间断和持续正/负向爬行会使停稳资格失效；不修改 10 cm、2° 终点验收及碰撞检查。同目标路径刷新不能把 BLOCKED 改成 PREPARING，恢复仍需安全执行产生实际进展。

`response_delay` 与 0.18 秒 SCAN 调度提前量分别处理：轨迹时间描述机身运动，指令提前该延迟发送；跟踪预测指令生效时的状态，接续及完整制动检查保留尚未生效的历史命令。当前值为 0，尚未完成起步、制动与转向标定；轮速粗拟合的 0.56 秒不能直接当作纯延迟。正常跟踪发令遵守原轨迹加速度，安全制动和人工接管保留原减速能力，不硬抬低速输出。

103 用户观察到持续行驶需要高于 0.15 m/s，`wheelmode.yaml` 的 `minimum_driving_speed` 现为 0.16 m/s，留 0.01 m/s 余量。平移几何的每处曲率都必须能以此速度通过，同时满足 0.8 rad/s 角速度、0.30 rad/s² 角加速度及原线加减速度限制。参考速度低于下界只允许连续起步和末端制动，不能在行驶中间降成低速爬行；纯转向线速度仍为零。短距离或已验转向后，当前航向若能在原目标合格区内完成起停，优先生成直行停点；否则复用已有停转后前进动作，并继续检查完整扫掠和制动。停点保留 5 mm 采样余量，不改任务目标及 10 cm / 2° 验收；107 不启用。

部署这项修复需同时更新 PA002 局部规划二进制和 `bringup/config/planning/wheelmode.yaml`；旧配置缺少门槛时按 0 兼容，不启用停点选择。0.15 是当前观察值，负载、地面及底层运控变化后仍需实车验证。

终点定向后的持续位置超差微调也复用此门槛：103 的指令按原加速度爬升到门槛，沿已验方向移动，以实际位移触发制动，不按理论前缀时钟提前结束。规划先在原位置合格区和 20 cm 最大微调范围内预留调度/运控响应及完整制动空间；不足时拒绝动作。方向和制动触发点在求解时锁定，开始减速后不因定位抖动重新加速。每个实际指令仍检查完整制动扫掠、反馈新鲜度和 20 cm 范围；沿用终点阶段超时，受阻或无响应时保持 BLOCKED，同目标刷新不重启动作。已在位置合格区内时直接停车确认，不发起驱动脉冲。107 以及门槛为 0 的配置保持原 0.10 m/s 微调。

最终转向过程中，滚动位置持续超出原验收区先制动；位置仍超差时必须完成零命令停稳，不能因小航向误差反复重启转动。停稳后沿航向且限距的误差仍用微调，较大或侧向/航向超差则重新规划到原目标的完整接近动作。整个收尾沿用第一次进入终点阶段的超时，同目标刷新不延长时限；定位持续不稳定或无安全动作时保持 BLOCKED。

持续弱响应下，103 重规划以实际预测位置生成新几何，仅接续已验速度和加速进度，避免名义位置累计超前后反复接续失败。接续的位置 0.12 m、航向 0.20 rad 检查不放宽。普通位置/航向反馈继续对照当前执行轨迹的时刻参考点；限距微调对照已验短轨迹的几何投影点，倒车时反转横偏反馈方向。没有增加未经标定的线速度 PI 增益。转向无响应补偿改用机身朝向趋势判定是否实际转动，避免瞬时陀螺噪声反复重置补偿；转向跟踪、角速度制动和原始反馈安全检查仍保留原始角速度。

响应观察使用 0.4 秒短窗口，不将其当作底盘延迟。终点静态角度噪声会使瞬时反馈反复碰到 2° 边缘，因此控制目标按稳定窗口的角度散布收紧，制动资格也计入该散布；实际到达仍使用原配置的 2°，不扩大位置或航向验收范围。带未知延迟、角速度死区和独立执行器斜坡的回归用于防止观察滞后引起往返转向。

日志补充当前轨迹参考点、实际预测位姿、车体系轨迹误差、参考速度及接续拒绝原因，近终点按 1 秒输出，便于无需持续录包也能核对控制纠偏。5 秒弱响应及陀螺噪声对照为离线模型结果，不冒称底盘实测标定。

完整平移动作的参考速度必须实际达到 0.16 m/s，不再以位置反馈的理想上界替代。分速后检查起步单调加速、行驶中间不低于下界、末段单调减速；曲率过大或角运动约束不可达的候选需要重建几何或安全拒绝。正常跟踪的制动余量对照当前执行轨迹停点，避免旧全局进度把新接近段压成近零速度。

`wheelmode_feedback_test` 回放两组 103 实验，节点回归另覆盖 SN 隔离、正负爬行、延迟发令、零命令后的待执行运动、堵塞状态和模拟延迟闭环。实车验证需单独进行，本分支修改不自动部署。

103 重试暴露的起步问题已在离线弱响应模型复现：滚动重规划不能反复从近零实测速度重启加速。新模式继续使用既有已验轨迹的时序衔接，保持原接入误差和实测制动验收。终点先用独立朝向趋势决定发出制动，再用持续零命令窗口验收停稳；不能反过来等零命令证据才允许发零命令。合成死区回归不作为实车速度/角速度边界。

## PA002 修复（2026-11-27）

以 `feat/t01-continuity-20261127@eac241d` 为基础，修复近障起步、旧转向后段反复失败及后台求解接续。正常求解预算140 ms，困难场景在现有异步线程中最多继续600 ms；旧引导单次尝试最多35 ms，失败后给新搜索留出预算。迟到的已求解几何按当前实测状态重新分速和验收，不播放旧时间轴。已有轨迹仍安全有效时继续执行，观测失效或没有可验制动后备时保留停车保护。

PA002 订阅 `/wheel_status`（`yy_msgs/WheelFbArray`），左右轮前进为正，±0.001 m/s 视为零；位姿和角速度仍来自融合定位。沿用已有 `heading_recovery` 参数，对原地转向无响应提供有界命令补偿；目标朝向、真实姿态、车体扫掠、运动硬限制及0.025 rad最终验收保持独立。完整测试入口和场景见 [test/README.md](test/README.md)。

## 前一版 PA002 修改（2026-11-26）

本轮在 `0ab3692` 终点修复版上取消PA002实时静态精细点的30 cm底图邻近删除，保留同帧有效测点进入原有局部、扫掠及制动检查；规划、减速、跟踪、5 cm硬余量、配置字段和接口不变。原 `static_map_distance` 配置字段保留兼容，不再用于PA002精细点过滤。此次本地编译及单项节点回归通过，尚未实机复验。

最终目标的接近、减速、原地定向和停车保持使用同一目标。停车误差满足已有0.15 m位置容差及预测制动检查后，旋转始终追用户指定朝向；最终精修及到达判断采用不大于0.025 rad的朝向误差。确认到达后持续输出零指令，不因同任务参考刷新重新接近。停转后位置持续超出容差时报告BLOCKED并制动等待新任务，不自动补位；全局后台参考刷新不会重新启动该终点动作。

本轮仅调整PA002，保留PA001、ROS接口、配置字段、依赖和原PCT/SCAN数值核心。已完成本地编译、29项针对性检查及一轮模拟延迟的接近后180°定向短闭环；这些结果不等于实机已验证。当前参数与部署说明见 [deployment/README.md](deployment/README.md)，后文历史更新仅用于追溯。

## 按 SN 选择车型

只需在 `bringup/config/planning/robot.yaml` 顶部配置 `robot_type`。车端有 `T01_SN` 时自动识别型号；无 SN 的 x86 使用文件中的 `robot_type`：

| 身份 | robot.yaml 中的位置 | 默认模型与高度 |
|---|---|---|
| `T01PA002*`／`robot_type: T01PA002` | `robots.T01PA002` | 差速；必需 `base_footprint` TF |
| `T01PA001*`／`robot_type: T01PA001` | `robots.T01PA001` | 原阿克曼参数及原高度 |

两个节点始终读取同一个 `robot.yaml`，launch 只传入选定的 `robot_type`。`robots` 中是两套独立、完整的参数，型号对应的模型和约束全部放在一起，不继承另一套的任何值。感知车身过滤、离线地图与规划工具也读取同一型号的完整参数。标定资源的完整 ID 仍由 `sensors/calibration.yaml` 选择。

差速参考点为 `base_link` 的水平投影，不使用阿克曼后轴偏移、前轮角估计、最小转弯半径或角速度补偿。原地转向也检查车身角点扫掠、角速度、角加减速度和制动尾段。本分支配套PA002模板的线速度发令上限与局部巡航上限为1.0 m/s，角速度上限为0.8 rad/s；实际值仍从公司现有活动配置读取。局部 `trajectory_speed` 可进一步降低巡航速度及加减速度。差速当前规划前进及原地转向，后退实测状态仅用于外推与安全制动。静止定位若产生小幅负向速度，候选先保留原始起点并按约束刹停，再计算前进或转向；制动前缀同样经过碰撞检查，不把实测速度直接改为零。

手动模式持续计算局部预览；按对应 SN 选择的启动/接管键只控制执行授权。差速近终点继续规划到正常位置容差，不使用阿克曼的“剩余不足 0.3 m、附近 0.5 m 就算到达”规则。

PA002 换轨从实测位姿、带符号线角速度和上一发布指令预测原跟踪器的实际运动，检查完整扫掠与制动。删除固定0.04 m/s、0.07 rad/s速度差拒绝及首次起步特例；延续已验收参考的速度剖面，负速包含真实恢复时间。时效、位姿、跟踪偏差、车体与动态预测期限仍检查。PA001 沿用原换轨条件。

控制器始终跟随候选参考，实测运动预测仅用于碰撞验收及 RViz 显示，不能把预测首点的实测速度再次当作控制目标。未来状态推算也沿用同一控制参考；已验收运动时段结束后改用零速目标受限停车，复查旧轨迹不能延长该时段。停车预测同时考虑上一条命令尚未归零的运动，不把实测静止直接当成零停车距离。运行日志每秒记录实测、参考和发令 v/w 及航向补偿，供排查实际底盘响应。

```bash
# 离线工具显式选择相同车型；不改变默认阿克曼命令。
ros2 run global_planning plan_test --config src/bringup/config/planning --maps resource/pncmaps --robot-type T01PA002 --start 0,0,3.14159 --goal 2,0
# 在 x86 构建测试，执行数值约束、角点碰撞、转向制动及阿克曼回归检查。
colcon build --packages-select local_planning --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select local_planning --event-handlers console_direct+
# 本机隔离域的真实导航节点与消息桥：模拟 0/150/300 ms 执行延迟及反馈噪声，验证原地转向、到点和 PA001 兼容。
python3 src/planning/test/test_sn_height.py -v
# 同帧精检、坏帧回退和碰撞快照；只在本机隔离域运行。
python3 src/planning/test/test_fine_obstacles.py -v
```
规划与 bringup、interfaces、tools 配套编译；运行配置和资源不再存放于规划包内。

## 结构

- `global_planning/`：global_node；`map.h`（规划地图）、`robot_model.h`（阿克曼车辆模型、碰撞、可停车判定）、`pct.h`（混合 A* + 平滑）；`tools/build_map`、`tools/plan_test`。
- `local_planning/`：local_node；`local_map.h`（障碍快照：固有障碍、实时静态点、实时动态框）、`scan.h`（横向偏移规划 + SCAN 后备）、`vehicle.h`（阿克曼运动学与约束检查）、`trajectory.h`、`tracker.h`（原版跟踪律）。`src/scan/` 为移植的 SCAN 数值核心（Apache-2.0，见其 LICENSE/NOTICE）。
- `bringup/config/planning/`：`robot.yaml`（车辆参数）、`global.yaml`、`local.yaml`，由 bringup 安装；`resource/pncmaps/`：`ground.pcd`、`obstacles.pcd` → `map.yaml + map.bin`（`build_map` 生成），资源独立部署。

## 接口

| 方向 | 话题 | 说明 |
|---|---|---|
| 输入 | `/fusion_odom` | 沿用 Super-LIO `/lio/odom`：IMU 在 world 中的位姿、world 系线速度；补充 IMU 系角速度 |
| 输入 | `/goal_pose` | PA001沿用原main的位置目标；PA002校验四元数并保留箭头朝向，重规划保持相同朝向 |
| 输入 | `/navigation/enabled` | 手柄协调器；00001 用 A/B 开始/接管，00003 及其他 SN 保留 Start/Back |
| 输入 | `/map_builder/static_clusters_above_ground` + `/map_builder/static_obstacles` | 实时静态点（`PointCloud2`）+ 同一时间戳的框数组（只用 `observation_valid`）。去掉地图已有的点后避让；作废帧沿用上一次，但超过 2 s 没有有效帧就清除（防止人走后留下"幽灵障碍"）。**必需**（`require_static_perception: true`）：连续 2 s 没有有效帧就停车等待 |
| 输入 | `/map_builder/dynamic_obstacles` | 实时动态框（`mapping_interfaces/ObstacleArray`，带速度），非 world 时经 TF 转换。**可选**：没有、无效或过期都按无动态障碍行驶 |
| 输出 | `/cmd_vel` | 独立入口默认值；整机 PA002 重映射为 `/planning/cmd_vel`，50 Hz，linear.x 为前进速度，angular.z 为横摆角速度 |
| 输出 | `/planning/global_path`、`/planning/local_trajectory`（完整局部参考）、`/planning/local_motion`（已验收短段）、`/planning/local_heading`（朝向箭头）、`/planning/local_obstacles`、`/planning/map`、`/planning/parking_area` | 显示 |
| 输出 | `/global_planning/status`（JSON）、`/local_planning/status`（`planning_interfaces/LocalStatus`） | 状态 |

整机 PA002 经 bringup 的 `t01_velocity_bridge` 把内部速度转换为 `/vel_cmd`（`yy_msgs/Twist`），携带导航来源 `source="1"`、默认优先级 10，单位和转向符号保持不变。启动键使用已有目标重规划并开启执行，接管键使新速度出口清零；手动预览不会发运动命令。阿克曼仍走原 LCM 桥。运控模块需配套实现新版契约，导航不直接生成电机关节指令。

服务：`/global_node/replan`、`/global_node/cancel`。

规划和手柄协调器统一订阅 `/fusion_odom`，通过 bringup 的 `odom_topic` 可重映射。原始定位保持 IMU 原点和 world 系线速度，与 Super-LIO 的业务约定一致；不是车体系线速度。两个规划节点复用 `global_planning/odometry.h`，按安装 TF 将位姿换算到 `base_link`，补偿转动时 IMU→底盘偏移的速度，再转到车体系。手柄协调器使用同一安装关系转换位姿。`child_frame_id` 使用 `imuMain_link`；旧 Super-LIO 留空时按外置 IMU `imuMain_link` 处理；已有 `world/base_link` 里程计继续直接接入。TF 缺失或定位过期时拒绝刷新定位，不写死安装高度，也不改原始定位消息。

安装本次 planning 和 bringup 后，可运行 `python3 test/test_fusion_odometry.py -v`。测试在独立本机 DDS 域使用临时平地及模拟定位，启动真实规划节点和手柄协调器；不启动底盘桥，覆盖新旧话题隔离、路径生成、手动移位重规划、定位超时与话题重映射。

```bash
# source ROS 环境后，独立验证两节点共用的坐标转换及安装偏移速度补偿。
cmake -S test/odometry -B /tmp/planning-odometry-test
cmake --build /tmp/planning-odometry-test
ctest --test-dir /tmp/planning-odometry-test --output-on-failure
```

依赖：ROS 2 Humble、PCL、yaml-cpp、OpenSSL、Eigen3、tf2_ros、visualization_msgs（不再需要 GTSAM、osqp）。

**消息包**：`planning_interfaces`（`LocalStatus`）和 `mapping_interfaces`（感知障碍框，字段以 local_mapping 为准）都在 shared/interfaces 仓库。`mapping_interfaces` 已从 mapping 仓库移出（mapping main `bc43a61` 起），shared/interfaces 是唯一来源。

## 实机：拉取、编译、测试、复原

全部在实车 ROS 工作空间根目录（`.release/` 所在目录）执行。`.release/` 从不修改，新版本编译到 `.yanfg/`，复原不需要重新编译。
第一次时 planning 仓库还在旧分支上，先手动拉一次本分支拿到脚本：

```bash
cd <工作空间根目录>
PLANNING=<planning 仓库路径>                      # 例如 src/planning
git -C $PLANNING fetch origin Yanfg-planning
git -C $PLANNING show origin/Yanfg-planning:tools/robot.sh > /tmp/robot.sh
bash /tmp/robot.sh setup                          # 记录三个仓库原分支 → 切到 Yanfg-planning → 编译到 .yanfg/
```

之后统一使用仓库里的脚本：

```bash
bash $PLANNING/tools/robot.sh update      # 本地推送新提交后：三个仓库 pull + 重新编译
bash $PLANNING/tools/robot.sh dry-run     # 整机启动，底盘桥只打印不下发（第一次先看输出）
bash $PLANNING/tools/robot.sh run         # 整机启动，实际测试
bash $PLANNING/tools/robot.sh record      # 另开终端录包，Ctrl+C 结束，包在 bags/
bash $PLANNING/tools/robot.sh restore     # 测完复原：三个仓库切回原分支
```

复原后，新终端只 `source .release/install/setup.bash`（不要 source `.yanfg`）即为原版本。若之前测试过 planning-11-09 且还没回退，先按该分支旧 README 用 `.planning-11-09/rollback.env` 回退。

测试操作：RViz 中先用 2D Pose Estimate 让定位对齐，确认定位点云与规划地图（`/planning/map`）重合 → 2D Goal Pose 选目标（手动模式下只规划不行驶）→ 按对应 SN 的启动键开始导航 → 接管键交还手动控制。
建议顺序：同房间短直线与终点停车 → 人工接管 → 单门 → 长路线。

## 地图更新

当前地图为 2026-11-17 清理版：`obstacles.pcd` 从 61,491 点减少为 60,848 点，删除 643 个障碍点；保留点坐标、坐标系、地图范围与 `ground.pcd` 均未改变。`map.yaml`、`map.bin` 已使用当前配置重新生成并通过读回检查。更新时须同步使用本次的 `obstacles.pcd`、`map.yaml`、`map.bin`，保留 resource/pncmaps 中的地面点云。

删除点对应的 189 个 0.1 m 网格都有原始地面观测；完整车体按 36 个朝向检查后，82 个格中心新增至少一个可停朝向，其余位置仍受周边不可通行格或残留障碍限制。这不代表所有删除区域都能停放车辆或已验证任意起终点连通。

后续本地场景统一使用这份地图；录包回放中的实时静态点与动态框保持原始数据，不会随底图清理自动删除。本次仅更新固有地图，不包含实时障碍导致的起点冲突修复。

修改 `resource/pncmaps/obstacles.pcd` 或同目录 `ground.pcd` 后重新生成规划地图（本地容器内）：

```bash
ros2 run global_planning build_map --config "$WORKSPACE/src/bringup/config/planning" --maps "$WORKSPACE/resource/pncmaps"  # 显式选中央配置和资源
ros2 run global_planning plan_test --config "$WORKSPACE/src/bringup/config/planning" --maps "$WORKSPACE/resource/pncmaps" --start -36,1.5,0 --goal 5,-2   # 离线检查
```

实测初态略超命令上限时，保留原始 v/w，按加减速度逐步恢复；上限内的轨迹不得自行产生超速，恢复段不得扩大超限。该段运动和停车距离仍完整检查，不能直接裁掉测量速度。

PA002 原地转向同向发令 0.8 s、角速度和姿态均无明显响应时，`local.yaml` 的 `heading_recovery` 每秒最多增加 5° 航向参考，最多附加 10°。这不直接放大速度消息，仍经相同跟踪器、限幅和碰撞验收；有响应后渐退，直行、换向、人工接管或已验收段结束时清除。`max_angle: 0` 可关闭。测试中的死区为模拟条件，不代表真实底盘参数。

RViz 中紫色显示完整局部参考，橙色显示已验收短段；车体上方绿色箭头表示实测朝向，紫色箭头表示参考朝向，原地转向也能看见。参考的远端部分是后续规划意图，发令只使用当下通过安全验收的运动时段。

## 已知限制

- 导航按 `T01_SN` 选择型号；无 SN 的 x86 使用 `planning/robot.yaml` 的 `robot_type`。`T01PA002*` 的全局/局部离地高度来自 `base_link → base_footprint` TF，随升降更新；缺失、超过 0.5 秒未更新或超前超过 0.1 秒的动态 TF 不接入定位、不回退阿克曼高度，沿用既有超时停车流程。全局每轮规划冻结当前高度，局部快照与轨迹同步更新；PA002 使用差速运动学，PA001 保留原阿克曼实现。
- 选择 `T01PA001` 时保留原阿克曼离地高度与行为；无 SN 时必须按 `robot_type` 选择型号，未知型号拒绝启动。新增 TF 不修改原始 `fusion_odom` 消息或资源标定文件。
- 手柄入口同样按身份选择：`T01PA002*` 订阅 SDK 原生 `/joy_stick`，`T01PA001*`/legacy 保留 `/gamepad_status`。两者均为 `sensor_msgs/Joy` 的 8 轴、11 按钮格式：仅完整 SN `T01PA00200001` 使用 A（buttons[0]）启动、B（buttons[1]）接管，Back 由底层用于 recovery；`T01PA00200003` 及其他 SN/未传身份保留 Start（buttons[7]）启动、Back（buttons[6]）接管。键位配置位于 `bringup/config/navigation_mode.yaml`，按完整 SN 精确匹配 `robots`，未匹配时使用 `default`；身份选择沿用 `T01_SN` 优先、标定配置 `robot_id` 次之，不按 IP 或型号前缀选择按键。模式只控制执行：有全局参考且定位、感知有效时，手动模式仍按 `local.yaml` 的 `planner.replan_period` 持续计算并显示局部预览（默认 0.2 s，即 5 Hz），发布的导航速度为零；按启动键后使用新全局路径开始执行，旧预览不能直接接管。手柄输入超时停止执行但继续预览；定位/静态感知失效清除旧预览并提示原因。
- PA001沿用原main的前进、终点判定及换轨流程。PA002支持前进与原地旋转，保留用户终点朝向；新参考从实测运动状态验收接续，不要求每次刷新先停车。
- PA001保留原main的终点附近停车规则。PA002到达须满足位置、用户朝向、停稳与安全验收，不采用0.5 m附近停车成功规则；当前终点流程见本文顶部。
- local_node 每 5 s 打印一行感知统计（静态、动态有效帧数和作废原因），实车先看这行判断感知是否正常。
- 本地测试配置：实际运动规划半径下限 `2.0 m`；`yaw_rate_gain=0.70` 按11月16日录包持续转弯段作临时指令换算，原始指令半径边界 `command_min_turning_radius=1.30 m` 单独保留。两者不混用，配置校验确保规划最大曲率经换算仍在指令边界内。这不是机械极限标定，也未新增时间延迟补偿；更换底盘或修改底盘桥后需重新标定。
- 规划配置由 bringup 统一维护；修改 `robot.yaml` 后重新启动规划节点。部署环境修改活动 config，源码开发环境修改 bringup/config/planning。
- 实时动态障碍按感知给的速度匀速预测；动态感知故障时按无动态障碍行驶。实时静态感知故障时停车等待。RViz 中查看 `/planning/local_obstacles`（红色动态框、橙色实时静态点）。
- 感知输出应为 `world`（`full_robot.launch.py` 中 `use_backend_correction: false`）；若为 `map`，与定位的 `world` 可能有偏差。
- 停住的人按与墙相同的 `safety_margin` 避让。
- 固有点、实时静态点与动态框统一使用 `robot.yaml` 的车体安全余量；动态框不重复扩大尺寸。已知速度仍在最多 2.5 s 内匀速预测位置，速度未知时不虚构运动。
- 回归预览仅检查静态几何，不下发执行，也不要求在远期动态目标前长期驻车。通过某一条回归曲线不等于保证所有未来感知变化下都能回归。
- 原路线受阻时，偏移曲线按当前速度和转向速率选过渡长度；必要时把短减速准备段包含在同一条主动轨迹内。起点保留实测速度、转角，完整曲线重新分配时间并通过原有准入后才接管；不能用修改起速或直接发减速命令代替验收。
- 回归与保持偏移共同评分，当前观测的实时障碍净空也参与软评分；此距离场不代表未来净空，最终碰撞准入仍按轨迹时刻预测检查。
- `build_map` 与运行时使用同一车底净空筛选障碍；只在完整平滑邻域内修正小于净空的单格地面毛刺或缺测，原始障碍点全部保留。改规则后需要重新生成地图。
- 全局不知道实时障碍：长期堵路时重规划可能给出同一条路。
- 恢复规划保留移动期估计的起始转角，停车与零速指令不表示车轮已回正；没有实际前轮反馈时日志明确区分估计与初始假设。全局与局部均检查完整车体及同一安全余量，起点侵入时不再全局单方面放宽。
- 停稳后连续局部失败会通过已有 `/global_node/replan` 提前刷新参考，清除失败热启动但保留当前状态。30秒阻塞或一次全局失败不会删除目标，导航模式按5～10秒低频恢复；取消或到达才结束任务。既有 `max_replan_attempts` 控制转入较慢重试的门槛，不再表示放弃目标；手动模式不做后台恢复，显式预览请求保持可用。
- 局部截取执行/预览参考时保留相邻原始全局点，避免线性插值 base_link 后再换算后轴产生假曲率超限；不放宽原有曲率容差。

源码及安装包不再包含 maps/config 副本；测试也从 bringup 配置和临时资源生成地图。

近车精检：静态点使用 `/map_builder/static_occupied_points`，速度未知的新增物通过 `/map_builder/dynamic_occupied_points` 与同帧动态数组配对；点云 label 对应该数组下标。完整有效数据使用真实测点，框只粗筛；缺失、损坏或已知运动目标仍保留框检查。距离场、轨迹和发令准入一致。`/planning/collision_debug` 保留失败位姿、5 cm 安全包络、实际阻挡点/框与 cluster_id 五秒，RViz 提供近车检查视图。时域预算本次保持原样。


## 2026-11-25 双车型基础版本合并

现有 `global_node`、`local_node` 名称、ROS话题/消息/QoS、服务及配置字段保持一致。启动入口从原 `config_dir` 的robot.yaml及现有robot_type/T01_SN选择车型，将原始ROS参数和重映射原样交给同一进程中的对应实现。内部可执行文件不作为新的业务接口，运行节点仍为原名称。

| 车型 | 代码 | 地图 | 行为范围 |
| --- | --- | --- | --- |
| T01PA001 | 原main的global_planning/src、local_planning/src | 原map.yaml/map.bin及PCD流程 | 保留原阿克曼限制、跟踪及近场碰撞快照 |
| T01PA002 | 两个规划包各自t01/目录 | 原配置指定的ground.pcd、obstacles.pcd，内存建车型索引 | 保留已验证PCT/SCAN、原地转向、动态侧绕及连续接续 |

main原离线build_map/plan_test、数值检查、精检及碰撞标记测试保留；PA002代码迁移只改变源码位置与构建目标，不重新编写算法或合并车型约束。`deployment/`仅提供此前确认的参数模板，不自动安装或覆盖活动配置；没有新增字段。

基础版仍存在待排查场景，不表示全部问题已解决。此前ARM包20261125T010801Z是合并前的PA002单车型版本；本次兼容合并需重新编译后用于部署，不能以旧包证明双车型兼容。


合并验证：独立x86 Release编译通过；原main的30项运动测试和1项碰撞标记测试通过；PA002公司接口检查通过；6项型号/SN/参数重映射检查通过；持续−0.06 m/s合成反馈偏差的起步闭环通过。两种车型运行程序分别链接各自核心库。PA001仅统一既有SN选型优先级，其规划与控制算法保持main原实现；合并基线的PA002 21份运行源文件（其中7份相同工具/数学文件直接共用main现有文件）曾与4250927逐字节相同；后续更新见下节。以上为本地检查，本轮未操作机器人。

## PA002终点朝向与停车恢复更新

2026-11-25 同步本地 `robot_navigation_20261118@b91e3c1`，仅替换T01目录的global_node.cpp、local_node.cpp。PA001、数值核心、配置、模型和安全包络不变。PA002接收有效目标四元数并贯穿重规划；短暂接入不再清零失败计时，安全执行产生位姿进展后才确认恢复。重新搜索不再等待反馈速度近零，同目标刷新保留仍安全的旧轨；运动始终通过既有接续、碰撞和制动检查。

本地针对性检查通过不代表原录包全部停车已消除：后段已有固定地图与安全包络相交，且位姿和速度反馈不一致，相关保护保留。

## 终点阶段切换与转向反馈修正

2026-11-25 同步本地 `711a6a7`。仅在实测位置、前方剩余参考弧和受限制动停点都满足已有位置容差时，交给既有最终旋转规划；避免为几厘米末段反复重建接近方向。删除微小反号角速度就将旋转目标压零的门槛，仍保留实际过零制动、限幅和碰撞验收。末端日志补充目标距离、朝向误差、实测/发令线角速度和执行许可。配置、到达容差和PA001不变；实机全部停转原因尚需试验确认。
