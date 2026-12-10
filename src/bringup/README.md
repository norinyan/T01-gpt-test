# bringup：整机启动

103 的轮式反馈/停稳/响应预测在 `config/planning/wheelmode.yaml` 按完整 SN 配置；导航启动器把与按键相同的身份传给 PA002 局部规划。仅 `T01PA00200001` 启用，`00003` 保留原行为。巡航与加速度仍由 `planning/local.yaml` 配置为 1.0 m/s、0.15 m/s²；实验的 0.20/0.05 不写入导航参数。`response_delay` 尚未标定，默认 0；标定后跟踪提前发令并预测生效时状态，接续和安全制动检查同步使用命令历史，不修改接续容差。

`minimum_driving_speed: 0.16` 为 103 的平移参考速度下界，严格高于现场约 0.15 m/s 的持续驱动门槛。每段曲率、角速度（最多 0.8 rad/s）和角加速度（最多 0.30 rad/s²）必须同时满足；低速只用于连续起步、制动，原地转向线速为零。不可驱动的急弯需重规划或停稳转向后前进，不能靠抬高输出速度改变原曲率。实际到达仍验收原目标 10 cm / 2°。部署需同时更新局部规划二进制和此配置；字段缺失或为 0 时兼容原行为，107 不启用。

103 定向后位置超差的微调也使用此门槛，以实际位移结束并锁定制动，保留 20 cm 范围及完整制动扫掠检查；空间不足、持续阻挡或无响应超时则 BLOCKED。107 保持原 0.10 m/s 微调，未增加独立速度 PI 增益。

`ros2 launch bringup full_robot.launch.py` 启动定位、地图差分及局部障碍识别、四路视觉检测与左右测距、导航、静态 TF、模式协调器、按车型选择的底盘速度桥和 RViz。
演练时加 `control_dry_run:=true`，底盘桥只打印不下发。

## 视觉物体与楼梯检测

```bash
ros2 launch bringup perception.launch.py
```

该入口启动统一的 `yoloe_segmentation` 和下游 `stairs_cloud_splitter`。YOLOE 使用 `config/perception/yoloe.yaml` 的 `yoloe_segmentation` 参数节，加载 `resource/models/object_detection/best.onnx` 对应的 engine。一次前向推理同时得到物体文本及楼梯文本和视觉分数，所有文本使用 `confidence: 0.20`，楼梯视觉使用 `visual_confidence: 0.30`。两路楼梯候选取并集后统一为 `stairs`，与其他物体共用类别内 NMS（IoU 0.7，最多保留 300 个）和连续两帧确认。

四路检测话题为 `/camera/{front,back,left,right}_rgb/rgbdata/image_obj_seg`，类型是 `robot_interfaces/msg/ObjectSegmentationArray`。原有叠加图由同一节点按需发布。在 RViz 添加 Image 并选择 `/camera/front_rgb/rgbdata/image_segmented` 可查看物体和楼梯的 mask。

图像和 CameraInfo 分别从 resource 的 forwardCamera、backCamera、leftCamera、rightCamera 读取。`config/perception/yoloe.yaml` 中 front/back 的 rate_hz 默认 10.0、left/right 默认 5.0，允许 0 < rate_hz ≤ 10；按频率主动 take 最新图像，不逐帧反序列化高频输入。四路共用模型并独立保存标定及连续帧状态。楼梯 3D 节点仍从前视检测话题读取 `class_name == "stairs"` 的掩码，根据同一台机器人的内外参与 `/lidar_rawdata` 配对，发布 `/stairs_detection_3d/points`。整机入口另需 `pncmaps` 和定位地图等资源。详细接口见 [perception.md](../interfaces/docs/perception.md)，模型资源见 [model_tools](../perception/model_tools/README.md)。

## 导航

`launch/navigation.launch.py` 启动 C++ 手柄模式协调器 `navigation_mode_node`、`global_node`、`local_node`（planning 仓库），地图由 global_node 发布。

模式协调器每 20 ms 主动从 DDS 取最新融合里程计，并分批接收动态 TF；每 100 ms 换算底盘位姿并判断是否重规划。原始 `/fusion_odom` 频率不变；静态 TF、手柄按键的逐帧响应和失联保护保留。TF 一批内保留每条父子边的最新状态，避免不同发布者的关节链互相覆盖。

定位适配器以 50 Hz 输出 `world → base_link` 动态 TF，沿用原始采集时间，断流后不重发旧状态。关节 TF 按新反馈约 10 Hz 更新，静态 TF 保持瞬态本地发布；`/tf` 汇总多个发布源，总消息率可超过 50 Hz，验证时应分别检查每条坐标变换。
规划参数统一在 bringup 的 `config/planning/`，launch 将该目录和资源目录传给规划节点。导航消息见 shared/interfaces 的 `planning_interfaces`、`mapping_interfaces`。

导航只需在 `planning/robot.yaml` 顶部配置 `robot_type: T01PA001`（阿克曼）或 `robot_type: T01PA002`（差速）。文件内的 `robots.T01PA001` 和 `robots.T01PA002` 分别保存整套完整参数，没有继承、覆盖或另一份车型文件。车端存在 `T01_SN` 时由 SN 自动识别型号；无 SN 时直接使用 `robot_type`，不再由标定 ID 暗中切换导航型号。未知型号停止启动。标定文件仍按 `sensors/calibration.yaml` 的完整 robot_id 选择。

PA002 仍接 `/joy_stick`，离地高度必须读取 `base_link → base_footprint` TF；PA001／legacy 仍接 `/gamepad_status` 并保留原高度。全局、局部、离线工具及感知车身过滤使用同一份选定参数，不再维护第二份车型 YAML。

PA002 激光感知的高度下限也读取点云采样时刻的 `base_footprint` TF，`config/perception/obstacles.yaml` 的 `lidar.minimum_height_above_footprint: 0.10` 表示支撑面以上10 cm；启动器按车型覆盖 `lidar.use_footprint_height`。上界仍按 `base_link` 的 `marking_height`，其他车型保留 `marking_minimum_height` 的原高度窗。TF缺失/异常时发布无效观测，地面覆盖检查也在支撑面附近进行，不因机身升高而误判地图缺失。输出坐标和障碍消息不变。

`base_footprint` 是按已标定轮心和0.095 m轮半径生成的轮式接地参考面，由原RSP发布，不额外启动TF节点。当前升降反馈仍暂取URDF零位；双足支撑面以后按实际支撑状态更新。这个参考面不能代替远处坡面、台阶的局部地面估计。配置目录各YAML及RViz属性已补用途、单位、参考系和开关说明；重复的RViz属性在文件中首次出现处说明，原参数值保持不变。

bringup 程序和配置通过 `make build` 打包后人工部署。配套的新 Web 部署代码在提交程序版本时，会将旧平铺 `robot.yaml` 迁移为本包中的两套参数结构，并先备份为同目录 `robot.yaml.bak-*`；原手调参数保留在对应型号内，新结构和其他配置不会覆盖。只手工复制 install 不会执行迁移；回退到只识别旧结构的程序时需恢复兼容配置。配置解析和 SSH 排查不直接写入运行配置。

PA002 全局、局部及跟踪控制均支持 `linear.x=0` 时独立旋转，检查完整车身转动扫过区域及旋转制动尾段。线速度发令上限为 1.0 m/s（局部巡航默认 0.4 m/s）、角速度上限为 0.6 rad/s，线加/减速度 0.3/0.5 m/s²，角加/减速度 0.4/0.6 rad/s²；这些是保守测试值，实际能力需实车确认。T01 速度桥使用新 ROS 契约，不套阿克曼半径、0.7 角速度增益或 LCM 转向符号。

整机 PA002 控制链为：`local_node → /planning/cmd_vel`（`geometry_msgs/Twist`）`→ t01_velocity_bridge → /vel_cmd`（`yy_msgs/Twist`）。来源固定为字符串 `"1"`（导航），优先级默认 10；配置在 `config/control/t01_velocity.yaml`，速度硬上限复用 `planning/robot.yaml`。桥保留 m/s、rad/s 和角速度符号，非法或超限输入清零，输入中断超过 0.5 s 发送一次零速度；运控端仍需自己的失联保护。接收端须使用同版 `hfun_contracts`，没有 `/vel_cmd` 订阅者时给出提示，不向旧 `/cmd_vel` 接口回退。

有局部预览不代表执行：按对应 SN 的启动键后，根据缓存目标重新规划才开始输出运动命令；人工接管后清零并继续预览。原阿克曼保持 `/cmd_vel → ROS2LCMBridge → NAVIGATION_CHANNEL`。整机参数 `control_dry_run:=true`（旧 `lcm_bridge_dry_run` 保留为兼容别名） 同时对两类桥生效；T01 演练只产生私有规划速度，不创建 `/vel_cmd` 发布者。

PA002 原地转向无反馈时可由 `config/planning/local.yaml` 的 `heading_recovery` 逐步扩大航向参考；默认等待 0.8 s，最多附加 10°，有响应后渐退，接管/换向立即清除；`max_angle: 0` 可关闭。命令仍受 `robot.yaml` 和碰撞检查限制。

手动模式仍按 `local.yaml` 的 `replan_period`（默认 5 Hz）计算并显示局部预览，导航命令为零；启动键从当前位置刷新路径并执行，接管键立即交还人工控制。启动器优先读取 `T01_SN`，未设置时读取 `sensors/calibration.yaml` 的完整 `robot_id`，并从 `config/navigation_mode.yaml` 的 `robots` 按完整 SN 精确选取键位，未匹配时使用 `default`，再传给协调器：

| 完整 SN | 启动导航 | 人工接管 |
|---|---|---|
| `T01PA00200001`（103） | A（buttons[0]） | B（buttons[1]） |
| `T01PA00200003`（107）及其他 SN/未传身份 | Start（buttons[7]） | Back（buttons[6]） |

仅 `T01PA00200001` 将 Back 留给底层 recovery，Start 不再用于导航启动。两套映射均保留接管优先、释放后再按启动键、失联停车与晚到应答保护。配置值使用 SDK `Joy.buttons` 的整数下标 `0~10`，支持全部 11 个按钮；已确认 A=0、B=1、Back=6、Start=7，其他实体按键按对应手柄 SDK 编号填写。启动键与接管键必须不同；越界、非整数或相同键位在启动前报错。新增同型号机器人时只需在 `robots` 下添加完整 SN 与两个按钮下标。独立运行协调器可传入 `start_button`、`manual_button` 参数，未传时保留 Start/Back。

两个规划节点及手柄协调器统一订阅 `/fusion_odom`（`nav_msgs/Odometry`）；`navigation.launch.py` 的 `odom_topic` 可重映射到其他话题。原始消息沿用 Super-LIO 的 IMU 位姿、world 系线速度，并提供 IMU 系角速度。接收端通过现有安装 TF 转到底盘原点，规划内部继续使用 `world/base_link` 位姿和车体系速度；手柄协调器同步转换位姿。旧消息未填写 child 时按 `imuMain_link` 处理，TF 未就绪时不使用该位姿。

## 定位

`launch/localization.launch.py` 启动 `fusion_loc/localization_node`，默认将已安装的 `config/localization/cfg_fusion_loc.yaml` 作为位置参数传入；可用 `config:=/path/to/config.yaml` 覆盖。`use_sim_time` 直接传给定位节点，整机继续统一转发。运行依赖 localization 仓库包含 `fusion_loc` 的版本，manifest 同步固定对应提交。

定位地图和扫描上下文目录分别读取配置中的 `map_engine.map_path`、`scan_contexts_dir_path`，相对 resource 解析。`T_imu_lidar` 从同一身份的 resource 外参组合/反转得到，前向相机话题从配套内参取得；运行副本覆盖旧配置中重复的矩阵和相机话题，不改写源 YAML。LiDAR、IMU 等原始话题仍由模块配置指定。整机 `map_file` 仅设置感知参考地图，两处地图须保持同一坐标系。

## 局部障碍识别

左右视觉测距由独立的 `visual_obstacle_ranging` 包实现，配置为 `config/perception/visual_obstacles.yaml`，随 `perception.launch.py` 启动。复用左右 YOLOE、去畸变 `/lio/cloud_world` 和原图时刻 TF，默认 5 Hz 测距、2 Hz 拟合局部地面；未新增模型或依赖 `perception_3d` 源码。`/visual_obstacles/dynamic_points`、`markers` 已加入整机 RViz，健康状态为 `/visual_obstacles/health`；两侧的 `dynamic_obstacles` 独立有效，合并数组仅在两侧都有效时发布目标。视觉输出尚未混入规划现有激光输入，距离与限制见[测距说明](../perception/visual_obstacle_ranging/README.md)。

整机通过 `perception_3d/hfun_obstacles.launch.py` 启动地图差分和局部聚类，移除 `local_mapping_node` 的启动。融合定位将已匹配的当前点云发布到 world，bringup 将 `/curr_cloud`、`/global_map` 映射为 `/lio/cloud_world`、`/lio/global_map`。参考地图节点订阅 `/fusion_odom`，按静态安装外参发布唯一的 `world → base_link` TF；感知随后初始化插件，输出静态、动态障碍物。RViz 使用 `/fusion_path` 和 `/fusion_odom`。`map_file` 设置感知地图，默认读取资源中的 `locmaps/static_dense_with_ground.pcd`；`ground_file` 默认取 `pncmaps/ground.pcd`，换地图时须提供同一 world 坐标系的地面 PCD。`global_mapping` 和 `local_mapping` 的算法源码保留，整机不启动它们。

planning 继续订阅 `/map_builder/dynamic_obstacles`（`mapping_interfaces/msg/ObstacleArray`）；`/map_builder/static_obstacles` 同时提供静态框。点云与框使用相同的输入时间戳和 world 坐标，可靠 QoS 深度 1。`observation_valid` 是帧有效性标志：过期、尚无完成坐标转换的观测或机体附近没有参考地面支持时为 false，并清空框；有明确观测且没有新增物时为 true 的空数组。新帧 TF 查询失败时保留上一份完整观测，仍按其原始时间判断过期。速度未知，`velocity_known=false`；动态类按原框架表示地图外新增物，不要求正在运动。

感知按测量时间接受最长 3 秒的观测，预降采样后进行地图分类，静态/新增障碍点云只输出当前帧命中的稀疏体素。原话题、时间戳、分类和障碍框保持一致；`input_voxel_leaf_size`、`output_voxel_leaf_size` 在 `config/perception/obstacles.yaml` 配置。`/map_builder/observation_status` 和每 5 秒日志记录输入年龄、转换、TF、过滤、锁/定时器等待、清理、射线、标记及发布耗时。

精检输入独立于显示稀疏云：`/map_builder/static_occupied_points` 和 `/map_builder/dynamic_occupied_points` 保留输入预降采样后的真实测点，不再用簇内 0.2 m 质心代替。两类精检云与对应 `ObstacleArray` 同帧、同 world 坐标；`label`（uint32）是该帧 obstacles 数组下标，不是跨帧 ID。静态占据由 local.yaml 的 static_points_topic 选择；动态精检通过 dynamic_points_topic 与框配对。标签、点数、坐标范围或时间不一致时按粗框保守处理；正常配对最多等待 50 ms，稍晚到达的同帧精检可以升级当前框，但不会刷新旧观测的时间。速度未知的新增簇用实际占据复核框相交，已知运动速度的目标仍按完整框预测。规划距离场、轨迹准入和发令检查共用同一份占据数据。

planning 的静态、动态障碍保留期均为 3 秒，过期后清理；默认 `require_static_perception: false`，允许缺少障碍物流时按已有地图继续导航。此时无法发现地图外的新障碍；定位、TF、碰撞和运动学检查继续生效。需要断流停车时，将 `config/planning/local.yaml` 的该字段改回 `true`。

融合定位保留现有多线程入口，实时反馈由每帧 IMU 独立传播。地图校正到达后从其测量时刻重播缓存 IMU；`fusion_odom` 的姿态、速度、角速度及时间来自同一份预测快照。旧的二次 RTKF 及其错位协方差提取已移除。`config/localization/cfg_fusion_loc.yaml` 的 `realtime` 设置 IMU 最大间隔和地图校正最大年龄；任一失效时暂停输出，不用当前时间刷新旧状态。现有机器人运行配置会被部署保留，升级时请同步核对以上三个 YAML。

地面支持检查不能完整判断定位质量；完整 bag 曾暴露后半程定位发散，姿态精度和实车导航效果仍需验证。

## RViz

`Collision snapshot (blue body, yellow margin, red obstacle)` 显示 `/planning/collision_debug`：蓝色为失败时的车体，黄色为 5 cm 安全包络，红色为阻挡框/点，绿色为原测点，并标出真实 cluster_id。快照冻结在 world，保留 5 秒后清除；它独立于不断更新的障碍图层。Views 中选择 `Near robot collision inspection` 可切到近车 3 m 视角。轨迹时间预算及 prediction_time 本次按要求保持原值。

使用本仓库 `config/full_robot.rviz`，显示规划地图、全局路线、紫色完整局部参考、橙色已验收运动段和局部规划使用的障碍框。车体上方绿色/紫色箭头分别显示实测/参考朝向，原地旋转也可见。静态聚类为蓝色，动态聚类为黄色；地面参考不完整时仍显示有依据的聚类，但 ObstacleArray.observation_valid 保持 false，不向规划器宣称观测完整。

## 测试

```bash
# 启动描述检查（不启动节点）
python3 test/test_mapping_launch.py
# 编译并 source 安装环境后，验证真实 C++ 进程的两套 SN 按键、失联和晚到应答保护。
python3 test/test_navigation_mode.py -v
```

实际 AGX 整机与车辆测试需在实机执行。

## 配置与资源

x86 使用 `Hfun_Navi/resource/`，ARM 使用执行根目录的 `hfun_runtime/resource/`。资源内容和描述文件都不进入 Git；启动只读取 bringup 的 `config/<模块>/` 及车端同结构运行副本。

```text
resource/
├── calibration/
│   ├── T01PA00100001/    # extrinsics_<ID>.yaml、intrinsics_<ID>.yaml、resource.json
│   ├── T01PA00200001/
│   └── legacy/          # extrinsics.yaml、intrinsics.yaml、resource.json
├── locmaps/             # 定位所需全部文件和 resource.json
├── pncmaps/             # map.yaml/bin、ground.pcd 等和 resource.json
├── scan_context/        # 全部扫描上下文文件和 resource.json
├── visualmaps/
└── models/
    └── object_detection/ # 统一检测使用 best.onnx、best.onnx.json、best.engine
                          # stairs_mask_prompt.npz 为视觉提示导出源
```

用途目录下直接放文件，不再创建版本号或 manual 子目录。`resource.json` 的 `version` 为版本唯一来源；手工资源可留空，表示未知。Web 保存各版本的完整历史快照到执行根目录的 `versions/`，切换用途入口后再更新配置，回退恢复整组旧数据。

| bringup 配置 | 相对 resource 的路径字段 |
|---|---|
| `localization/cfg_fusion_loc.yaml` | `map_engine.map_path: locmaps/static_dense_with_ground.pcd`、`scan_contexts_dir_path: scan_context` |
| `planning/global.yaml` | `map.directory: pncmaps`；各 PNC 文件名相对该目录 |
| `perception/yoloe.yaml` | `yoloe_segmentation.ros__parameters.model` 为 `models/object_detection/best.onnx` |
| `perception/obstacles.yaml` | 省略 map_file 时共用定位地图，也可填写另一相对资源路径 |

模型可使用 `kind: model`、`name: yoloe` 的 `resource.json`。如果车端已有活动配置 `hfun_runtime/config/perception/yoloe.yaml`，更新程序包时同步其中的 `yoloe_segmentation` 参数节。

只在模块配置中选择文件和算法参数，不重复配置版本。地图组件已知版本不一致时只提示；没有版本的手工数据仍可使用。手工切换时替换完整的活动目录和 resource.json；Web 管理的活动入口是目录链接，先移除入口本身，再复制整组文件，历史数据留在部署记录区。文件名改变时修改对应模块配置。version 只标识当前这组文件，切换数据需要替换整组文件。Web 部署自动填写这些路径，保留已有算法参数；缺 YAML 时仍允许先部署，按完成记录补齐 config。

模型默认使用 resource 中的 ONNX 和同目录 .onnx.json，节点沿用现有的目标 GPU engine 准备流程。x86 默认读取源码配置；ARM 从安装前缀找到执行根目录，不依赖源码。HFUN_CONFIG_ROOT、HFUN_RUNTIME_ROOT 可用于测试目录覆盖。

原生源码工作区的 install 或 .release/install 会自动识别同一工作区的 bringup 配置和 resource；加载 ROS 与安装环境后可直接 ros2 launch，不要求设置 Docker 的 WORKSPACE 或测试路径覆盖变量。

模块缺少模型或地图配置、资源文件缺失时直接报错，不会回退到各包的 model/maps 目录。直接运行规划节点需显式传入 bringup 的 config_dir 和解析后的 resource maps_dir；模型节点也必须传入解析后的模型路径。生产入口使用 bringup 的模块 launch 或 full_robot.launch.py。

## 标定配置

`sensors/calibration.yaml` 只需填写 `robot_id`，它与标定文件内的 robot_id、车端 T01_SN 表示同一个机器人身份：

```yaml
# x86 选择这台机器人的 resource 标定；阿克曼可填 T01PA00100001。
robot_id: T01PA00200001
```

- 填写 ID：读取 `resource/calibration/<robot_id>/extrinsics_<robot_id>.yaml` 和同目录的 `intrinsics_<robot_id>.yaml`。
- 留空、写 `robot_id:` 或省略该字段：读取 `resource/calibration/legacy/extrinsics.yaml`、`intrinsics.yaml`。
- 车端有 `T01_SN`：以环境变量为准；空值或格式错误报错，不回退 legacy。阿克曼与 T01 使用同一身份规则。

不再配置重复的 `sn`、`path`、`extrinsics_file`、`intrinsics_file` 或 `auto`。内外参按身份自动配对并校验文件名及内容，缺失或身份错误时停止，不会任意选择其他机器人的文件。

标定版本和 Web 身份只记录在该机器人的 resource.json 中；calibration.yaml 只填 robot_id。Web 切换完整目录，旧数据保存在部署记录区，回退恢复旧目录。升级前的版本子目录仍可读取以支持历史回退。

统一通过 `ros2 launch bringup robot.launch.py` 启动。YAML 作用域决定静态底盘或 RSP 发布方式；T01 由 RSP 独占 TF，C++ 节点发布 CameraInfo。仿真与只读观察见 [extrinsic_visualizer](../calibration/extrinsic_visualizer/README.md)。

融合定位和感知共用该外参：定位生成 `imuMain_link → lidar_link` 的矩阵；感知从已发布的标定 TF 读取雷达安装平移，发布与 IMU 轴向一致的 perception_lidar_level，再组合 fusion_odom 的 world → IMU 实时位姿。感知不读取 Super-LIO 的另一套安装参数。视觉检测及楼梯预览从 resource 内参的 forwardCamera 取得图像/CameraInfo 话题，随机器人身份切换。

## 配置与资源的归属

经常调整的话题、坐标系、机器人参数、地图和模型选择放在 bringup/config；launch 通过 Resources 选取源码配置或运行副本。固定算法示例、旧 EKF 模板和 RViz 文件保留在各自模块。calibration 和 drivers 保留原目录及读取方式，运行时使用的标定结果仍从 resource/calibration 选择。URDF/网格属于程序的结构模型，仍由 robot_description 安装。

主要配置：perception 下的检测、楼梯、障碍物、地形及区域地图引用；localization 下的融合定位和 Super-LIO 运行参数；planning 下的地图、车辆和规划接口；state_estimation 下的诊断话题。配置同时含有算法参数时保留一份完整文件，不额外拆分、叠加另一套配置。固定示例参数不因这次整理而迁移。

程序构建只安装模型准备程序，不读取、导出或携带运行模型。权重、ONNX、配套 JSON、engine 及地图统一在 resource；需要重新导出模型时显式运行感知模块中的导出工具，输入/输出均选择 resource 文件。更新程序包不会覆盖这些数据。CMake 安装时只清理已迁移的配置及地图/模型副本，保留固定模块配置；历史发布归档保持不变。

区域插件的区域 YAML 名称相对 bringup 配置根，PCD 名称相对 resource；示例区域需要先提供对应 locmaps 文件，缺少时明确报错。区域 XML 示例须传 config_root、resource_root、map_file、ground_file；点云编辑工具只需传地图文件。RViz 仍从原模块加载。
