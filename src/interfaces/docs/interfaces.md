# interface 说明

已上线的感知 topic、`PointCloud2` 扩展字段、QoS 与坐标约定见 [感知接口契约](perception.md)。下方的通用 `Detection.msg`、`Obstacle.msg` 和命名规划表不代表目前有对应发布者。

## robot_interfaces/msg — Topic 消息（17 个）

### 机器人状态类

**JointState.msg** — 关节状态（编码器反馈）
```
std_msgs/Header header
string[] name
float64[] position
float64[] velocity
float64[] effort
```

**JointCommand.msg** — 关节目标指令（发往控制器）
```
std_msgs/Header header
string[] name
float64[] position
float64[] velocity
float64[] effort
uint8[] mode
```

**ImuState.msg** — IMU 状态
```
std_msgs/Header header
geometry_msgs/Quaternion orientation
geometry_msgs/Vector3 angular_velocity
geometry_msgs/Vector3 linear_acceleration
```

**ContactState.msg** — 足底接触状态
```
std_msgs/Header header
bool left_foot_contact
bool right_foot_contact
float64 left_foot_force
float64 right_foot_force
```

**RobotState.msg** — 整机状态（状态估计输出，WBC 输入）
```
std_msgs/Header header
geometry_msgs/Pose base_pose
geometry_msgs/Twist base_twist
JointState joints
ContactState contact
```

**RobotHealth.msg** — 健康状态（health_monitor 输出）
```
uint8 OK=0
uint8 WARN=1
uint8 ERROR=2
uint8 CRITICAL=3
std_msgs/Header header
uint8 level
string message
string[] faulty_components
```

### 感知类

**Detection.msg** — 目标检测结果
```
std_msgs/Header header
string label
float32 confidence
geometry_msgs/Point position
geometry_msgs/Vector3 size
```

**Obstacle.msg** — 障碍物
```
std_msgs/Header header
geometry_msgs/Point position
geometry_msgs/Vector3 size
float32 confidence
```

`Detection.msg` 和 `Obstacle.msg` 仍是预留类型。二维物体和楼梯使用 `ObjectSegmentationArray`。

### 定位/里程计类

**RobotPose.msg** — 定位位姿（带协方差）
```
std_msgs/Header header
geometry_msgs/Pose pose
float64[36] covariance
```

**Odometry.msg** — 里程计
```
std_msgs/Header header
geometry_msgs/Pose pose
geometry_msgs/Twist twist
```

### 规划/运动类

**Path.msg** — 路径
```
std_msgs/Header header
geometry_msgs/PoseStamped[] poses
```

**Footstep.msg** — 单步落足点（LEFT/RIGHT 常量区分左右脚）
```
uint8 LEFT=0
uint8 RIGHT=1
std_msgs/Header header
uint8 foot
geometry_msgs/Pose pose
float64 step_duration
```

**FootstepSequence.msg** — 落足点序列
```
std_msgs/Header header
Footstep[] steps
```

**Trajectory.msg** — 全身轨迹（轨迹生成器输出，WBC 输入）
```
std_msgs/Header header
float64[] time
geometry_msgs/Pose[] left_foot
geometry_msgs/Pose[] right_foot
geometry_msgs/Point[] com
geometry_msgs/Pose[] torso
```

**MotionCommand.msg** — 动作指令
```
std_msgs/Header header
string motion_name
float64 speed_scale
float64 duration
```

**LocomotionMode.msg** — 运动模态（台阶识别结果 → 轮式/双足）
```
uint8 WHEEL_DIFF=0
uint8 BIPED=1
std_msgs/Header header
uint8 mode
```

**VelocityCommand.msg** — 运动速度指令（控制侧最终输出，v=线速度 w=角速度）
```
uint8 WHEEL_DIFF=0
uint8 BIPED=1
std_msgs/Header header
uint8 mode
float64 v
float64 w
```

## robot_interfaces/srv — Service（7 个）

格式：请求字段 `---` 响应字段。

导航状态复用 `planning_interfaces/LocalStatus` 的原有state/reason/path_stamp，并附加就绪、输入有效性、导航激活、路线障碍、动态障碍、可执行轨迹、停稳摘要。消费者据此判断语音，不解析中文reason。`RobotHealth`也用于1Hz `/localization/health`，只有新鲜的地图绝对校正才标记OK。接口有更新时，各消费者须统一重编译部署。

**SetRobotMode.srv** — 切换机器人模式（IDLE/STAND/WALK...）
```
string mode
---
bool success
string message
```

**ResetRobot.srv** — 复位（可分模块复位）
```
bool reset_estimation
bool reset_planning
bool reset_control
---
bool success
string message
```

**EnableMotors.srv / DisableMotors.srv** — 电机使能/下电（空数组=全部关节）
```
string[] joint_names
---
bool success
string message
```

**StartMapping.srv** — 开始建图
```
string map_name
---
bool success
string message
```

**StopMapping.srv** — 停止建图（可选择保存）
```
bool save_map
string map_name
---
bool success
string message
```

**ClearFault.srv** — 清除故障
```
string fault_code
---
bool success
string message
```

## yy_msgs/srv — SDK语音服务

**AudioService.srv** — 导航语音请求，默认服务地址 `/audioService`。请求含 `request_source`、`text`、`mode`（0单次/1持续）和 `priority`（0～100，导航默认10）；响应 `result_code` 为 `OK=0`、`REJECTED=1`、`FAILED=2`。`OK`只表示受理，空text会停止所有音频，因此导航关闭某条文案时不会发送空请求。类型文件必须大写开头，使用 `yy_msgs/srv/AudioService`。 服务端为车上的 `patchd_io`。仅话题发现中出现服务名不能证明有服务端，需要核对服务端请求reader和响应writer。

## robot_interfaces/action — Action（4 个）

格式：Goal `---` Result `---` Feedback。

**Walk.action** — 行走（给定速度指令，反馈已走距离）
```
float32 vx
float32 vy
float32 wz
float32 duration
---
bool success
string message
---
float32 distance
string state
```

**Navigate.action** — 导航到目标位姿（反馈剩余距离）
```
geometry_msgs/PoseStamped goal_pose
---
bool success
string message
---
float64 distance_remaining
```

**ExecuteMotion.action** — 执行预定义动作（反馈进度）
```
string motion_name
float64 speed_scale
---
bool success
string message
---
float64 progress
string state
```

**Calibrate.action** — 传感器标定（空数组=全部传感器）
```
string[] sensors
---
bool success
string message
---
string current_sensor
float64 progress
```

## 接口使用方法

**C++ 引用（以 RobotState 为例）：**
```cpp
#include "robot_interfaces/msg/robot_state.hpp"   // 注意头文件是蛇形命名
robot_interfaces::msg::RobotState state;
```

**CMakeLists.txt：**
```cmake
find_package(robot_interfaces REQUIRED)
ament_target_dependencies(${PROJECT_NAME} robot_interfaces)
```

**package.xml：**
```xml
<depend>robot_interfaces</depend>
```

**命令行调试：**
```bash
ros2 topic echo /state/robot
ros2 service call /system/set_mode robot_interfaces/srv/SetRobotMode "{mode: 'STAND'}"
ros2 action send_goal /behavior/walk robot_interfaces/action/Walk "{vx: 0.5, vy: 0.0, wz: 0.0, duration: 10.0}"
```

---

# robot_interfaces/msg — 物体与楼梯实例分割

`ObjectSegmentationArray.msg` 记录当前图像的 header、宽高、`rectified` 和实例数组。每个 `ObjectSegmentation.msg` 有类别名、置信度、像素框、ROI 坐标和二值掩码。楼梯以 `class_name: stairs` 表示，字段与其他类别一致。详细接口见 [perception.md](perception.md)。

# Topic / Service / Action 命名规划

## Topic 一览

### 传感器与底层接口（T01）

频率为设备接口约定，订阅者不会自动重采样。QoS 中括号表示 KEEP_LAST depth；接收端可为同步算法保留更长缓存。

| Topic | ROS 2 消息类型 | 发布频率 | 发布端 QoS |
|---|---|---:|---|
| `/joint_cmd` | `yy_msgs/msg/JointCmdArray` | 500 Hz | best_effort(1) |
| `/joint_status` | `yy_msgs/msg/JointFbArray` | 500 Hz | best_effort(1) |
| `/imu_data` | `sensor_msgs/msg/Imu` | 200 Hz | best_effort(1) |
| `/sys_error` | `yy_msgs/msg/SysState` | 5 Hz | reliable(10) |
| `/lidar_rawdata` | `sensor_msgs/msg/PointCloud2` | 10 Hz | best_effort(1) |
| `/vel_cmd` | `yy_msgs/msg/Twist` | 导航约 50 Hz | reliable(1)，含导航来源 `"1"`、默认优先级 10 |
| `/fusion_odom` | `nav_msgs/msg/Odometry` | 200 Hz | best_effort(1) |
| `/joy_stick` | `sensor_msgs/msg/Joy` | SDK 实际频率 | best_effort(1)，8 轴、11 按钮；T01PA00200001 用 A（0）启动/B（1）接管，Back（6）留给底层 recovery；T01PA00200003 及其他 SN 保留 Start（7）启动/Back（6）接管 |
| `/lidar_imu` | `sensor_msgs/msg/Imu` | 200 Hz | best_effort(1) |
| `/uss_status` | `sensor_msgs/msg/LaserScan` | 10 Hz | best_effort(1) |
| `/rtk/fix` | `sensor_msgs/msg/NavSatFix` | 1 Hz | best_effort(1) |
| `/rtk/velocity` | `geometry_msgs/msg/TwistStamped` | 1 Hz | best_effort(1) |
| `/bms_status` | `sensor_msgs/msg/BatteryState` | 10 Hz | best_effort(1) |

T01 消息以 hfun_contracts `release_V1.0.0` 的 `7c95a3ac` 提交为准；`JointCmd.name` 对应 `JointFb.name`。当前契约未定义旧表中的 `FsmCmd`、`FsmStatus` 或 `JoyStick`，导航不依赖这些自定义类型。整机内部 `/planning/cmd_vel` 仍是 `geometry_msgs/Twist`，由 bringup 在底盘边界补齐来源和优先级。
| `/camera/bottom_dtof/rgbdata/camera_info` | `sensor_msgs/msg/CameraInfo` | 10 Hz | best_effort(1) |
| `/camera/bottom_dtof/rgbdata/image` | `sensor_msgs/msg/Image` | 10 Hz | best_effort(1) |
| `/camera/bottom_dtof/depthdata/camera_info` | `sensor_msgs/msg/CameraInfo` | 10 Hz | best_effort(1) |
| `/camera/bottom_dtof/depthdata/image` | `sensor_msgs/msg/Image` | 10 Hz | best_effort(1) |
| `/camera/bottom_dtof/points` | `sensor_msgs/msg/PointCloud2` | 10 Hz | best_effort(1) |
| `/camera/front_rgb1/rgbdata/image` | `sensor_msgs/msg/Image` | 30 Hz | best_effort(1) |
| `/forwardCamera/camera_info` | `sensor_msgs/msg/CameraInfo` | static_param_pub 启动时一次 | reliable(1)、transient_local |

表中 `front_rgb1` 是设备和旧录包的前向图像接口。视觉算法的实际输入由 resource 内参的 `forwardCamera.image_topic` 选择，当前 T01PA00200001 使用 `/camera/front_rgb/rgbdata/image`。回放旧 bag 时需相应重映射。物体检测输出使用 `/camera/front_rgb/rgbdata/` 前缀。原 S11 的 RGB、深度、内参及点云对应上述 bottom_dtof 接口。
`camera_s11` 和 `camera_1` 仍是兼容已有标定会话的文件键，不再表示必须启动旧 SDK。
项目静态内参使用独立的 `/forwardCamera/camera_info`，保持一次性发布及晚订阅能力，不覆盖设备的 CameraInfo。

Airy 点云须保留 `ring`（UINT16）和 `timestamp`（FLOAT64、秒）；当前接口为 XYZIRT，26 字节/点，偏移分别为 16 和 18。一帧时间跨度约 100 ms。
两路 IMU 均使用 ROS SI 单位；静止加速度模约 9.8 m/s²，不再从 g 重复换算。

表内关节、FSM、速度、融合里程计等接口并不表示项目已有对应业务实现。`FsmCmd`、`FsmStatus`、`JoyStick` 的原始消息定义尚未提供，不根据名称编造字段；接入时需补齐真实定义。

### 状态层（state_estimation）
| Topic                 | 消息类型                      | 发布者            | 订阅者               |
| --------------------- | ----------------------------- | ----------------- | -------------------- |
| `/state/joint`        | robot_interfaces/JointState   | joint_driver      | state_estimator, WBC |
| `/state/contact`      | robot_interfaces/ContactState | contact_estimator | state_estimator, WBC |
| `/state/leg_odometry` | robot_interfaces/Odometry     | leg_odometry      | state_estimator      |
| `/state/robot`        | robot_interfaces/RobotState   | state_estimator   | 运动控制器, behavior |

### 感知层（perception）

下表只列当前节点实际发布的输出；字段、坐标、QoS 和输入 topic 见 [感知接口契约](perception.md)。

| Topic | 消息类型 | 发布者 | 用途 |
|---|---|---|---|
| `/camera/{front,back,left,right}_rgb/rgbdata/image_obj_seg` | `robot_interfaces/msg/ObjectSegmentationArray` | `object_detection/yoloe_segmentation_node` | 物体及楼梯的二维类别、置信度、框和 ROI 实例掩码 |
| `/camera/{front,back,left,right}_rgb/rgbdata/image_segmented` | `sensor_msgs/msg/Image` | `object_detection/yoloe_segmentation_node` | 按需发布物体和楼梯的原图叠加图 |
| `/stairs_detection_3d/points` | `sensor_msgs/msg/PointCloud2` | `stairs_detection_3d/stairs_cloud_splitter` | 命中楼梯 mask 的雷达点 |
| `/terrain/preprocessed`、`/terrain/ground_candidates` | `sensor_msgs/msg/PointCloud2` | `terrain_perception/terrain_perception_node` | 扶正后点云与原始地面候选 |
| `/terrain/ground`、`/terrain/non_ground`、`/terrain/unclassified` | `sensor_msgs/msg/PointCloud2` | 同上 | 地面分割结果 |
| `/terrain/obstacles`、`/terrain/elevation` | `sensor_msgs/msg/PointCloud2` | 同上 | 聚类点及高程网格点 |
| `/terrain/slope`、`/terrain/steps`、`/terrain/pits` | `sensor_msgs/msg/PointCloud2` | 同上 | 地形几何候选 |
| `/terrain/obstacle_boxes` | `visualization_msgs/msg/MarkerArray` | 同上 | 聚类三维框 |
| `/terrain/traversability` | `nav_msgs/msg/OccupancyGrid` | 同上 | 局部通行成本与未知区 |

`/perception/detection`（`robot_interfaces/Detection`）、`/perception/obstacle` 和 `/perception/ground`（`robot_interfaces/Obstacle`）只是既有命名规划，当前这些感知节点不发布它们。

两个 YOLOE 节点共读 `bringup/config/perception/yoloe.yaml` 并共用 resource engine。物体节点仅使用非楼梯文本 1–25，confidence 默认 0.20，类别内 NMS IoU=0.7；ObjectSegmentation 通过 class_name 表示类别，不包含数字 class_id。楼梯使用文本 0 与视觉 26 的并集，当前文本阈值为 0.25、视觉阈值为 0.30。两个节点均默认连续确认 2 帧，发布源帧时间戳和当前帧 mask。

### 定位/建图层
| Topic                | 消息类型                   | 发布者       | 订阅者                       |
| -------------------- | -------------------------- | ------------ | ---------------------------- |
| `/localization/pose` | robot_interfaces/RobotPose | localization | global_planner, behavior     |
| `/mapping/map`       | nav_msgs/OccupancyGrid     | mapping      | global_planner, localization |

### 规划/运动层
| Topic                   | 消息类型              | 发布者         | 订阅者        |
| ----------------------- | --------------------- | -------------- | ------------- |
| `/planning/global_path` | robot_interfaces/Path | global_planner | local_planner |
| `/planning/local_path`  | robot_interfaces/Path | local_planner  | 运动控制器    |

### 控制层（只输出运动指令，不直接控制关节）
| Topic                      | 消息类型                         | 发布者                                   | 订阅者                                   |
| -------------------------- | -------------------------------- | ---------------------------------------- | ---------------------------------------- |
| `/control/locomotion_mode` | robot_interfaces/LocomotionMode  | mode_selector                            | diff_drive_controller, biped_controller  |
| `/control/cmd_vel`         | robot_interfaces/VelocityCommand | diff_drive_controller / biped_controller | 底层执行模块（关节级控制由其他模块负责） |

### 系统层
| Topic            | 消息类型                        | 发布者         | 订阅者                        |
| ---------------- | ------------------------------- | -------------- | ----------------------------- |
| `/system/health` | robot_interfaces/RobotHealth    | health_monitor | system_manager, fault_manager |
| `/safety/state`  | robot_interfaces/RobotHealth    | safety_manager | 运动控制器                    |
| `/diagnostics`   | diagnostic_msgs/DiagnosticArray | diagnostics    | robot_monitor                 |

## Service 一览

| Service                   | 类型                           | 服务端             | 用途                      |
| ------------------------- | ------------------------------ | ------------------ | ------------------------- |
| `/system/set_mode`        | robot_interfaces/SetRobotMode  | system_manager     | 切换 IDLE/STAND/WALK 模式 |
| `/system/reset`           | robot_interfaces/ResetRobot    | system_manager     | 复位估计/规划/控制        |
| `/control/enable_motors`  | robot_interfaces/EnableMotors  | hardware_interface | 电机使能                  |
| `/control/disable_motors` | robot_interfaces/DisableMotors | hardware_interface | 电机下电                  |
| `/mapping/start`          | robot_interfaces/StartMapping  | mapping            | 开始建图                  |
| `/mapping/stop`           | robot_interfaces/StopMapping   | mapping            | 停止并保存建图            |
| `/safety/clear_fault`     | robot_interfaces/ClearFault    | safety_manager     | 清除故障                  |

## Action 一览

| Action                   | 类型                           | 服务端               | 客户端           | 用途           |
| ------------------------ | ------------------------------ | -------------------- | ---------------- | -------------- |
| `/behavior/walk`         | robot_interfaces/Walk          | behavior_manager     | 前端/遥控器      | 速度行走       |
| `/navigate`              | robot_interfaces/Navigate      | behavior_manager     | 前端             | 导航到目标点   |
| `/motion/execute_motion` | robot_interfaces/ExecuteMotion | trajectory_generator | behavior         | 执行预定义动作 |
| `/calibration/calibrate` | robot_interfaces/Calibrate     | calibration          | calibration_tool | 传感器标定     |

---

# 导航实际使用的消息

| 包 | 消息 | Topic | 发布者 → 订阅者 |
| --- | --- | --- | --- |
| `mapping_interfaces` | `ObstacleArray`、`Obstacle` | `/map_builder/static_obstacles`、`/map_builder/dynamic_obstacles`（frame `world`） | local_mapping → local_planning |
| `planning_interfaces` | `LocalStatus` | `/local_planning/status` | local_planning → global_planning |

- `mapping_interfaces` 原在 mapping 仓库，现由本仓库统一提供，字段以感知 local_mapping 为准。
- 旧导航的 `interfaces` 包（`GlobalPath`、`LocalTrajectory`、`DynamicObstacle`、`LocalStatus`）已删除，须与 planning 的 `Yanfg-planning` 一起合并。
