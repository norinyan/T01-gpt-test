# T01 模型与运动学

本包保存 `urdf/T01_20261013.urdf`、38 个 link、37 个 joint、38 个 STL，以及外参校验和 URDF 加载工具。frame 已按约定重命名，关节名、轴、限位、几何和惯性保留 CAD 定义。

每台机器人的标定参数统一放在 `resource/calibration/<SN>/extrinsics_<SN>.yaml`。当前文件为 `extrinsics_T01PA00200001.yaml`（文件位于本地资源目录，不入 Git），本包不再保存标定副本。

`base_link` 与 `imuMain_link` 的原点和轴向完全重合，`base_link → imuMain_link` 为单位变换。原本连接旧 CAD 根系的其他安装段统一改接 imuMain_link，并减去旧 IMU 安装偏移 `[0, -0.000025845, 0.006]` m。源 URDF 的机身几何和质心同步平移，保持机器人实体位置不变。运行时不能通过 YAML 改变既有父系或跨越运动链。YAML 同时记录四元数和固定轴 XYZ RPY 时，四元数优先，RPY 单位为弧度。

当前 YAML 中传感器安装位置使用 CAD 名义参数；Airy 的坐标轴按官方定义修正，未使用 LI-Init 结果。左右轮心关系按 WheelFb 和 IMU 的方向约定修正，见下文。URDF 未定义的 Airy 内置 IMU、S11 相机间外参保留原值，仍由同一发布器添加为固定段。

统一发布入口位于 `static_param_pub`，动态仿真与实车观察入口位于 `extrinsic_visualizer`。详细操作见 [发布说明](../../calibration/static_param_pub/README.md) 和 [可视化说明](../../calibration/extrinsic_visualizer/README.md)。

```bash
# 实车由自身 T01_SN 选择 bringup 参数，发布静态/动态 TF 和 CameraInfo。
ros2 launch bringup robot.launch.py

# 工作站按 bringup/config/sensors/calibration.yaml 的 robot_id 选资源，启动仿真和 RViz。
ros2 launch extrinsic_visualizer visualize_extrinsics.launch.py mode:=auto
```

`robot_state_publisher` 在 PA002 上统一发布 23 段静态 TF（原模型 20 段、Airy/S11 内部固定段和接地系）和 17 段动态 TF。动态输入为标准 `/joint_tf`（`sensor_msgs/msg/JointState`）；`body_up` 单位米，`body_yaw_Joint` 和左右轮等旋转关节单位弧度。自定义 `robot_interfaces/msg/JointState` 需先适配成标准消息。

实车 `bringup robot.launch.py`（整机入口也包含它）仅对 `T01PA002*` 启动 C++ `joint_feedback_node`，将真实 `/joint_status`（`hfun_contracts` 同版本的 `yy_msgs/JointFbArray`）按 `frame_id` 映射为 URDF 关节名，再发布 `/joint_tf`。话题配置位于 `bringup/config/robot/joint_tf.yaml`。转腰、轮子采用非 stale 的有限弧度位置，未在 URDF 中定义的机械臂反馈忽略；不假定数组顺序，也不发布控制指令。

`/joint_tf` 由 `JointFeedback` 适配器发布，是 RSP 的标准输入；`/joint_status` 由底盘 SDK 发布。两者消息类型不同，名称不能直接统一，否则 RSP 无法读取原始反馈并更新动态 TF。

适配器每 50 ms 从 DDS 的深度 1 队列取最新帧，避免原始高频流逐帧触发回调；每 100 ms 转换并发布一次 `/joint_tf`。RSP 随之以约 10 Hz 更新关节动态 TF，发布上限仍为 50 Hz；原始 `/joint_status` 频率不变。输出保留真实采集时间及 stale/时间有效性检查，断流后不重发旧状态。

```bash
# 编译并 source 安装环境后，隔离验证真实 C++ 节点；不发送电机控制。
python3 test/test_joint_feedback.py -v
```

`/joint_tf` 的类型仍为 `sensor_msgs/msg/JointState`；真正的变换由 RSP 发布到 `/tf` 和 `/tf_static`。RSP 的原生 `joint_states` 订阅及手动演示面板已统一重映射。升级部署应补齐新的 `config/robot/joint_tf.yaml`，原有 `joint_states.yaml` 不再读取。

**当前按用户要求，`waist_lift` 暂固定为 URDF 零位 `body_up=0 m`，不将电机弧度直接作为米；这不是实测升降位移，即使该电机标记 stale 也仍使用明确指定的零位假设。** 转腰和轮子的 stale 反馈不更新。整帧过旧（超过 0.5 s）、超前（超过 0.1 s）或重复采集时间不发布，整个反馈流停止后接地 TF 按规划既有时效检查失效。正式接入升降位移前需补齐丝杆/减速比、方向和零位换算。

`T01PA002` 的 `base_footprint` 按两轮同时接地、轮半径 **0.095 m** 自动生成。使用外参覆盖后的轮心安装 Z，在转腰之前的 `waist_lift_link` 下添加固定段，轴向保持与 `base_link` 一致。当前名义参数下，`base_link → base_footprint` 的 Z 为 `-0.32617 + body_up` m（升降零位离地高度 0.32617 m）；转腰、轮子自转不改变此高度，升降状态变化会自动更新。没有真实 `/joint_tf` 时，不伪造零位高度。仅在内存 URDF 中补充这一派生 frame，不修改资源 YAML、原 URDF 或其校验值；阿克曼配置和静态发布方式保持原样。这个 frame 以两轮接地为前提，不估计悬空、倾斜地面或轮胎压缩。

**`imuMain_link → lidar_link` 平移为 `[0.1145,0,0.298]` m，固定轴 RPY 为 `[π,-π/2,0]`。正 Z 平移表示 LiDAR 原点在 IMU 上方 29.8 cm。Airy 的 +Z 沿圆顶方向、+X 背离航插；STL 圆顶沿旧 CAD +X、航插位于旧 CAD −Z，因此雷达 X/Y/Z 分别映射到机身 +Z/−Y/+X。visual、collision、inertial 的局部位姿已按逆旋转换算，外壳安装和惯性保持原物理位置。** [官方坐标系图](https://robosense-robotics.github.io/product-manual/assets/airy-en/4.1.jpg)。相机 optical 轴仍需实测标定。

## 导出名义参数

```bash
# 只创建名义参数，不覆盖已有实测文件；输出目录必须显式指定。
python3 src/robot/robot_description/scripts/export_extrinsics.py \
  --robot-id T01PA00200001 --output /tmp/t01-nominal
```

身份校验在有 `T01_SN` 时严格匹配本机。环境变量不存在时，已显式选定的文件以自身 `robot_id` 和具名文件名校验；无环境且未选文件时不会猜测机器人。原三份姿态快照、旧无 SN 文件、旧的模型包内标定及仿真入口会在增量安装中清理。

## frame 对照与 base_link

| 原 frame | 当前 frame |
| --- | --- |
| body_up | waist_lift_link |
| body_yaw_Link | waist_joint_link |
| body_link_laser | lidar_link |
| body_link_IMU | imuMain_link |
| body_link_RGB_F | forward_rgb_link |
| body_link_RGB_B | back_rgb_link |
| body_link_RGB_R | right_rgb_link |
| body_link_RGB_L | left_rgb_link |
| body_link_RGBD_F | d435i_color_optical_frame |
| camera_S11_Link | s11_color_optical_frame |
| wheel_left_Link | left_wheel_link |
| wheel_right_Link | right_wheel_link |

`base_link` 使用 imuMain 的原点和轴向。左右髋 pitch 关节原点中点为 `[0, 0, 0.054]` m，主机体质心为 `[-0.01636, -0.000654155, 0.04057]` m；根坐标原点不是整机质心。

在腰部 q=0 时两轮沿 base_link 的 x 方向排列；q≈+1.57 时，修正后的左轮中心位于 +y、右轮位于 −y。

PA002 轮子关节的 local +X 为自转正轴，正轮速沿 `轴 × 底盘上方向` 滚动。
`waist_joint_link` 下左轮心 X=+0.237 m、右轮心 X=−0.237 m；轮心 Z=−0.1045 m。
该关系使右轮比左轮快时产生正偏航，与当前 WheelFb/IMU 的方向约定一致。
运行时具名资源外参仍会覆盖 URDF，轮心位置和 `urdf_sha256` 必须与模型配套；当前配套 URDF 的 SHA256 为 `e136d3b326e609664cc68519d91364ae2dc7520618d64afb7235feb7f5f62a46`。
部署时同步核对标定资源的轮心值与摘要；不要仅改 SHA256 绕过检查，也不要重新导出名义参数覆盖实测外参。

## 从 URDF 读取 PA002 车高

`robot_description.geometry.body_geometry()` 接收 `load_model()` 应用具名标定后的 URDF，返回相对 `base_link` 的车顶高度 `top_from_base`、接地高度 `base_height` 和总高度 `height`，单位均为米。优先读取 collision，缺失时读取 visual；支持 box、sphere、cylinder 及当前 CAD 使用的二进制 STL，并应用关节零位、几何 origin、网格比例和旋转。

感知经 bringup 共用入口读取该结果，避免 PA002 沿用阿克曼车高进行自车过滤。接口使用关节零位外廓；格式错误、缺少 base_footprint 或非法尺寸会明确报错。阿克曼继续使用原车型配置。
