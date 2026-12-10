# 感知 topic 接口契约

本页记录统一 YOLOE 检测、楼梯三维点云和地形感知接口。启动和编译说明见 [感知模块说明](../../perception/README.md)。

## 统一物体与楼梯检测

`object_detection/yoloe_segmentation_node` 分别使用 resource 的 `forwardCamera`、`backCamera`、`leftCamera`、`rightCamera` 中的图像和内参话题，接受 rgb8/bgr8，QoS 为 Best Effort、深度 1。默认使用原图。开启 `undistort` 时使用配套 CameraInfo，输出通过 `rectified` 标识校正像素系。

四路共用一份模型，按单调时钟轮询主动 take；图像订阅不交给 Executor，未取出的高频帧由 DDS 深度 1 覆盖，避免逐帧反序列化。bringup 的 `front.rate_hz`、`back.rate_hz` 默认 10.0，`left.rate_hz`、`right.rate_hz` 默认 5.0（0 < rate_hz ≤ 10）；过载时实际频率降低，不补发历史帧。各路标定、时间戳和连续帧状态互不共享。

CameraInfo 采用 Reliable、Transient Local、深度 1。当前 T01PA00200001 标定的输入是 `/camera/front_rgb/rgbdata/image`。回放旧录包时，可用 `--remap /camera/front_rgb1/rgbdata/image:=/camera/front_rgb/rgbdata/image` 重映射图像输入。

节点使用 `resource/models/object_detection/best.onnx` 对应的 engine，每帧执行一次前向。所有文本类别（含 stairs=0）默认置信度 0.20，楼梯视觉 26 默认 0.30。楼梯两路通过阈值后取并集，合并为类别 0。统一采用类别内 NMS IoU 0.7，最多 300 个检测；同类别框按 IoU ≥ 0.3 在相邻实际处理帧一对一匹配，默认确认两帧。漏检、重复或回退时间戳、间隔超过 1 秒均重新计数。

| 输出 | 类型 | 内容 |
|---|---|---|
| `/camera/{front,back,left,right}_rgb/rgbdata/image_obj_seg` | `robot_interfaces/msg/ObjectSegmentationArray` | Reliable、深度 1。源图 header、尺寸、rectified 标志及当前帧物体和楼梯实例。没有已确认实例时数组为空。 |
| `/camera/{front,back,left,right}_rgb/rgbdata/image_segmented` | `sensor_msgs/msg/Image` | Reliable、深度 1。按需发布 bgr8 原图叠加图，含物体和楼梯的框与掩码；坐标系由 `undistort` 选择。 |

四路发布器启动时均创建，叠加图按各路订阅者需求生成；没有确认实例时数组为空，预览为当前未叠加图像。

各实例以 `class_name` 标识类别，楼梯为 `stairs`。框中心和宽高采用当前图像的浮点像素坐标。二值 mono8 mask 使用 ROI 左上角 `mask_roi.x_offset/y_offset`，像素 255 表示实例，0 表示背景。超过消息预算时可只保留框和 ROI，省略的 mask 数据为空。数组下标只在本帧有效。

## 左右视觉障碍物测距

`visual_obstacle_ranging_node` 独立消费左右检测结果、已去运动畸变的 `/lio/cloud_world`、选中机器人的标定和采集时刻 TF，从局部激光地面拟合方程，求掩码下轮廓射线与地面的交点。默认左右各 5 Hz、地面更新 2 Hz，不订阅 RGB、不新增模型，也不链接 `perception_3d` 源码。

| Topic | 类型 | 内容 |
|---|---|---|
| `/visual_obstacles/{left,right}/dynamic_obstacles` | `mapping_interfaces/msg/ObstacleArray` | 两路独立观测，原图时间戳、world 坐标。有效空帧与无效观测通过 `observation_valid` 区分。 |
| `/visual_obstacles/dynamic_obstacles` | 同上 | 两路都有效才合并，时间戳取较早的原图；任一路无效则为空且标志为 false。 |
| `/visual_obstacles/dynamic_points` | `sensor_msgs/msg/PointCloud2` | 当前有效侧的调试接地点，默认关闭显示、无历史累积，不代表完整占据点云。 |
| `/visual_obstacles/markers` | `visualization_msgs/msg/MarkerArray` | 按需发布三维框及类别、`base_xy` 距离、`geom_sens` 几何敏感度。框直接使用 Obstacle 的中心和尺寸。 |
| `/visual_obstacles/ground` | `sensor_msgs/msg/PointCloud2` | 按需发布拟合内点。 |
| `/visual_obstacles/health` | `robot_interfaces/msg/RobotHealth` | 1 Hz。OK 两侧有效且尺寸未截断、WARN 一侧有效或尺寸截断、ERROR 两侧无效、CRITICAL 标定加载失败；包含地面质量、共视数量、各路原因与耗时。 |

`centroid` 为接地点；`bbox_center` 和正值 `dimensions` 为 world 轴对齐三维粗包围框，与 `perception_3d`/planning 的消息结构一致。真实 mask 轮廓投影到接点处竖直平面，深度默认假设 0.3 m，各轴每侧增加 0.02 m，几何敏感度不计入物体尺寸。截断时仅表示可见部分，Marker 标记 `[clipped]`、健康报告 `partial_boxes` 并置 WARN，不能保证覆盖完整未知物体。`classification=DYNAMIC` 仅表示视觉障碍候选，`velocity_known=false`，实例编号只在本帧有效。未改消息定义或 ABI。接点点云不得冒充精细占据点云取代粗框。

标注距离为 world 重力水平面内 base 原点到接点的 XY 距离；不是机器人外轮廓净空或沿坡面路程。地面由与机体附近地面连续的局部平面组成，允许缓坡和起伏；默认坡度 25°、相邻高度差 10 cm、法向差 20°，不跨台阶连接。机体离地高度仍限制为 0.15～2 m，远端取点窗随允许坡度扩展；实际高度从去畸变点云估计，不重复叠加 URDF 腿长。健康信息增加 patch 数和机体离地高度。

缺图、缺地面或 TF、标定/像素系不匹配、底部截断、近地平线及超出距离/地面支撑/敏感度限制时，该侧输出无效空数组，另一侧独立运行。一个选中目标无法测距时，不用部分目标列表冒充该侧的完整有效观测。输入和地面分别默认 0.75 s、1 s 过期，清除旧障碍物；消费者仍必须自行检查源时间戳和健康 topic。

本方法假定物体真实接地且附近有同一连续地面的激光支撑，不保证悬空、遮挡脚部、多层地面或台阶的测距。当前尚无相机射线的前景遮挡检查，局部平面连通不能证明没有墙；几何敏感度不覆盖识别或标定误差。空数组不是自由空间证明。使用独立 topic，不与 `/map_builder/*` 多发布者混发，接入规划需由明确的融合消费者合并。

## `stairs_detection_3d` 输出

`stairs_cloud_splitter` 订阅前视 `/camera/front_rgb/rgbdata/image_obj_seg` 并筛选 `class_name == "stairs"` 的有效 ROI 掩码。按原始采集时间与 `/lidar_rawdata` 近似配对，默认最大间隔 0.1 秒、队列 30。按相同机器人标定在原图或校正图像素系投影雷达点，并保留命中掩码的点。

| 输出 | 类型 | 内容 |
|---|---|---|
| `/stairs_detection_3d/points` | `sensor_msgs/msg/PointCloud2` | Reliable、深度 5。沿用输入点云的 header 和字段。没有命中时发布空点云。 |

## `terrain_perception` 输出

地形节点订阅 `/lidar_rawdata`（Best Effort、深度 1）和 `/imu_data`（SensorDataQoS、深度 200），两者时间差须在 50 ms 内。使用对应时间的 TF 将点变换到 `base_link`，再按 IMU 姿态扶正至 `terrain_level`。它与 `base_link` 同原点，地形结果沿用雷达时间戳。缺少所需 TF 时跳过该帧。

下表的点云均为 `sensor_msgs/msg/PointCloud2`。一般可视化云每点字段为 `float32 x,y,z,rgb`（`rgb` 为打包颜色）；它们是各阶段生成的点，不保证保留输入点序或输入的 `ring`、`timestamp`、`intensity`。大型点云只在有订阅者时编码发布，QoS 为 Best Effort、深度 1。

| Topic | 点的含义 |
|---|---|
| `/terrain/preprocessed` | ROI 内、去无效点并完成 TF/IMU 扶正后的点。 |
| `/terrain/ground_candidates` | Patchwork++ 的初始地面候选，供对比复核。 |
| `/terrain/ground` | 补回邻近地面、再经连续性和墙面检查的地面点。 |
| `/terrain/non_ground` | 非地面点；包含高于车顶的点，不能直接当作通行图障碍层。 |
| `/terrain/unclassified` | 地面算法尚未赋类的点。 |
| `/terrain/obstacles` | 非地面点经 0.15 m 体素与欧式聚类后的点，按聚类着色；不含动静态类别。 |
| `/terrain/slope` | 连续、具有足够面积与高差的坡面候选点。 |
| `/terrain/steps` | 满足几何与落脚面条件的台阶候选点。 |
| `/terrain/pits` | 有低处回波支撑的坑洞候选点；无回波不是坑洞。 |

`/terrain/elevation` 也是 Best Effort、深度 1 的 `PointCloud2`，每个有地面回波的 0.1 m 网格输出一个点：

| 字段 | 类型 | 单位与含义 |
|---|---|---|
| `x,y` | `FLOAT32` | 网格中心位置，m。 |
| `z` | `FLOAT32` | 地面点平均高度，m。 |
| `min_z,max_z` | `FLOAT32` | 该格已确认地面点的最低/最高高度，m。 |
| `variance` | `FLOAT32` | 地面点高度方差，m²。 |
| `confidence` | `FLOAT32` | 单帧点数与高度一致性的启发式值，0–1，未经概率校准。 |
| `slope_deg` | `FLOAT32` | 有效局部平面坡度，度；`-1` 表示坡度无效。 |
| `rgb` | `FLOAT32` | 打包显示颜色。 |

其余输出：

| Topic | ROS 2 类型 | 定义 | QoS |
|---|---|---|---|
| `/terrain/obstacle_boxes` | `visualization_msgs/msg/MarkerArray` | 每帧先发 `DELETEALL`，随后每个聚类一个 `CUBE`，中心和 `scale` 给出轴对齐包围框；每个 Marker 的 `header` 为输入时间戳、`terrain_level`。 | Reliable，深度 1 |
| `/terrain/traversability` | `nav_msgs/msg/OccupancyGrid` | 原点 `(-10,-10,0)`，宽高各 200 格，分辨率 0.1 m。行主序索引 `y*200+x`；`-1` 未知、`100` 危险、`0–80` 已观测地面的通行成本。数值不是占用概率，`70` 可表示双足台阶候选。 | Reliable，深度 1 |
| `/tf` | `tf2_msgs/msg/TFMessage` | `base_link → terrain_level`，点云时间戳对应的扶正旋转。 | TF 默认 QoS |

代价图只将相对局部地面高 `obstacle_min_height` 至 `robot_height` 的非地面点作为车身高度内的障碍候选；目前默认分别为 0.12 m 和 1.50 m。至少 5 个体素的障碍物聚类才按 `robot_radius` 作二维圆形膨胀；缺少可靠地面支撑的格保持未知。实际配置的 `robot_radius=0.01 m` 仅适合查看轮廓，50 cm 车宽的安全通行至少需 0.25 m 半径，实车需留裕量。`/terrain/traversability` 尚未直接接入 Nav2。

## 兼容性与验证

`src/interfaces/robot_interfaces/msg/Detection.msg` 表示带三维位置和尺寸的单个检测结果，`Obstacle.msg` 表示单个三维障碍物；它们当前不承载上述实例掩码、点云、网格或楼梯分割结果。楼梯二维结果与其他物体共享 `robot_interfaces/msg/ObjectSegmentationArray`。现有 `interfaces.md` 中的 `/perception/detection`、`/perception/obstacle`、`/perception/ground` 是规划接口，不应作为已上线 topic 使用。新增结构化结果时，应先定义消息及发布者，并与消费模块共同更新接口版本。

```bash
# 加载 ROS 环境后检查实际运行节点的 topic 类型、QoS 和扩展点云字段。
ros2 topic info -v /camera/front_rgb/rgbdata/image_obj_seg
ros2 interface show robot_interfaces/msg/ObjectSegmentationArray
ros2 topic info -v /terrain/traversability
ros2 topic info -v /terrain/elevation
ros2 topic echo /terrain/traversability --once
```
