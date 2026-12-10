# T01-gpt-test

ROS 2 Humble 导航规划与仿真代码，支持 T01PA001 阿克曼车和 T01PA002 差速机器人。

这是 `sim-navigation` 在 2026-12-10 的工作树快照，包含当时尚未提交的跟踪器、Control Plot 和参数改动。几个独立源码仓库已合并为普通目录，克隆后不需要拉取子模块。来源基线见 [SOURCE_SNAPSHOT.json](SOURCE_SNAPSHOT.json)。

## 目录

| 目录 | 内容 |
|---|---|
| `src/planning/` | 全局规划、局部规划、跟踪控制、RViz Control Plot 和回归测试 |
| `src/interfaces/` | 规划、感知和底盘消息 |
| `src/bringup/` | 启动文件、规划配置、模式协调器和速度桥 |
| `src/robot/` | T01 模型、网格和关节反馈节点 |
| `sim_bringup/` | Gazebo 场景、车辆仿真、模拟感知和障碍物工具 |
| `resource/simulation/pa001/` | 默认仿真地图：PCD、map.yaml 和 map.bin |
| `tools/lcmbridge/` | PA001 使用的 ROS→LCM 速度桥 |
| `docker/` | 公开基础镜像的构建与运行入口 |
| `doc/` | 原项目设计、使用说明和历史记录 |

数据流：`目标 → global_node → 全局路径 → local_node → 轨迹跟踪与制动检查 → 速度指令`。

PA001 和 PA002 共用节点入口，分别执行对应车型实现。PA002 实现在规划包的 `t01/` 下；当前配置为 5 Hz 重规划、50 Hz 控制。

## 编译与运行

### 已有 ROS 2 Humble 环境

推荐 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11。安装依赖：

```bash
sudo apt-get update
sudo apt-get install -y \
  build-essential cmake python3-colcon-common-extensions \
  libpcl-dev libyaml-cpp-dev libssl-dev libeigen3-dev libgtest-dev qtbase5-dev \
  python3-numpy python3-scipy python3-yaml python3-pytest \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-controller-manager ros-humble-effort-controllers \
  ros-humble-joint-state-broadcaster ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-rviz2 \
  ros-humble-tf2-geometry-msgs ros-humble-sensor-msgs-py \
  ros-humble-ament-cmake-gtest

git clone https://github.com/norinyan/T01-gpt-test.git
cd T01-gpt-test
bash docker/build-sim.sh
source docker/sim-env.sh

# 无界面启动 T01 底盘响应仿真。
ros2 launch sim_bringup sim.launch.py \
  robot_type:=T01PA002 sim_mode:=response gui:=false rviz:=false
```

使用桌面环境时去掉 `gui:=false rviz:=false`。在 RViz 发送目标，点击 `Control Plot` 查看参考与实际 XY、速度和误差。

### Docker

需要 Docker Engine 和 Compose v2。镜像使用公开的 `osrf/ros:humble-desktop`，不依赖原工作区的内部镜像仓库。

```bash
git clone https://github.com/norinyan/T01-gpt-test.git
cd T01-gpt-test
make image
make up

# 默认无界面；图形会话配置完成后可传 GUI=true RVIZ=true。
make sim ROBOT_TYPE=T01PA002 SIM_MODE=response

# 另开终端进入容器。
make shell
# 结束容器。
make down
```

Linux 图形会话需传入有效的 `DISPLAY` 和 `XAUTHORITY`。Compose 默认使用软件渲染；显卡加速需要按本机 Docker GPU 环境配置。

| 模式 | 车型 | 作用 |
|---|---|---|
| `ideal` | PA001、PA002 | 理想运动学 |
| `response` | PA002 | 录包拟合的一阶底盘响应与小指令弱响应 |
| `dynamics` | PA002 | Gazebo 轮力矩与接触动力学 |

`make sim` 默认使用 PA001、`ideal`。切换模式前结束上一轮仿真。设置 `SIM_MAPS_DIR` 可替换默认仿真地图。

## 跟踪参数

PA002 仿真读取 [src/bringup/config/planning/local.yaml](src/bringup/config/planning/local.yaml)，当前 `tracking_gains` 为 `{kx: 0.35, ky: 0.30, k_yaw: 0.60}`。

任务结束或取消并停稳后，修改这三个参数，点击 Control Plot 的 `Reload Gains`；面板显示实际加载值。`Export CSV` 导出 `runs.csv` 和 `samples.csv`，`Import CSV` 可复现。修改其他配置通常需要重启节点。

## 验证与限制

本次快照已在现有 ROS 2 Humble 容器的空构建目录完成 11 个包的编译，并通过两车型同起终点的离线规划检查、里程计转换测试、消息加载及启动参数检查。公开版 Compose 已通过配置解析；新 Docker 镜像尚未实际构建，未重跑完整导航回归或实机验证。

构建脚本默认关闭测试。需要回归时，在同一 ROS 环境执行：

```bash
source docker/sim-env.sh
cd sim_ws
colcon build --packages-select local_planning \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
colcon test --packages-select local_planning --event-handlers console_direct+
colcon test-result --verbose
```

更完整的接口与实录测试见 [src/planning/test/README.md](src/planning/test/README.md)。部分测试需要外部实录；缺失数据的 skip 不表示验证通过。

本仓库包含仿真地图，不包含原工作区的录包、`work/` 实验输出、编译产物、实机标定、定位地图、感知模型或公司 Docker 制品。完整实机启动仍依赖外部定位、感知、硬件和运控模块。

底盘响应是近似模型，参数不是实机验收结论。原实验中存在未到达和终点收尾失败的轮次，不能只依据跟踪误差判断参数优劣。

`doc/` 和各模块原 README 保留了历史分支、路径和部署操作；公开快照的入口以本 README 为准。原工作区说明保存在 [doc/原工作区说明.md](doc/原工作区说明.md)。

## 许可证

本次整理不更改原代码、模型与数据的授权声明，也未为整个仓库新增开源许可证。各包保留原有声明；第三方 SCAN 数值核心的 LICENSE 和 NOTICE 位于 `src/planning/local_planning/src/scan/`，T01 的补充 NOTICE 位于 `t01/src/scan/`。
