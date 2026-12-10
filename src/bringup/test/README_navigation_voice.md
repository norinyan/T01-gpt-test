# 导航语音与资源回归

实现为 `bringup/navigation_voice_node`，配置为 `bringup/config/navigation_voice.yaml`，从 `navigation.launch.py` 启动。首版默认只对 T01PA002 启用；`voice:=false` 可关闭。其他车型的局部状态尚未输出这些明确字段，默认保持关闭。

## 接口与触发

服务地址 `/audioService`，类型 `yy_msgs/srv/AudioService`。ROS 2 类型名必须大写开头，因此文件使用 `AudioService.srv`。导航请求始终 `mode=0`，默认 `priority=10`、`request_source=NavigationVoice`。四条文案及时间参数均可配置；空文案表示关闭该事件，绝不向服务端发送停止所有音频的空文本。

107的 `patchd_io` 已将服务改为单斜杠 `/audioService`，但类型仍为 `yy_msgs/srv/AudioService`。仅同名不能保证连接，robot_interfaces类型的旧客户端仍无法匹配SDK服务。升级须同时重建 `yy_msgs` 和 `bringup`，不能只改YAML地址。

节点订阅 `/localization/health`（1 Hz）、`/global_planning/status`（1 Hz及状态变化）、`/local_planning/status`（5 Hz）；启用视觉播报时另订阅 `/visual_obstacles/health`（1 Hz），以5 Hz汇总。不订阅图像、点云、IMU、轮速、里程计，不重复进行碰撞或轨迹求解。

| 事件 | 条件和默认时间 |
| --- | --- |
| 自检完成 | 地图绝对校正健康、局部输入有效、全局/局部就绪，连续2秒；无需已有目标，启动后受理一次。 |
| 让行 | 正式任务中，新鲜障碍证据影响当前参考走廊，动态障碍条件持续0.5秒。可以继续绕行。 |
| 路线遮挡 | 因障碍没有安全可执行轨迹且已停稳，持续2秒；保持堵塞时以这条文案为主，不交替重复让行。 |
| 到点 | 曾观察到该正式任务运行，再由全局确认该任务arrived；即使到点后自动退出导航也播一次。晚订阅的历史arrived不播。 |

手动模式持有预览目标仍可完成启动自检；只有正在正式导航的任务才抑制“可以开始导航”文案。实际发送记录 `Audio request sent`，收到OK记录 `Audio request accepted`；服务未连接按5秒限频记录等待原因。

障碍重复间隔默认15秒，全部请求至少间隔3秒。有效观测连续1秒确认障碍清除后才重新开始一轮。输入过期、缺失、任务取消、人工接管不触发障碍播报；新路径不继承旧走廊证据。原有30秒BLOCKED超时、控制、起步、终点朝向和停稳标准保持原值。

定位健康只由成功的NDT/地图ICP绝对校正刷新；IMU预测和scan-to-last帧间回退不刷新地图校正时间。默认地图校正最大年龄0.5秒，可用定位节点的 `health_map_timeout` 参数覆盖。语音另检查摘要消息的时间戳和接收时效。

`OK`只表示受理，不视为播放完成。服务不存在时保持非阻塞等待；拒绝/失败的一次性事件限频重试最多两次。受理超时结果不确定，一次性事件不盲目重复。任务变化时只保留当前仍有效的候选事件；没有旧事件积压队列，也不发送全局停止指令。

## 视觉感知与 engine 播报

新增配置与原四条导航文案都在 `navigation_voice.yaml`，原导航条件、优先级和接口保持不变。

- `engine_build_voice.enabled`：控制 engine 构建播报。实际获得构建锁且需要构建时播“正在构建engine文件,请等待.”；真实推理验证通过并保存后播“engine文件已经构建完毕.”。命中缓存、等待其他进程构建或构建失败不播完成。两条文案为 `texts.engine_building` / `texts.engine_built`。
- `visual_health.enabled`：控制视觉障碍物 health 播报。`OK` 播 `texts.visual_ready`（“视觉障碍物感知已就绪”）；`WARN/ERROR/CRITICAL` 播 `texts.visual_error_prefix` 加具体原因，原因文案在 `texts.visual_errors`，相机侧别在 `texts.visual_left/right/both`。例如“视觉障碍物感知异常，地面检测失败”“视觉障碍物感知异常，左侧相机检测数据超时”。尺寸截断、共视不足、TF、标定格式不匹配也分别报告；无法从 health 判断外参数值是否准确。
- `visual_health.hold_sec`：状态和原因持续时间，默认2秒。相同状态及原因只播一次，恢复后可再次播就绪；RMS、物体数量和耗时变化不触发重复。视觉曾经有输出后停止超过 `status_timeout`，再持续确认后播健康状态超时；从未收到视觉 health 的旧部署保持安静。保留原导航事件优先级和全局3秒请求间隔，视觉无需定位/规划就绪。

视觉播报由现有 `navigation_voice_node` 执行，整机启动仍归 `navigation.launch.py`，不增加常驻进程。单独启动感知且未运行该节点时可用 `ros2 launch bringup perception.launch.py perception_voice:=true`；整机不要再启用此参数，否则会重复创建语音节点。engine 的两次请求由模型准备进程直接发出，不依赖导航启动，使用同一音频服务、来源、优先级和超时配置；服务不可用时有界跳过，不影响构建。

旧 YAML 不含新增字段时，导航行为不变且视觉播报默认关闭；engine 配置加载已安装包的默认文案后叠加车端 YAML，保留原有服务及文本覆盖。新增或已有文案设为空即关闭对应事件，不发送 SDK 的停止指令。参数修改后重启对应节点生效。

## 构建和复用

先加载ROS 2 Humble及现有依赖安装，再在完整Hfun_Navi工作区执行：

```bash
# 接口和消费者必须一起重建，避免新旧LocalStatus或srv定义混用。
colcon --log-base .local/voice/log build --base-paths src \
  --packages-select robot_interfaces yy_msgs planning_interfaces global_planning local_planning fusion_loc bringup \
  --build-base .local/voice/build --install-base .local/voice/install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source .local/voice/install/setup.bash

# 真实C++节点+模拟音频service，不播放实际音频；独立DDS域207。
python3 -m pytest -q src/bringup/test/test_navigation_voice.py \
  src/bringup/test/test_navigation_identity.py --junitxml=.local/voice/tests.xml

# 原有起步、终点在后方、近障连续性、方向及DDS契约；每轮用新结果目录。
python3 src/planning/test/run_all.py --build-root .local/voice/build \
  --output .local/voice/planning_results
ctest --test-dir .local/voice/build/fusion_loc --output-on-failure

# 测单核CPU百分比、RSS/PSS和源模拟器基线；独立DDS域208。
python3 src/bringup/test/benchmark_navigation_voice.py --seconds 20 \
  --output .local/voice/cpu.json
```

不要同时运行同一DDS域的两轮用例。生产配置需包含 `navigation_voice.yaml`；服务端也须使用相同包名、类型和字段定义。

## 用例索引

- `test_navigation_voice.py`：就绪三项门控、无目标就绪、启动只播一次；手动预览/旧路径抑制；绕障、停住无轨迹及文案优先级；转向/短时求解失败不误报；任务到点去重、自动退出导航和历史事件抑制；接管/取消；拒绝、失败、超时；空文案、过期/未来消息；服务晚出现时过时障碍事件丢弃；视觉就绪/具体故障/恢复、去重、瞬时抖动、心跳超时和配置关闭。
- `test_navigation_identity.py`：语音按实际选中车型启用，配置入口正确，语音不成为第四个高频里程计消费者。
- `planning/test/t01_regression_test.cpp`：真实SCAN的路侧/路线内动态障碍、起点重叠、静态点和预算超时证据，并保留全部既有运动回归。
- `planning/test/test_t01_company_interface.py`：真实全局节点的就绪、任务标识及重规划保留身份。
- `localization/fusion_localization/test/registration_health_test.cpp`：未初始化、地图校正新鲜度、过期、未来和非法时间参数。

资源基准使用模拟服务和固定1/5Hz摘要，测量不含语音服务端的合成、解码和播放。2026-12-03 x86 开发机仅发布1 Hz视觉 health，预热5秒、采样20秒：关闭/开启视觉播报分别为0.00%/0.05%单核CPU（/proc采样精度），RSS均约23.1 MiB，模拟服务仅收到一次就绪；不新增GPU推理。开发机x86数据不能代替AGX实测；真实扬声器、音频仲裁和整机负载需上车验收。
