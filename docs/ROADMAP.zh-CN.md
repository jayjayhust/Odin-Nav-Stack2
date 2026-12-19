# ONS2 路线图 —— 可插拔地形识别与脱困策略槽位

[English](ROADMAP.md) | **中文**

本页跟踪在 [ONS2 架构 §2](architecture/ONS2_ARCHITECTURE.md) 的四个可插拔槽位之上新增的两个
扩展点：**地形识别槽位**（`terrain_recognizer.backend`）与**脱困策略槽位**
（`local_planner.escape_policy.backend`）。

两处槽位都是**按需开启**：`robot.yaml` 中不提及它们时，脱困策略仍是 `stuck_escape`，也不会
启动任何地形节点。§1–§2 描述当前代码树里已有的内容，§3 按范围递增列出后续里程碑，§4 固定
不得回退的兼容性规则。§3.0 是这一"范围递增"顺序的第一项例外：钢镚 L2-W 本体支持作为最高
优先级排在所有既有里程碑之前（基础款，非 Ultra，以降低整机成本）。§3.3 作为第二项例外提前到
其余前瞻里程碑之前：MT-Real2Sim 仿真平台是 §3.4–§3.7 共享的场景与任务验证底座。

---

## 1. 状态总览

下文术语：

- **已在代码树** —— 工作树中已有代码；按需开启，默认行为不变。
- **仅仿真** —— 只在 mesh 仿真里实现，真机上没有。
- **桩实现** —— 接口与参数已固定，不输出结论。
- **仅设计** —— 只在 §3 描述，尚无代码。

| 范围 | 状态 | 验证门槛 / 依据 | 下一步 |
|---|---|---|---|
| 钢镚 L2-W 本体支持（ROS 1 / ROS 2） | **进行中** —— ROS 2 桥接骨架与基础款 profile 已入树，仅 mock 后端；厂商适配器、DeviceType/固件与全部硬件行为未验证；ROS 1 前端未开始 | ROS 2 Humble 单包 20 gtest + 4 pytest；无硬件 | §3.0 —— 厂商 SDK 适配器、Jetson/Jazzy 构建、实测 footprint/外参 |
| 地形槽位（ROS 1） | **已在代码树** —— `terrain_recognizer` 节点与后端工厂、`stair_gait` 与 `ramp_slope` 后端、多实例 `TerrainScene`、`/stair_gait/status` 旧格式重发布 | `multifloor/sim/test_recognizers.js`；Jetson 上的首次 `catkin_make` 仍待完成 | 消费方接入（§3.1.2）、逐实例参数（§3.1.3） |
| 地形槽位（ROS 2） | **仅设计** | — | §3.1.1 |
| `dino_v3` 后端 | **桩实现** —— 加载参数、不发布任何结论；没有随包 profile 选择它 | 以 `valid=false` 弃权；运行时 = ONNX Runtime C++ | §3.1.4 —— 模型文件、ONNX parity、Jetson 基准 |
| 脱困槽位 | **已在代码树** —— `NeuPAN/neupan/escape_policies/` 注册表、`stuck_escape`、`null`、兼容 shim；逐机器人 `escape_policy.yaml` 已接入 profile；`control_trace` 携带 `escape_active` / `escape_count` / `escape_direction`；来自 `/stair_gait/status` 的地形抑制仅 ROS 1 | `test_escape_policy_slot.py`；fixture 驱动的 `test_escape_route_gate.cpp`（首次构建待完成） | 遗留键清理（§3.2.2）、学习型策略验收（§3.2.1） |
| Real2Sim 仿真平台 —— MT-Real2Sim-Tutorial（Isaac Sim 5.1） | **仅设计** —— 仅有外部教程链接；代码树内没有仿真桥接、Go2 仿真 profile 或 Real2Sim 资产（`MT-Real2Sim-Tutorial/` 与 `ros2_ws/src/sim_bridge_ros2/` 已列入 gitignore） | — | §3.3 —— 固定上游版本、新增按需开启的 Go2 仿真 profile/桥接、跑通一次 ROS 2 任务回放 |
| SimReady 导入、3DGS 先验、世界模型、LingBot-Navi 适配器 | **仅设计** | 新槽位未配置时，仿真探针的判定必须完全不变 | §3.4–§3.7 |
| 云端地图库 —— 地理坐标锚定的室内外地图、半径拉取与反向更新 | **仅设计** —— 代码树内没有云端目录、地理坐标 schema、半径查询、缓存或变化上传流水线；`odin_rtk_fusion` 是未初始化的可选子模块，现有楼层地图只有逐层局部原点 | — | §3.8 —— 先做地图包/地理坐标 schema，再做显式/半径加载，再做带审核的反向更新 |

**验证状态。** 脱困一致性闸门的设计目标是：两边一旦分歧就必须失败——同一份 fixture
`multifloor/sim/escape_contract.fixture.json` 被切进 JS 探针，也被编译进 C++ 测试。两个 ROS
工作区都尚未在开发机上构建，本仓库也没有负责构建或运行它们的 CI；目标 Jetson 上的首次
`catkin_make` 是尚未通过的构建门槛。硬件行为（切层、楼梯测试、步态交接）由多层文档跟踪，
步态驱动默认保持关闭。

---

## 2. 当前代码树已包含的内容

| 槽位 | 选择键 | 参考实现 | 运行位置 |
|---|---|---|---|
| 地形识别器 | `terrain_recognizer.backend` | `stair_gait`（几何高度剖面）、`ramp_slope`（几何平面拟合） | 仅 ROS 1 —— `terrain_recognizer` 节点，由 `go2.launch` 引入 |
| 地形识别器，多地形 | `terrain_recognizer.instances` | 同一批后端命名的 `(backend, region)` 实例 | 仅 ROS 1 —— 单个节点，`/terrain_recognizer/<name>/status` + `/terrain_recognizer/scene` |
| 地形识别器（学习型） | 同上 | `dino_v3` —— 只加载参数的桩，不发布任何结论 | 仅 ROS 1，没有任何随包 profile 选择它 |
| 脱困策略 | `local_planner.escape_policy.backend` | `stuck_escape`（默认）、`null` | ROS 1 与 ROS 2 —— 位于 NeuPAN 节点内 |

### 地形识别：包拆分

- `ros_ws/src/stair_gait` 用**不依赖** `unitree_sdk2` 的几何代码构建 `libstair_detector.so`；
  仅当找到 SDK 时，再额外构建旧版 `stair_gait_node`（驱动）。SDK 以 `QUIET` 方式查找，
  因此没装 SDK 的机器仍能构建该库。
- `ros_ws/src/terrain_recognizer` 拥有该槽位：后端工厂、`TerrainObservation` / `TerrainScene`
  消息、逐实例的 `/terrain_recognizer/<name>/status` 话题、`/terrain_recognizer/scene` 汇总，
  以及在 `/stair_gait/status` 上的旧版 JSON 重发布。重发布只汇总覆盖前方走廊的实例，因为
  NeuPAN 的 `stair_suppress_enable` 门控读的就是这个话题。

### 脱困策略：模块迁移

- `NeuPAN/neupan/escape_policies/` 存放契约（`EscapePolicy`、`EscapeDecision`、
  `as_escape_policy`）、注册表（`register_escape_policy` / `create_escape_policy`）、
  参考实现 `stuck_escape` 与 `null`。
- `NeuPAN/neupan/util/stuck_escape.py` 是弃用 shim，因此仿真 benchmark 与既有单元测试的
  import 不用改。

---

## 3. 后续里程碑

### 3.0 四足机器人本体支持 · 钢镚 L2-W / 智身科技

最高优先级。目标为基础款 **L2-W**，不是 **Ultra**，以降低整机成本。来源：[L2 开发文档](https://eai.genisomai.com/genisomai/developer/docs/directory-mx4d7owy-3wisze)
（产品/规格、配件、硬件接口、SDK 快速开始/控制流/连接/机器人控制/数据/回调与相机 Topic
页面，2026-12-09 复读）。文档确认存在：C++17 SDK（`robot_sdk::SDKClient`、
`include/robot_sdk/*.hpp`、`lib/x86_64` 与 `lib/aarch64`），构建环境 Ubuntu 22.04、GCC 11.4、
CMake ≥3.8、Boost 1.74；默认传输 UDP 8082，WebSocket 8081；设备类型 `L2`、`L2F`、
`L2_ULTRA`；拉取式控制（`TakeControl` / `ReleaseControl`）、`SoftEmergencyStop`、姿态接口、
`Move` / `MoveVelocity` / `PosMove`、数据回调、回充/离桩任务，以及相机 Topic 名称（Ultra
页面）。这些设备类型共用同一套 SDK 接口面，但不得把 Ultra 的传感器配置套到基础款 L2-W 上；
文档记载的基础款配置是双目相机、1 个 IMU 与补光灯，交付机仍须实测确认。接入时要确认实际
枚举出的 `DeviceType` 与固件。文档**没有**记录：ROS 1/ROS 2、
Zenoh 或 DDS 接口面，ROS 驱动，URDF 或仿真资产，SDK 许可与获取条款。因此 ROS 适配器需要
我们自己写，以下任何条目都不得假设机器人已经在跑 ROS。

**状态（2026-12-09）：进行中——仅有 mock 桥接骨架已入树，尚无硬件验证。**
`l2w_ros_control`（ROS 2）通过 `robots/l2w/robot.yaml` → `bridge.ros2` 接入，与 `sw01`、`go2`
走同一条 profile/bringup 路径，不是平行新栈。目前已落地：

- SDK 接缝与桥接骨架：`L2Sdk` 抽象、mock 后端（合成 50 Hz `McData` + 平面积分），以及厂商
  SDK 缺失时报告 `backend_unavailable` / `valid=false` 的厂商桩。控制权生命周期、命令看门狗、
  停车显式置零与同步调用工作线程已就位；实际只跑通 mock 路径。
- 状态与里程计：`OnMcData` 结构的样本发布 `nav_msgs/Odometry` 与 `odom → base_link`，始终
  未锚定；twist 携带机体系线速度与角速度。
- 运动接口：`/cmd_vel` → `MoveVelocity`，限幅并带看门狗，拒绝 NaN/inf，按文档 10–20 Hz 发送
  节奏（`move_rate_hz`，默认 20），带姿态门控与文档错误码分类。
- profile：基础款传感器存在性与规格、SDK 文档链接、速度包络占位（0.6 m/s 运行限幅，厂商
  空载上限 3.7 m/s）与 footprint/外参 PLACEHOLDER；`terrain_recognizer.backend` 为空，
  `dino_v3` 保持未配置。
- 测试：20 gtest + 4 pytest，仅在 ROS 2 Humble 上单独构建该包；完整 `ros2_ws` 与 Jetson 上的
  Jazzy 构建仍未通过。

**已有文档依据 vs. 仍未知。** 文档现在明确了基础款 L2-W 的传感器配置（双目相机、1 个 IMU、
前部补光灯；没有三维 LiDAR、GPS/RTK、环视鱼眼、麦克风/扬声器与硬急停——这些都是 Ultra
独有）、8 核 CPU 与 16 DOF，以及 SDK 端口、回调频率、`MotionData` 字段、指令前置条件、控制权、
软急停与错误码名称。仍无文档：线格式（帧头、长度、校验、字节序、心跳间隔）、`McData` 时间戳
纪元（只说明单位为纳秒）、基础款相机的 Topic/格式/频率/传输方式（已公布的相机表仅属 Ultra）、
交付机的 `DeviceType` 与固件、SDK 包与许可。`L2W1` 仍只是 ONS2 回环测试封装，不是厂商线格式。
待硬件验证：真实 UDP/WebSocket 上的厂商适配器、Jetson/Jazzy 构建、相机传输、footprint/外参/
速度包络、里程计/TF 对 MindSLAM 的漂移、楼梯姿态、软件急停与控制权丢失交接。

1. **SDK 接入与自建桥接。** 用一个节点包住 `SDKClient`，对外提供 ROS 1 与 ROS 2 两个前端，
   通过与 Go2、Dobot 桥接相同的逐机器人 profile 路径选择。桥接负责控制权生命周期（首条
   命令前 `TakeControl`，退出时 `ReleaseControl`，`OnControlLost` → 速度置零）、命令看门狗，
   并把所有同步 SDK 调用放到工作线程：文档明确禁止在回调里阻塞 SDK I/O 线程，因此
   `Connect(..., true)`、`Disconnect(true)` 与 `timeout_ms > 0` 的调用绝不能出现在回调中。
   运动以 `FaultDatas`（`FatalError` / `Error` → 停车并置零）和
   `RobotState::software_emergency_status` 为门控；固件与 SDK 的版本兼容是接入检查项，不是
   默认成立的前提。
2. **状态、里程计与 TF。** `OnMcData`（`SetMcConfig(true)` 后约 50 Hz）带回 w-x-y-z 四元数、
   世界系与机体系速度、世界系位置和纳秒时间戳。由它发布 `nav_msgs/Odometry` 与
   `odom → base_link` 变换，但厂商世界系只能当作航位推算：文档没有定义地图锚点，也没有
   covariance，因此它不得覆盖 Odin1 MindSLAM 拥有的 `map` 系位姿。`RobotState` 中的电池、
   运动状态、关节温度与控制来源镜像给操作台；在真机测出 `map → odom` 修正之前，里程计必须
   标注为未锚定。
3. **运动控制接口。** 把机体系 `/cmd_vel` 映射到 `MoveVelocity(x, y, yaw)`；`Move` 的
   `[-1, 1]` 归一化接口只用于遥控，其实际速度受当前 `SetSpeed` 档位限制。姿态是前置条件：
   `StandUp` 后确认 `MOTION_STATUS_WALK` 再行驶，`BalanceStandUp` 后确认
   `MOTION_STATUS_BALANCE_STAND` 再调用 `Turn`、`ControlHead` 或 `HighLowStance`。
   `Stair`、`Crawl`、`CrawlWalk`、`PosControl`、`Locked` 受支持；`Climb`、`Slim`、`SkWalk`、
   `Sand` 在所有 L2 变体上都返回 `UnsupportedDeviceOperation`。`Gait` 是轮足模式的例外：
   轮足基础款 L2-W（`DeviceType::L2`）与 L2-W Ultra（`L2_ULTRA`）受支持，点足 L2F 被拒绝——
   因此 profile 校验按 `DeviceType` 门控，而不是整体禁用。每条停车路径都必须显式发送零速度
   ——即使应用循环同时停止，文档也要求这样做。
4. **传感器数据。** 基础款 L2-W 的传感器配置现在已有文档依据：双目相机、1 个 IMU、前部
   补光灯；没有三维 LiDAR、GPS/RTK、环视鱼眼、麦克风/扬声器与硬急停（这些都是 Ultra 独有）。
   仍未知的是基础款相机如何暴露：已公布的 Topic 表明确属于 Ultra，列出
   `/front_stereo_camera/left/nv12`、`/front_stereo_camera/left/rgb`、
   `/front_stereo_camera/nv12`、`/front_stereo_camera/left/compressed`、
   `/front_stereo_camera/compressed`、`/surround_camera/{front,rear,left,right}/compressed` 与
   `/surround_camera/stitched/nv12`，但没有给出基础款的 Topic、格式、频率或传输方式
   （SDK 拉取还是机器人内部图）。不要把 Ultra 的行照抄到基础款 profile。前视相机用于
   `terrain_recognizer`，以交付机实际暴露的为准；在实测之前 `dino_v3` 保持 `unconfigured`，
   不得虚构输入源。其余数据用 `SetImuConfig`（0–100 Hz）、`SetLuxConfig`、`SetMcConfig`、
   `SetSpeedReportConfig`（1–50 Hz）与 `SetJointStateConfig` 选择；关节数组必须按 `names`
   匹配，不能假设固定索引。
5. **仿真与测试验证。** 文档没有 URDF、网格或仿真包，因此 mesh 仿真首先需要 L2-W 的运动学
   模型和来自交付机标定的传感器外参——在此之前任何仿真结果都不作数。验收门槛按顺序：未选择
   L2-W profile 时既有探针判定完全不变；真机上站立/行走与速度跟踪、显式停车；`Odometry`/TF
   对 MindSLAM 的漂移；相机流与时间戳；楼梯姿态进入与退出；软件急停；控制权丢失交接。
   失败要记录在门槛上，不能靠改 fixture 掩盖。

### 3.1 地形识别器

1. **ROS 2 对齐。** 节点今天是 ROS 1，因为参考后端直接消费 `/odin1/cloud_slam`。ROS 2 移植
   需要同样的工厂接口（除 `configure()` 里的 `ros::NodeHandle` 外，头文件与 ROS 无关），并在
   `bringup.launch.py` 里加一个 `terrain_recognizer` 条目。
2. **消费方接入。** `mission_manager` 与 `floor_manager` 尚未订阅。第一个消费方应做**软
   门控**——只标注当前路径段，不阻断——这样一次误判无法让机器人困住。`TerrainScene` 正是为此
   准备的消息：它已带上同一时刻的每种地形及其区域，恰好满足"走这段梯、避开那条坡"的需要。
3. **逐实例参数。** 后端参数今天是节点级的（`min_steps`、ROI 阈值），多实例站点只能按区域
   区分。下一步是逐实例参数命名空间（`~instances/<name>/params`），让两个楼梯实例可以使用
   不同的 `min_steps`。
4. **DINOv3 原型。** 补全 `dino_v3_backend.cpp`（教程：[04 · 添加自定义地形识别后端](usage/04_custom_terrain_backend.zh-CN.md)）：订阅 `image_topic`，按 `input_size` 裁剪，
   归入固定的 `type` 词汇，并把 logits 缩放为 `confidence`。验收门槛：模型不可用时必须发布
   `valid=false` 而不是猜测，与今天的桩完全一致。多区域场景要跑**一次**前向、按 ROI 输出多个
   裁剪结果，而不是每实例一次前向——实例数会成倍放大 CPU，平台 SPEC 里的算力板预算扛不住
   N 次推理。

   **运行时决定（2026-12-07）。** 选 **ONNX Runtime C++**，以 ONNX 作为模型交付契约。CPU
   Execution Provider 是 x86 上的 parity/测试路径；Jetson 上只有 `GetAvailableProviders()`
   确认后才使用 CUDA 或 TensorRT Execution Provider，并保留 CPU 回退。Torch C++ 仅在 ONNX
   导出无法在不引入自定义算子的情况下表达模型时作为 fallback；OpenCV DNN 因 ViT 算子覆盖与
   Jetson 后端支持在三者中最弱而不采用。ONNX Runtime 保持可选
   （`find_package(onnxruntime QUIET)` 加编译宏）：没有它的机器仍能构建节点，`dino_v3`
   维持桩的 `valid=false` 行为。相机订阅本身仍需 `cv_bridge` / `image_transport`，这与运行时
   选择无关。

   **实现门槛（三项全部通过才接真模型）。**（1）*模型文件*：导出的 DINOv3 ONNX，记录校验和、
   opset、输入形状与输出词汇；`model_path` 必须指向它，缺失或不可读时保持 `valid=false`。
   （2）*导出 parity*：导出 `[N,3,518,518]`（N 为 ROI 批大小），在开发机上用 ONNX Runtime
   CPU 运行，并与 Python 参考的 logits/embeddings 在明确容差内一致。预处理必须完全一致；
   多 ROI 走一次 batched `Run()`，绝不每实例一次推理。（3）*Jetson 基准*：ONNX Runtime 构建
   必须对齐 JetPack 的 CUDA / cuDNN / TensorRT，确认 Execution Provider 实际可用，并在目标
   频率下测 p50/p95 延迟、内存与温升。先测 FP16；INT8 仅在完成标定与精度门槛后使用。若预算
   不达标，降低该后端频率、蒸馏到更小输入/模型，或把推理移到边缘主机并带硬超时——绝不猜测。
   `observe()` 保持 latest-frame worker；迟到或失败的推理返回缓存结论并置 `valid=false`。
5. **学习型后端护栏。** 学习型后端必须沿用同一套 `type` 词汇，始终发布 `geometry`（它所判定
   的区域），并且当 `confidence` 低于配置阈值时绝不发布 `stair_up` / `stair_down`——脱困槽位
   会在这些结论上自我抑制，一次误报就会把机器人困在楼梯脚下。

### 3.2 脱困策略

1. **`dino_escape` / 学习型策略。** 注册表已接受带 `create_policy(cfg)` 的点分模块，因此策略
   可以放在本仓库之外。此类策略必须通过与参考实现相同的验收套件
   （`NeuPAN/example/sw01_bench/test_escape_policy_slot.py`），包括 `neupan_ros.py` 直接读取的
   节点属性面。
2. **逐机器人 `config` 文件。** `robots/<robot>/neupan/escape_policy.yaml` 现承载局部机动
   参数，由 `local_planner.escape_policy.config` 选择并叠加到旧版 `stuck_escape:` 块之上。
   该块仍是非 profile 启动的回退，并继续拥有 `route_rotation:`（由 `mission_manager` 与
   仿真器读取）。在其策略键被删除之前，必须让包括 benchmark 在内的所有启动路径都加载该
   文件——策略默认值与随包数值不同（`trigger_frames` 15 对 10、`rotate_speed` 0.8 对 0.5、
   `duration_sec` 1.5 对 2.4）。
3. **轨迹字段对齐。** 任何替代实现都必须在 `/neupan/control_trace` 上继续发布
   `escape_active`、`escape_count`、`escape_direction`，并在 `/neupan/escape_trace` 上保留
   `active`、`count`、`escape_direction`。`/neupan/replan` 是 `mission_manager` 监听的
   `std_msgs/Empty` 触发，不携带字段；操作台只录制轨迹话题，不解析字段。

### 3.3 仿真平台 —— 融合留形科技 MT-Real2Sim-Tutorial（Isaac Sim 5.1）

留形科技（ManifoldTech）的 [MT-Real2Sim-Tutorial](https://github.com/ManifoldTechLtd/MT-Real2Sim-Tutorial)
（Isaac Navigation Sim；上游 `master` 为已发布验证分支，`v2` 为开发分支；读取日期 2026-12-16）
是 Isaac Sim 5.1 ↔ ROS 1 Noetic / ROS 2 统一导航仿真框架，并提供 Real2Sim 资产链：Q9000 扫描 →
MindCloudX 导出（`cloud.pcd`、`3dgs.ply`、`mesh.ply`）→ 离线生成 USDZ 场景与 2D PGM/YAML 地图 →
Isaac Sim。其 `sim_bridge` / `sim_bridge_ros2` 与真机 Odin1 驱动使用同一套 `/odin1/*`、`/clock`、
TF 与 `/cmd_vel` 契约，支持 kinematic_car、Spot、Go2、RoboMaster；上游 `integrations/ons2/`
已带演示地图、航点与冒烟工具，并记录了 2026 年 11 月两条 ROS 2 Go2 任务完成。
**状态（2026-12-16）：仅设计 —— 未集成；本代码树只在 `README.md` 链接了外部教程，尚无 Go2 仿真
profile（`robots/go2_sim` 不存在）和 `docs/simulation/04_simulation.md`，且
`MT-Real2Sim-Tutorial/` 与 `ros2_ws/src/sim_bridge_ros2/` 已被 gitignore。**

1. **外部固定依赖，仿真 profile 按需开启。** 不把教程仓库、Isaac Sim 镜像、USDZ 场景或 ROS 桥接
   vendor 进本仓库；固定上游 commit（不盲跟 `v2` 分支），仿真只在满足上游要求的 GPU 工作站运行
   （Ubuntu 22.04/24.04、NVIDIA RTX 3070+ 且 ≥ 8 GB 显存、驱动 ≥ 560、Docker +
   nvidia-container-toolkit、Isaac Sim 5.1 镜像）。新增按需启用的 `robots/go2_sim` profile 及其
   launch/桥接挂接，不改动任何现有机器人 profile、默认启动或探针；机器人计算单元不运行 Isaac Sim
   或 Real2Sim 转换。
2. **同一套 ROS 契约，导航栈不设仿真分支。** `sim_bridge_ros2`（ROS 1 为 `sim_bridge`）是唯一接缝：
   发布 `/odin1/odometry`（`odom → imu`）、`/odin1/cloud_slam`（`map` 坐标系）、
   `/odin1/image/compressed`、`/odin1/imu`、`/clock`，场景启用深度时再发 `/odin1/depth` +
   `/odin1/depth/camera_info`；只订阅 `/cmd_vel` 作为唯一控制输入，另订阅 `/sim_reset`。`odin`
   TF 布局为 `map → odom → imu`，其中 `map → odom` 发布为单位变换**仅限仿真**——真机 profile
   绝不能选中它，真机由 MindSLAM 拥有 `map`。导航节点以 `use_sim_time:=true` 运行；`/clock`
   停滞或桥接断连时，必须由既有看门狗把 `/cmd_vel` 置零，而不是保持上一条指令。
3. **Real2Sim 资产离线生成并核对来源许可。** Q9000 扫描 → MindCloudX 训练/导出 →
   `export_usdz.py`（碰撞网格简化、距离裁剪，保留隐藏网格并保持 `collision_approx=none`）→
   USDZ + PGM/YAML 地图 + 出生点/楼层元数据，全程离线。大型场景、地图及单独分发的 RoboMaster
   扫描不入库；代码为 Apache-2.0，而扫描/重建资产为 CC BY-NC-SA 4.0，任何再分发都需做许可核查并
   记录 SHA-256。演示地图约定（未知栅格填为可通行、墙/门设为障碍、航点 ≥ 1.1 m 余量）属于逐场景
   标定，不是通用规则；运行时绝不联网拉取资产。
4. **仿真证据只作补充，绝不当真机结论。** Isaac Sim 是 GPU 物理/渲染，其频率与传感器不能验证
   实时控制、噪声、硬件安全或 Jetson 性能，任何仿真运行都不算真机测试。确定性网格仿真
   （`multifloor/sim` 及其探针、`test_recognizers.js`、脱困固定用例）仍是快速回归门槛；Isaac
   运行补充端到端任务回放与 Real2Sim 场景保真度验证。停车/急停/失控门控仍归 ONS2；步态驱动默认
   保持关闭。
5. **验收门槛。** 按顺序：仿真器缺席时所有现有 profile、启动与探针保持不变；用上游已验证配置在
   `office_0923_sim` 上跑通一次 Go2 + ROS 2 Jazzy，验证 `/clock`、`/odin1/*`、TF 与
   `use_sim_time:=true` 下的 `/cmd_vel`；回放预设 3 点/5 点任务并记录话题/TF/时钟证据；再在非演示
   场景完成一次 Q9000 → USDZ/PGM/meta → ONS2 地图完整往返，检查地图对齐、无穿地板/穿墙且路线可
   重复；只有跑通 ROS 1 `sim_bridge` 后才声称 ROS 1 对齐。失败如实记录在门槛项下，不靠改固定用例
   掩盖。在此之前 §3.3 保持仅设计/未验证。

### 3.4 仿真资产 —— 导入 NVIDIA SimReady Central

1. **离线转换，而不是运行时加载器。** [sim/](multifloor/sim/README.md) 通过文件选择器接受
   `.obj`/`.stl`（单位与 up 轴已可由用户选择），`build.py` 把演示网格内联，保证构建出的页面
   自包含。SimReady Central 提供的是 USD/USDZ——PBR 材质、碰撞体与刚体物理，文件选择器和
   three.js 都读不了。因此转换器离线运行，输出 glTF/OBJ 加每资产 sidecar（单位、up 轴、
   碰撞盒、材质分类）。页面加载时不得抓取任何资源，所以大资产以场景 bundle 的形式放在
   `mesh_scene_data.json` 旁边，而不是内联。
2. **渲染世界 ≠ 导航世界。** 规划器消费的是 `buildMap` 的 walkable/surfaceCell 谓词、障碍
   圆柱以及楼梯踏面/平台标记——不是美术几何。每份导入资产都要映射到这套词汇（货架是立在
   可行走地面上的障碍体积；闸门是受限区域边界；一段楼梯需要踏面标记与平台连接）。没有映射
   的资产进入仅显示的 props 层。
3. **范围限制。** SimReady 强在工业道具、弱在导航关键地形，因此楼梯/坡道/地板的创作路径仍是
   `make_example_*.py`，SimReady 负责提供让脱困策略与仿真传感器更真实的杂物层。只有
   `multifloor/sim/test_recognizers.js` 在它上面得出与手工 fixture 相同的结论，该资产才算
   合格。
4. **验收门槛。** 导入 props 不得改变任何规划决策：对随包演示，带与不带资产层时
   `multifloor/sim/.probe/` 下的 `probe_plan.js`、`probe_sweep.js` 以及 Chrome 探针必须返回
   完全相同的路径；转换失败必须让构建明确失败——与 `build.py` 遇到未知 `route_rotation` 键的
   规则相同，因为被静默跳过的资产与"规划器主动避开"无法区分。

### 3.5 面向局部规划器与脱困的前馈 3DGS 先验

1. **预计算，绝不在机器人上做栅格化。** "前馈"指 splat 地图离线建好，运行时作为带标签的点
   先验消费——算力板上不做逐帧高斯栅格化，它没有这份预算（与把 DINOv3 原型限制为一次前向是
   同一个理由）。`scripts/map_processing/ply_to_pcd.py` 就是参考转换器：它丢弃低不透明度的
   漂浮点与超大高斯并写出 PCD，正是局部层需要的形状。
2. **它覆盖的盲区。** 三个反应式点流今天解决不了的失效：玻璃、镜面与深色表面返回稀疏
   LiDAR，NRMP 因此认为空间空闲；传感器高度带以上的几何不可见（站在踏面上的狗看不到自己
   所在的梯段——传感器最高只到 +0.30）；脱困的走廊判定（`in_corridor_now`、
   `corridor_half_width`、有界旋转上限）只读实时点，一个人挡住墙面就会翻转判定，要么解除
   脱困，要么过度触发。
3. **与实时点集相同的契约。** 先验以 map 坐标系进入，经过同样的滤波，并带逐点 `source`
   标签。脱困与 `adaptive_d_max` 以米为单位度量、用低分位数归约，正是为了不让一个杂点决定
   `d_max` 或旋转上限；未滤波的 splat 噪点会重新引入这种失效，不能豁免滤波。
4. **先验可以塑形，绝不触发。** 只有实时点可以累计停滞计数或锁存阻塞判定；先验只贡献间隙、
   侧墙与高度带以上的几何。一张早已搬走的托盘留下的陈旧 splat 绝不能发出倒车指令；实时
   自由空间射线穿过先验点时，该点必须消亡——这正是占据层用过的"回收"纪律：当时扫描回写
   没有与膨胀环一起重建，一次擦掉一格。
5. **槽位与验收门槛。** 通过既有的 `robot.yaml` → launch 参数 → 环境变量链路，用
   `local_planner.prior.backend` 选择它，与 `terrain_recognizer.backend`、
   `escape_policy.backend` 并列；不配置时行为与今天完全相同。先在 mesh 仿真里验证（先验扮演
   地图层，实时数据扮演 `state.obs` 层），再到真机：一段玻璃墙回放，纯实时规划会撞进玻璃，
   先验辅助的运行绕开它；以及一段移动障碍回放，只有先验时绝不能触发脱困。
   `test_escape_policy_slot.py` 必须原样通过。

### 3.6 世界模型三维导航（Amap ABot 级）

Amap 的 ABot 在可交互世界上叠加了一个**可导航世界模型**：数据层（`ABot-3DGS`，把扫描空间
变成可编程环境的数字孪生工厂；`ABot-PhysWorld`，保持生成数据的物理一致性）、导航基础模型
（`ABot-N`：跨场景室内外路线规划与空间理解）、操作基础模型（`ABot-M`），并由
predict → act → compare → self-correct 闭环收尾。ONS2 有数据层、没有学习模型层：今天的三维
导航从头到尾都是*几何的*（`map_planner` 在 `sliding_map` 上的膨胀 A\*、同一 `PlanPath` 契约
背后的 `octo_planner_ros1` 三维变体、识别器写入的踏面/平台标记）。目标是世界模型额外提供的
通行*可供性*——杂乱、无标识或从未见过的空间允许怎么走——而不是整体替换规划器。

1. **增量提议层，而不是新规划器。** 模型可以*排序或提议*路线与可供性区域；决定权仍在确定性
   链路。提议以额外的途经点 / 航点偏好交给既有 `PlanPath` 契约，于是同一套 `validatePath()`
   闸门、安装闸门与 `escape_route_gate.h` 验收规则会像对待 `mission_manager` 生成的路线一样
   筛它。幻觉路线必须*无法被安装*，而不只是"不太可能"——这与 §3.5 第 4 条是同一种权限划分
   （塑形，绝不触发），也是该特性能在默认不变规则下保持按需开启的原因。
2. **经由既有槽位进入，一个面一个槽。** 地形语义走学习型 `terrain_recognizer` 实例（工厂里
   的新后端，按固定 `type` 词汇发布 `TerrainObservation` / `TerrainScene`）；局部恢复走
   `local_planner.escape_policy.backend`（注册表已接受暴露 `create_policy(cfg)` 的点分模块）；
   路线可供性只需一个新槽位——`global_planner.affordance.backend`，与另外两个走同一条
   `robot.yaml` → launch 参数 → 运行时环境变量链路。
3. **`ABot-3DGS` 与 §3.5 是同一份资产。** 世界模型的数据层消费三维高斯场景；§3.5 已把
   splats 转成 PCD（`scripts/map_processing/ply_to_pcd.py`）喂给局部层，而
   [sim/](multifloor/sim/README.md) 是一座微型数字孪生工厂：`make_example_*.py` 创作地形、
   §3.4 的 SimReady 道具导入、以及可用探针验证的规划决策。训练/评估语料应建在这条流水线上
   而不是另起一条，这样一份场景无需重新导出就既是仿真回归 fixture，又是模型数据。
4. **推理留在权限路径之外。** VLA 级模型跑不动机器狗的计算板——SPEC 的板端预算正是把
   DINOv3 原型压到一次前向的同一约束（§3.1.4）。要么蒸馏到该预算内，要么跑在 VLM 终端已在
   用的边缘主机上，带硬超时；不可达、迟到或缺失时机器人照常导航。每个学习面都遵守弃权
   契约：`valid=false` / 不表态，绝不猜测（§3.1.5 的护栏——一个错误的 `stair_up` 会抑制
   脱困，把机器人困在真实楼梯脚下）。
5. **验收门槛。** 先在 mesh 仿真里证明——把 ABot 级可供性提议与随包演示的 A\* 基线对比，
   "更好"必须意味着更短或更宽，*并且*仍通过 `test_recognizers.js`——再到真机做两组回放：
   一条几何代价模型没有词汇描述的全新杂乱走廊，以及一次跨层交接。非回归是硬性的：新槽位
   未配置时，`probe_plan.js`、`probe_sweep.js`、`probe_nogo.py`、`probe_autonogo.py`、
   `probe_escape_contract.js`（均在 `multifloor/sim/.probe/` 下）与
   `test_escape_route_gate.cpp` 必须给出完全相同的判定。
6. **闭环最后做。** 定义 ABot 栈的 predict → act → 残差反馈自纠正，是 ONS2 最没准备好的
   部分：它需要能跨重启保留的逐次转移记录，而定位仍归 Odin1 MindSLAM 所有，因此任何
   预测-实际对比都必须在 `map` 坐标系里对一个不知道模型存在的位姿源进行。尽早记录残差
   （`/neupan/mission_escape_trace` 的形状是先例），但在有可纠正的存储语料之前，自纠正保持
   不在范围内。

### 3.7 融合 LingBot-Navi 做全局规划与局部动态规划

[LingBot-Navi](https://github.com/Robbyant/lingbot-navi) 把可复用的三维空间记忆、物体
grounding 与图像定位，与视觉语言骨干和用于坐标导航的轨迹解码器结合起来。其参考局部规划器
从当前渲染视图与位姿出发，跟随预测路线。ONS2 应把它集成为**既有规划器槽位背后的两个
适配器**，而不是把上游 demo 当作现成 ROS 规划器：已发布的 3DGS 执行示例只做运动学更新、
没有碰撞物理，因此动态障碍安全必须来自实时输入与 ONS2 的确定性闸门。

1. **`PlanPath` 背后的全局适配器。** 新增按需开启的
   `global_planner.backend: lingbot_navi` 适配器，对外提供既有的
   `nav_interfaces/srv/PlanPath` 契约。把 ONS2 的起点、目标、当前楼层坐标系与空间记忆翻译成
   路线请求，再返回 map 坐标系的 `nav_msgs/Path`。无路线、低置信度与超时都是失败，绝不编造
   航点。路线仍须通过 `validatePath()` 与 `mission_manager` 安装闸门；模型无法绕过它们注入
   路径。
2. **面向动态执行的局部适配器。** 以 `interface.mode: action` 选择
   `local_planner.backend: lingbot_navi`，保留既有 `nav_path` action、`stop_topic` 与
   `cmd_vel` 契约。用时间同步的实时相机/深度或投影 LiDAR 加 MindSLAM/TF 位姿替换上游 3DGS
   渲染器，并把每个预测的转向/前进动作转换成有界 `geometry_msgs/Twist`。实时点云间隙、
   footprint 约束与速度/加速度上限仍是权威。停止、抢占或无效观测必须把 `/cmd_vel` 置零；
   回退到 NeuPAN 需要显式交接，单发布者不变量绝不能破。
3. **空间记忆是先验，不是位姿权威。** 用 §3.4 与 §3.5 同一批场景语料与资产构建 LingBot-Map
   记忆，在模型需要的地方保留源 splats，并从同一来源派生 ONS2 几何。MindSLAM 仍是定位与
   楼层的所有者。LingBot-Navi 的图像定位估计只有在与当前 MindSLAM/TF 位姿的偏差处于配置
   范围内时，才可以参与路线请求；分歧、地图变化或记忆陈旧必须产生弃权，而不是重定位跳变。
4. **GPU 推理留在控制路径之外。** 上游版本要求 Linux x86_64、Python 3.10+、NVIDIA GPU 与
   CUDA 12.8，并在 H20-3E 硬件上报告评测结果。把模型跑在 ROS 适配器背后的边缘主机上，带
   硬性请求截止时间、序号与陈旧帧拒收；机器人侧适配器绝不能在推理上阻塞控制回调。主机
   不可达或迟到时，退化为失败的全局请求，或有控制的局部停车加确定性回退。在上游代码、
   权重与数据集的许可证完成审查之前，把它们保持为可选的外部依赖。
5. **验收门槛。** 先复现上游静态 SR/SPL 基线，再在 mesh 仿真里用移动障碍、遮挡、楼梯/坡道
   与受限/禁行区域，对照随包的 `map_planner` + NeuPAN 基线测试。比较成功率、SPL、最小
   间隙、安全干预次数与端到端延迟。最后做低速 ROS 1 与 ROS 2 回放，覆盖传感器掉线、推理
   延迟、记忆陈旧与移动障碍；后端未被选择时，所有既有探针与契约测试必须保持不变。

### 3.8 云端地图库 —— 地理坐标锚定的室内外地图、半径拉取与反向更新

云端地图库应把室外与室内地图统一索引到同一目录，并锚定地理坐标（WGS84 ↔ 局部 ENU ↔ 地图
坐标系），使机器狗能按用户给出的场景地址/POI 直接加载对应的室外与室内地图；或者在地图信息
丢失或定位退化时，依据剩余信息推理自身位置，并动态拉取一定半径内（示例 500 m，类似游戏中
人物的动态有效视野）的室外与室内地图。实时扫描还可与库中的历史地图比对，在置信度、审核、
冲突与回滚规则约束下，把增量更新提议回云端。来源：用户 **2026-12-19** 提议。
**状态（2026-12-19）：仅设计 —— 未开始；代码树内尚无云服务、地图目录、地理坐标元数据、
半径查询、缓存或反向更新流水线。**

**现有可复用件与新缺口（2026-12-19 核对）。** 当前可复用：本地地图加载路径
（`scripts/ons2_*.sh` 的 `--map=<name>`；`ros_ws|ros2_ws/src/map_planner/maps/` 下的
`<name>.yaml`/`.pgm` 与 `customer_file/` 下的 `<name>.bin`）；`scripts/lib/ons2_lib.sh` 的
`ons2_prepare_odin_reloc_config`（写 `custom_map_mode: 2` 与
`relocalization_map_abs_path`）；`ros_ws/scripts/odin_load_map.py`（ROS 1 驱动
`device_mode`/`load_map`/`reset_initial_pose` 服务）；`web_console` 的本地地图枚举与启动；
ROS 1 `floor_manager` 与 `robots/go2/floors.yaml`（`SwitchFloor` / `arrived_at_floor`：暂停
任务、零速度、替换地图与 `.bin`、重启 Odin 驱动、等待稳定 TF、清空 `sliding_map`）；以及
`pcd_to_pgm.py`、`pointcloud_saver`、`pcd2pgm`、MindCloud Studio 与 §3.3 Real2Sim 的
Q9000 → USDZ/PGM 等地图生产工具。局限：楼层/地图项都是本地文件，每层各自独立原点、没有
地理锚；`floor_manager` 仅 ROS 1，MindSLAM 不能热切换地图，因此切换只能走“停车 → 改写 →
重启 → 重定位”流程；上述工具均不产出 WGS84 锚点、版本或上传。README 宣传 Odin RTK
Fusion，`.gitmodules` 也登记了可选子模块 `odin_rtk_fusion`（Odin-RTK），但当前检出中该子模块
未初始化/为空，`scripts/odinRTK/README.md` 也只是占位——代码树内没有 RTK 接入/质量判定/
融合代码或 ROS 槽位，且基础款 L2-W 不带 GPS/RTK。完全缺失：云端目录/API/鉴权、地理/场馆/
楼层索引、WGS84↔ENU 变换、半径查询与预取、缓存淘汰策略、实扫与地图比对的变化检测、审核/
版本发布/回滚及隐私控制。

1. **统一目录与不可变地图包。** 用稳定地图 ID（含别名、场景地址/POI 元数据、覆盖多边形/
   楼层范围）统一索引室外地图与室内（建筑/楼层/场馆）地图，并携带显式大地锚点：WGS84 原点
   （经纬度及椭球高/大地水准面高约定）、ENU 偏航、WGS84 ↔ ECEF ↔ ENU ↔ 地图坐标系变换，以及
   实测控制点/残差。每张室内地图还带建筑锚点与逐层局部变换；现有各层独立原点必须显式映射，
   不能假定共享。每个包列出产物（`<map>.yaml/.pgm`、MindSLAM `.bin`，以及来自 §3.3–§3.5 的
   可选 PCD/3DGS/USDZ）、大小、校验和、分辨率、坐标系名、兼容的驱动/ONS2 schema、版本/
   父版本、来源（扫描机器人、许可、场地方）、`observed_at`/新鲜度、置信度与生命周期状态
   （draft/published/deprecated/recalled）。目录是带读写 API、按场地/机器人鉴权的外部服务，
   绝不进入机器人控制路径；清单与包在入库或激活前必须校验（校验和与签名）。门槛：schema
   校验拒绝缺失锚点、坐标系不匹配与坏校验和；锚点对实测控制点往返误差在场地配置容差内；
   打包测试离线可用；功能关闭时既有本地 `--map` 加载不变。

2. **按地址/场景显式加载与半径动态视图。** 显式路径：用户给出地址、POI、场景或地图 ID，
   服务解析所在室外地图与建筑/楼层室内地图；机器人把清单/产物下载到容量受限的本地缓存并
   校验，且仅在驻停/静止时通过既有“停车 → 替换 → 重定位”交接激活（`floor_manager` 是
   ROS 1 参考）。地址有歧义时必须给出候选或询问操作员，绝不静默猜测。隐式路径用于地图信息
   丢失或定位退化：根据最后已知地理位姿、RTK 解质量、Wi‑Fi/BLE/UWB 指纹、视觉场景识别与
   IMU/运动历史推断候选场景/位置/楼层，并给出置信区间；围绕估计位置查询并拉取与可配置半径
   相交的室外地图和室内地图的并集（500 m 是起点示例，可按场地/机器人调整；这个半径即当前
   情形下有效的地图视野）。按可能性/距离、所在场馆/楼层、规划路线/下一层排序；沿路线后台
   预取；执行过期/陈旧判定、带宽/电量/网络预算，以及车端存储配额（LRU 加固定的当前/任务
   地图）。断网或云端不可达时回退到缓存地图并显示陈旧标记；推理置信度过低或存在多个不兼容
   候选时必须弃权并询问，不能拉取猜测地图。门槛：显式地址/ID 加载到预期室外 + 室内地图集；
   模拟丢失地图信息的场景能在配额内解析出正确半径集合；下载中断或缓存淘汰绝不损坏/删除
   活动地图；移动中不激活地图；歧义场景弃权。

3. **室外 RTK 重定位、室内地理锚点与切换。** 室外在地理参考坐标系中导航：把 Odin SLAM
   里程计与 RTK/GNSS GGA 融合（例如 `.gitmodules` 固定的 Odin RTK Fusion 路径或等价外部
   RTK 输入），并按解质量分级——固定解、浮点/单点解、RTK 失锁必须严格区分。把解协方差带入
   位姿不确定度：固定解支持正常室外导航；浮点/单点解是降级模式，扩大不确定度并收紧速度/
   运行边界；RTK 失锁回退到 MindSLAM 局部重定位/航位推算，不确定度随时间增长，绝不宣称
   固定全局解。不确定度超阈值或扫描与地图不符时停车/弃权。室内定位仍由 MindSLAM `.bin`
   在建筑/楼层地图坐标系中重定位，地图的地理锚点只用于目录检索与室内外对齐，不代表 GNSS
   在室内可用。出入口/门/坡道是带共享控制点的切换点：暂停并零速度，验证两个定位假设在范围
   内一致，再切换地图并重启重定位（MindSLAM 不能热切换）；不一致则保持当前地图或停车。
   同一时刻只能有一个位姿/坐标系权威。门槛：RTK 固定/浮点/失锁与延迟固定解回放显示所要求的
   降级与告警；室外锚点与室内锚点往返检查通过；切换仅在稳定且对齐时成立；不带 RTK 的平台
   （含基础款 L2-W）保持功能禁用或明确报告不支持，而不是静默降级。

4. **反向更新：变化检测、审核与回滚。** 导航中把实时扫描/点云（`/odin1/cloud_slam`、
   扫描、关键帧或等价输入）用已验证位姿投影，与历史地图及 §3.5 先验/场景资产比对。检测
   新增、变化与删除，但通过跨帧/跨次访问的时间持续性要求与移动人车、阴影、灰尘、位姿漂移
   过滤，拒绝瞬态几何；单帧扫描绝不能改写地图。生成严格绑定基础地图版本的增量包，带证据
   哈希/帧、位姿/RTK/重定位置信度、场地/地图 ID 与来源。只有场地方/操作员策略明确允许时
   （例如充电/Wi‑Fi/知情同意）才加密并鉴权上传；默认不上传原始相机图像。云端检查基础版本，
   对不重叠区域的并发编辑做拒绝或合并，把冲突及可疑/结构性/楼层/大范围变化隔离进人工审核，
   并在审核策略通过后才原子发布新的不可变版本（仅当显式配置时才允许低风险高置信类别自动
   发布）。保留审计日志与一步回滚；机器人只消费已发布版本，绝不自批自己的上传。隐私与
   访问控制覆盖场地/机器人授权、保留/删除、PII 最小化、加密存储与签名清单。门槛：离线回放
   植入新增/变化/删除与移动物体，能接受持续变化并拒绝移动物/低置信增量；过期基础版本/
   冲突上传被拒绝或隔离；回滚恢复上一版本；关闭模式不上传任何数据，导航与探针保持不变。

5. **分阶段交付、安全边界与排期优先级。** 按阶段交付并设门槛：**阶段 A** 目录/地图包
   schema、地理变换与离线校验，加本地缓存骨架（无需联网）——门槛见第 1 条；**阶段 B**
   显式地址/场景加载、校验和与驻停原子激活——门槛见第 2 条显式路径；**阶段 C** 半径推理/
   预取/过期与丢失地图弃权——门槛见第 2 条隐式路径；**阶段 D** 室外 RTK 固定/浮点/失锁
   处理、室内锚点与室内外切换，复用 §3.3/§3.4 地图资产——门槛见第 3 条；**阶段 E** 实扫与
   地图差分、审核/冲突/回滚及隐私控制——门槛见第 4 条。全阶段通用规则：陈旧或未验证地图
   必须标记，绝不静默当真；云/网络失败降级为缓存/离线行为；校验/鉴权/schema 失败拒绝该包；
   歧义时停车/询问；地图切换要求机器人静止且重定位稳定；任何云端调用不得阻塞控制；默认
   不改既有 `--map`、`floor_manager` 与探针路径。本条是 §3.8 的常规优先级（不新增 §3 优先级
   例外）：它依赖 §3.3 Real2Sim/资产工具提供场景包，与 §3.4–§3.7 的地图/先验消费方互补，
   并复用本地地图加载与 `floor_manager` 交接而不是替代它们。后续自动排期应把它排在 §3.0
   L2-W 与 §3.3 例外之后、现有 §3.1–§3.7 工作之后；批准后阶段 A 是第一个自包含增量。

---

## 4. 兼容性规则（不得回退）

- **默认不变。** 不配置时仍是 `stuck_escape`，也不启动地形节点。
- **消息超集。** `TerrainObservation` 覆盖旧版 `/stair_gait/status` JSON 暴露的全部字段——
  `state`、`steps`、`rise`、`span` 对应 `legacy_state`、`steps`、`rise_m`、`span_m`——并额外
  提供 `confidence`、`geometry`、`backend` 与 `instance`；节点同时重发布该旧版 JSON
  （`state`、`steps`、`rise`、`span`）。只有在旧版驱动节点仍占用该话题时才关闭重发布
  （`publish_legacy: false`）；同一话题两个发布者是 bug，不是特性。
- **一份旧版结论。** 无论跑多少个实例，`/stair_gait/status` 始终是一份归约后的结论，且只有
  与前方走廊重叠的实例可以投票。否则侧向区域就能在机器人正走向楼梯时抑制脱困。
- **同一套测试。** 新脱困策略只有通过参考套件才被接受；新地形后端只有在其输入缺失时退化为
  `valid=false` 而不是给出猜测，才被接受。
- **新本体，不改默认。** L2 桥接只由新的机器人 profile 按需选择；所有既有 profile、launch
  文件与探针保持当前行为，任何默认启动都不得依赖厂商 SDK。
