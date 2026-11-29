# 功能清单与验收状态

更新于 2026-11-20。本页是功能进度的统一入口。方法签名由 [API 手册](api/README.md) 维护，消息字段由 [proto/messages](../proto/doso/messages) 定义，运行命令与最近测试结果见 [TESTING.md](../TESTING.md)。新增功能时同步这三处。

“本地已测”表示真实 Rust/gRPC 或 Python 服务边界使用测试源通过相应检查，不表示机器人动作通过。下面逐项区分已有代码、数据/执行责任方和现场证据。未列现场通过的功能均未完成真机验收。

## 当前本地交付入口

V1 本地控制与观测直接使用 `BrainstemClient → 13145`，不依赖 `5052`。`DosoClient → 5052` 只保留地图、导航、任务等 LingTu 高层合同，等对应 owner 的统一入口部署后再启用。

| 入口 | 已覆盖 | 当前状态 |
| --- | --- | --- |
| `BrainstemClient` | 控制状态、Profile、电压、电机状态、IMU/关节流、租约、站坐、阻尼软急停 (`damp`)、速度、`External` 逐关节外控 | 2026-11-20 通过 5 GHz 真机系统状态读取、15 分钟并发观测与 IMU 校准验收；`v0.0.1` `External` 服务与仲裁/SafetyGate 已完成本地闭环单测，待随 `v0.0.1` 上机并完成控制动作安全窗口验收 |
| `DosoClient` | 七域高层协议 | 本地合同已测；机器狗 `5052` 未部署，不计入当前真机入口 |

## 连接与公共合同

| 功能 | 接口或代码 | 责任方 | 验证与限制 |
| --- | --- | --- | --- |
| 连接、协议握手、三项身份 | `connect`、`with_config`、`system().info()`；[client](api/client.md) | Rust Tonic、System.Handshake；身份读设备配置与发布元数据 | 本地已测版本不兼容、缺身份字段、拒绝和超时；现场观察桥三项均缺失，正式机端握手未验收 |
| 显式重新连接和握手 | `reconnect(&mut self)`；[实现](../doso-sdk/src/client/mod.rs) | 原 Endpoint、同一凭据和 TLS 配置 | 本地检查新 TCP、刷新身份、失败保留旧快照；已知 UUID 改变/消失拒绝。既有流由应用重建，不重放命令、不自动申请控制 |
| 凭据与加密 | `Config.api_key`、`tls_ca_certificate` | gRPC metadata、系统根/私有 CA、机器人 listener | 本地已测鉴权与 TLS；设备正式证书/ACL 和正式端点部署未验收 |
| 错误、回执、未知提交 | [Error/Receipt 合同](results.md) | 原业务 owner 与 SDK | 本地已测请求身份、标准码、结构化原因、终态和应答丢失；接纳不等于动作完成 |
| 订阅生命周期 | `watch_*`、Teleop、ExternalControl | 服务共享最多 8 个长流名额 | 本地已测取消、源错误、断流和额度释放。Brainstem 直连 IMU 和关节的 15 分钟真机结果见[观测流验收](REAL_ROBOT_ACCEPTANCE_MATRIX.md#3-imu关节-100hz状态查询和电压) |

## system

[接口](api/system.md) · [Rust](../doso-sdk/src/system) · [消息](../proto/doso/messages/system.proto)

| 功能 | API | 实际来源 | 验证与限制 |
| --- | --- | --- | --- |
| 固件版本、机器人版本、永久 ID | `info` | 运行发布元数据、RobotConfig/RunPlan 型号、`DOSO_DEVICE_ID` | 本地来源与格式已测；研发机已写 UUID，正式机端 SDK 读回未测 |
| 服务响应、运行摘要 | `ping`、`state` | Gateway | 本地已测；ping 不证明可运动 |
| 类型化整机状态 | `robot_status` | Product 状态、就绪、native 软件急停 | 本地已测；硬件急停与完整综合健康无统一来源，保持未知 |
| 健康与故障覆盖 | `health`、`faults`、`watch_faults` | driver.control、driver.health、navigation.control_loop | 本地已测来源覆盖与缺失；空故障列表不证明整机健康，BMS 等未覆盖 |
| 数据与运动就绪 | `readiness`、`readiness_state` | 现有 readiness owner | 本地已测类型转换和未知字段；现场整机就绪未验收 |
| 能力、会话、产品模式 | `capabilities`、`session`、`product_status` | ProductControl、当前 Host 配置 | 本地已测公开字段投影；不暴露云管理凭据，不允许设备修改云归属/授权/规则 |
| 电源信息 | `observations().motor_voltages()` | Brainstem `GetVoltage`，读取电机母线电压 | V1 使用已有电压接口；电池百分比与充电状态后续按实际 BMS 来源开放 |

## motion

[接口](api/motion.md) · [Rust](../doso-sdk/src/motion) · [消息](../proto/doso/messages/motion.proto) · [外部控制器消息](../proto/doso/messages/controller.proto)

| 功能 | API | 实际责任方 | 验证与限制 |
| --- | --- | --- | --- |
| 站起、坐下 | `stand_up`、`sit_down` | native 仲裁 → lingtu-driver → Brainstem | 本地准入/ACK 已测；真机动作、与请求关联的动作完成及中途停止未验收 |
| 电机输出门 | `enable_motors`、`disable_motors`、`control_status` | 同上，Brainstem 提供独立读回 | 本地拒绝、身份与映射已测；未执行现场使能/失能 |
| Profile 查询与切换 | `profile`、`switch_profile` | Brainstem profile 事务（`v0.0.6+` 支持站立态与零速行走在线平滑切模，以及趴地切模） | 本地已测；切离体高且低于 `0.425 m` 时引擎先平滑回升至标准站高 `0.44057 m` 再交接 |
| 控制权申请与释放 | `claim_control`、Teleop `claim`/`release_control`/`close` | native operator session、driver lease | 本地已测拒绝、再申请、释放与断线清理；现场争抢和 lease 过期未验收 |
| 当前控制权 | `control_state`、`watch_control_state`、Teleop `control_state` | native OperatorMotionStatus | 本地已测最多 50Hz 快照与过期未知；不是不丢失的逐次失权事件日志 |
| 受控连续速度 | `teleop`、`publish_velocity`、`send_velocity` | 双向 gRPC → native 仲裁 → driver | 本地 50Hz 发布与独立 ACK 已测；机体系 XY m/s、yaw rad/s，现场遥操作与延迟未测 |
| 停止、急停、复位与恢复 | `stop`、`emergency_stop`、`clear_emergency_stop`、`resume` | 原安全链与 native owner | 本地已测；`resume` 是恢复接收新命令，不是摔倒自恢复。Grounded/Transitioning 无 walking lease 时 stop 仍可能 `lease_missing`，物理停稳未验收 |
| 身体、电机与运动状态 | `body_state`、`watch_body_state`、`control_status`、`status`、`watch_state[_at]` | Brainstem 只读源、Gateway 状态投影 | 本地已测；身体为源事件，运动缓存目标 1–100Hz，不代表传感器新样本 |
| 速度与里程计 | `velocity`、`watch_velocity`、`odometry`、`watch_odometry` | SLAM/定位里程计缓存 | 本地映射、坐标与缺失已测；里程计 **10Hz**，速度高频流可重复约 10Hz 源样本 |
| Builtin/External 接管 | `controller`、`external_control`（SDK/Brainstem 双层策略内核） | `Brainstem` `RobotExternalControl` (`v0.0.1`) + `RealJoint` 5 项 MIT `SafetyGate` | **服务端已实装并完成本地单测，待真机部署与实机验收**。`v0.0.1` 在 `:13145` 挂载 `RobotExternalControl`，共享唯一 `RealJoint`/`RealImu`/`ControlArbiter`，受内置互斥、`YUNZHUO` 物理抢占与 `Disable`/`Damp` 瞬时切断保护 |
| 动作库 | `list_gestures`、`play_gesture`（`robot.sport()` / `robot.motion()`） | Brainstem `ListGestures` / `PlayGesture`（`DOSO_GESTURES_DIR`，默认 `/opt/doso/data/gestures/{index,library}.json`，兼容 `/home/sunrise/gesture-library/gestures/`） | 6 层（Proto/Rust/网桥/FFI/C++/Python）已接入并通过本地单测；支持 Rust `doso-brainstem` 35 动作外置动作库与全链路 `ListGestures`/`PlayGesture` |
| 机身高度调节 | `body_height_status`、`set_body_height`（`robot.sport()` / `robot.motion()` / `brainstem-cpp`） | Brainstem `GetBodyHeightStatus` / `SetBodyHeight`（`height` / `height_th3f11`，范围 `0.15–0.44057 m`，速率 `0.12 m/s`，普通档限速 `vx 1.5 / vy 0.6 / yaw 1.0`） | 全链路（Proto/Rust/网桥/FFI/C++/Python/`brainstem-cpp`）已接入并通过本地单测；体高模式下 `SitDown` 自动先回升标准站姿再坐下 |
| 速度档位 | `speed_mode`、`set_speed_mode`（`robot.sport()` / `robot.motion()` / `MotionBoardClient` / `brainstem-cpp`） | Brainstem `GetSpeedMode` / `SetSpeedMode`（`NORMAL` 走策略 `command_limits`，`HIGH` 放开至 `2.5 m/s`） | 全链路（Proto/Rust/网桥/FFI/C++/Python/`brainstem-cpp`）已接入并通过本地单测 |
| Euler、步态 | 尚无公开整机 API | 需 Brainstem/driver 实际执行能力与范围 | **未实现**；未生成空壳成功接口 |
| 阻尼软急停与摔倒恢复 | `damp()`、`recovery_status`、`recovery_{enter,enable,heartbeat,start,cancel,exit}` | Brainstem `Damp` + `RobotRecovery`（`policy_estimator_actor.onnx` + 20ms `clockTimer` tick） | 6 层（Proto/Rust/网桥/FFI/C++/Python）与 Brainstem 合并包 `v0.0.2-unified` 已完成本地验证；待机端上电后完成切换与实机验收 |

## localization

[接口](api/localization.md) · [Rust](../doso-sdk/src/localization) · [消息](../proto/doso/messages/localization.proto)

| 功能 | API | 实际责任方 | 验证与限制 |
| --- | --- | --- | --- |
| map 位姿与持续观察 | `pose`、`watch_pose` | LingTu SLAM/定位缓存 | 本地坐标、过期与错误已测；目标最高 100Hz 缓存推送不等于 SLAM 100Hz；现场定位未验收 |
| 定位质量与状态 | `status`、`state` | 当前定位 owner | 本地未知状态、fresh 与缺失映射已测；完整源时钟仍待补 |
| GNSS 地理位置 | `location`、`watch_location` | 已装配 GNSS 来源 | 本地 1Hz、无 fix 不带旧坐标已测；真机 GNSS 型号与来源未验收 |
| 全局/种子重定位 | `relocalize` | SLAM/定位 owner | 本地参数、回执与错误已测；实际地图匹配、失定位恢复未验收 |

## maps

[接口](api/maps.md) · [Rust](../doso-sdk/src/maps) · [消息](../proto/doso/messages/maps.proto)

| 功能 | API | 实际责任方 | 验证与限制 |
| --- | --- | --- | --- |
| 地图清单 | `list` | mapd | 本地已测；真机地图服务未验收 |
| 保存、查询、等待结果 | `save`、`operation`、`wait` | mapd 保存事务 | 本地成功/失败/超时/身份已测；实机落盘、重启恢复未验收 |
| 加载地图、进入建图 | `load`、`start_mapping` | ProductControl switch | 本地 session 校验与事务已测；可能重启 Gateway，现场切换后补查原事务未验收 |
| 产品事务补查 | `product_operation`、`wait_product_operation` | ProductControl | 本地终态、拒绝与未知提交已测；重连不自动重发切换 |
| 保存地图 PCD | `point_cloud` | mapd 保存文件 | 本地分块、大小/身份、错误与取消已测；不是实时原始 LiDAR |
| 保存地图栅格 | `grid` | mapd 栅格产物 | 本地尺寸、未知值、来源拒绝已测；不替代三维规划 |
| 地图编辑与独立建图状态流 | 尚无完整公共合同 | 对应地图/SLAM owner | **未完成**；现有保存操作状态与 Product 状态可查，未伪造统一建图进度 |

## navigation

[接口](api/navigation.md) · [Rust](../doso-sdk/src/navigation) · [消息](../proto/doso/messages/navigation.proto)

| 功能 | API | 实际责任方 | 验证与限制 |
| --- | --- | --- | --- |
| XYZ/yaw 到点与任务限值 | `go_to`、`go_to_with_options` | 原 GoalService → nav.commands → native navd | 保留原调用；新增可选 m/s 限速、米制到达半径；本地验证参数传递，实机到点未测 |
| 只读规划预览 | `preview_plan` | ControlCommandService → native preview_plan | 本地验证没有创建/改变任务；返回真实可行性、XYZ 路径、距离/耗时。只读预览不授权运动 |
| 任务身份与终态 | `task`、`watch`、`wait` | native 导航任务投影 | 本地终态/身份/错误已测，任务快照目标 50Hz；等待超时不自动取消 |
| 暂停、恢复、取消 | `pause`、`resume`、`cancel` | 原任务控制 owner 与运动 guard | 本地同任务身份与拒绝已测；实机停稳/恢复未测 |
| 运行中限速 | `set_speed_limit` | 原 control_task(speed_limit) → native navd | 本地参数和回执身份检查；不绕过产品速度上限，现场效果未测 |
| 导航状态与路线 | `status`、`path`、`route`、`watch_path` | 原 nav 状态/路径缓存 | 本地 XYZ/新鲜度与流已测；旧路径高度回退规则见 API，不声称新鲜 3D 测量 |
| 多航点巡检 | 归 `tasks` 的巡检入口 | 已有 nav.inspection 与 native task owner | 不在 SDK 新建顺序 go_to 循环或第二套执行器，见下方 tasks 记录 |

## observations

[接口](api/observations.md) · [Rust](../doso-sdk/src/observations) · [消息](../proto/doso/messages/observations.proto)

| 功能 | API | 实际来源 | 验证与限制 |
| --- | --- | --- | --- |
| IMU 源事件 | `listen_imu` | Brainstem ListenImu | 已校准为机体系角速度 `rad/s`、体坐标系 `linear_acceleration`（`m/s²`，约 `9.8 m/s²`）、四元数及单调时钟，由 `measure_brainstem` 逐帧校验。连续交付见[真机验收第 3 项](REAL_ROBOT_ACCEPTANCE_MATRIX.md) |
| 单关节/整帧事件 | `listen_joint` | Brainstem ListenJoint | 16 轴已读通，逐轴长稳结果见[真机验收第 3 项](REAL_ROBOT_ACCEPTANCE_MATRIX.md)。索引见[关节编号](api/observations.md#doso-thunder-16-轴编号) |
| 电机状态、温度、原始错误 | `motors` | Brainstem GetMotorState | 本地字段与错误已测；无统一有效位和采样时间，离线默认值不证明健康 |
| 电机母线电压 | `voltage` | Brainstem `GetVoltage`，CAN 参数查询 | 16 路静态及 15 分钟并发周期查询均已实测；各窗口结果见[测试记录](../TESTING.md) |
| 相机状态与 JPEG | `camera_status`、`camera_frame`、`watch_camera` | 现有 JPEG relay、媒体访问规则 | 真机 go2rtc producer 修复后 LAN relay/WHEP 与 5/5 JPEG 窗口通过；临时桥 SDK 单帧已通过；正式 5052 未部署，冷启动就绪语义仍需正式 Gateway 验收 |
| 类型化帧与源相机内参 | `camera_sample`、`watch_camera_samples`、`camera_calibration` | relay 发布序号、真实相机 CameraIntrinsics | 真实 relay 连续 10 帧/序号 1–10 已通过（需预热）；正式 5052、内参对应关系、手机渲染仍未验收 |
| 实时扫描/地图显示点云 | `watch_point_cloud`、`CloudFrame::decode` | CloudViewer 显示发布器 | 本地缓存/reset/颜色/跨线程/超大帧已测；PCLD v2 为量化预览，地图约 4Hz/扫描约 10Hz，真机流未验收 |
| 场景摘要 | `scene` | 当前场景图缓存 | 本地已测；取决于 Host 所装配感知服务 |
| 光照 | 只有 `LightSample` 消息 | 未找到实机传感器适配器 | **没有读取 RPC**；设备选型和来源待确认 |
| 采样/上报配置、码率、原始点云 | 当前无统一写 API | 需设备/媒体 owner 提供配置和反馈 | **未实现**。现有 watch 不改变传感器采样率；不把 SDK 丢帧限速当硬件配置 |

## tasks

[接口](api/tasks.md) · [Rust](../doso-sdk/src/tasks) · [消息](../proto/doso/messages/tasks.proto)

| 功能 | 接口范围 | 实际责任方 | 验证与限制 |
| --- | --- | --- | --- |
| 自然语言/高层指令 | `send_instruction` | 现有 AgentPlanner/指令入口 | 本地准入、原文本、回执与未知提交已测；没有 Run ID 时不能声称可追踪 |
| 当前 Agent Run | `get_run`、`get_run_state`、`watch_run`、`Run::state` | 当前 Agent Run owner | 本地类型/状态/50Hz快照/取消订阅已测；不是永久历史数据库 |
| 取消 Agent Run | `cancel_run` | 原任务 owner | 本地请求身份、拒绝和错误已测；实际任务取消未验收 |
| 巡检路线与多航点执行 | `inspection_routes/inspection_route/put_inspection_route/delete_inspection_route`；`start_inspection/inspection_tasks/inspection_task/watch_inspection/pause_inspection/resume_inspection/cancel_inspection/inspection_report` | 原 nav.inspection、native task owner、现有 journal/录制流程 | Rust/gRPC 与共享 owner 接线已完成，本地合同和原 HTTP 回归已测；真实轨迹、证据采集和物理停止未验收。不能把路线保存视为执行完成 |
| 巡检留存任务列表 | `inspection_tasks`，可按地图/路线过滤并包含终态 | 原 InspectionTaskTimeline | 本地过滤、终态、条数钳定、实际retention与时间已测；这是有限留存投影，不是Agent历史数据库 |
| 统一跟随、Agent 历史与多轮续接 | 当前无稳定统一类型接口 | 对应任务 owner | **未完成**；文本能表达某意图不代表具备该功能的稳定 API |

## 部署与交付

| 项目 | 已有内容 | 还未验收 |
| --- | --- | --- |
| Rust 交付 | GitHub `rust` 分支、Cargo Git/path 依赖、Linux/Windows CI、打包验证、API/示例 | 正式 V1、客户独立接入、命名型号兼容表 |
| Android | 独立 Rust bridge、host 合同测试 | APK/手机实装、真实相机/点云渲染与性能 |
| 研发机身份 | THUNDER-DEV-001；永久 UUID `d82a831a-2e86-4b46-975b-3d42473583b7` 已登记并写入配置 | 正式 Gateway 三项身份读回、固件统一发布；不等于已绑定客户或开启云 |
| 正式机端链路 | Brainstem `13145` 直连 SDK 已有客户端和只读历史证据 | Rust/C++ SDK 直连控制动作（站/坐/走/`damp`）的现场安全验收；`5052` Gateway 与 `External`/`Recovery` 不属于当前收敛交付范围 |
| 云端 | SDK 本地 Teleop；robot-cloud 用户授权会话在机端桥接进入同一 Teleop | Claim/Hold/Release 本地闭环已通过；线上 Gateway、真机持权、速度载荷、许可/断云与公网视频按 `robot-cloud 进度`验收 |

现场历史事实及失败原因保留在 [TESTING.md](../TESTING.md#现场记录)，不把新源码、本地测试或短时连续读取写成整机已交付。

## 下一步验收顺序

1. 在已通过的 5 GHz 直连基线上，把并发观测扩到 1 小时。正式机端三项身份、权限与证书、断连重建分别验收。
2. 在具备现场动作条件时，分别验收站坐、电机门、50Hz 遥操作、失权/断线停止与 `damp()` 柔顺泄力阻尼。已接纳姿态的中断能力由底层确认。
3. 用真实地图验收保存/加载/重定位、预览/到点/限速、暂停/恢复/取消和巡检，逐项记录原任务身份与物理停止。
4. 电源电压沿用现有电机母线接口。光照、外设/灯光和充电桩按设备协议接入；`External` 随 `v0.0.1` 在本地完成闭环验证后进入安全窗口实机验收，姿态/步态与 `Recovery` 按后续计划单独评估。
