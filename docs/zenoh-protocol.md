# DOSO Zenoh 通信协议与 Keyspace 规范

DOSO-SDK 与 `doso-brainstem` 已采用**纯 Rust Zenoh (`zenoh 1.10`) + Protobuf (`prost 0.14`)** 作为统一的一等主通信层，并保留双栈兼容能力（`http://` / `https://` 走原有 gRPC，`zenoh://...` 走纯 Rust Zenoh）。

---

## 1. 端点 URI 与传输模式

`RobotClient::connect(endpoint)`（以及 FFI / Python / C++ / Android / `doso-rl-runner`）根据 URI 自动选择传输栈：

| Endpoint 示例 | 底层传输 | 默认 Keyspace 前缀 | 适用场景 |
| :--- | :--- | :--- | :--- |
| `zenoh://192.168.66.190:7447` | Zenoh TCP | `doso/default` | 标准局域网 / 同机默认连接 |
| `zenoh://192.168.66.190:7447/thunder-04` | Zenoh TCP | `doso/thunder-04` | 多机群控命名空间隔离 |
| `zenoh+quic://192.168.66.190:7447` | Zenoh QUIC (TLS 加密 + 多路复用) | `doso/default` | Wi-Fi / 4G / 弱网低抖动控制（推荐） |
| `zenoh+udp://192.168.66.190:7447` | Zenoh 可靠 UDP（默认自动附加 `?rel=1`） | `doso/default` | 低延迟局域网控制（需服务端监听 `udp/...:7447?rel=1`；弱网推荐 `zenoh+quic://`） |
| `zenoh+tls://robot.example.com:7447` | Zenoh TLS (支持自定义 `tls_ca_certificate`) | `doso/default` | 跨网段加密控制 |
| `zenoh+ws://robot.example.com:7447` | Zenoh WebSocket | `doso/default` | 代理 / 防火墙穿透场景 |
| `zenoh://peer` | Zenoh Multicast 自动发现 (Peer 模式) | `doso/default` | 免 IP 局域网发现（需服务端显式开启 `--zenoh-scouting true`） |
| `tcp/127.0.0.1:7447` / `quic/...` | 原生 Zenoh Locator | `doso/default` | 直接传入原生 Zenoh Locator |
| `http://192.168.66.190:5052` / `https://...` | 兼容层 HTTP/2 gRPC | — | 兼容旧版客户端 / LingTu / 云端过渡 |

> **共享内存（SHM）与 200Hz 遥测说明**：
> - Zenoh 透明共享内存优化默认阈值 `message_size_threshold = 3072 B`（默认池 16 MiB），仅作用于大于 3 KiB 的同机大负载（如相机帧、点云、地图块），且在服务端默认关闭（需通过 `--zenoh-shm true` 显式开启，避免 RT 进程锁定额外 SHM 池）。
> - 200Hz `ImuSample`（~100 B）与 16-DOF `JointSample`（~550 B）低于 3072 B，在 Zenoh 模式下走低延迟 `Express + Drop` Pub/Sub + 客户端非阻塞 `RingChannel`；Board-A 板内 200Hz 零拷贝闭环控制由独立 POSIX 共享内存 `doso-shm-ipc`（`--shm-enabled`）提供。

---

## 2. 统一 8 域 Zenoh Keyspace

所有消息负载均为**原始未加 HTTP/2 封装的 Protobuf 字节（`doso.v1.*`）**，可直接被外部 `zenoh-python`、`zenoh-cpp`、`z_sub` 或 `zenoh-bridge-ros2dds` 订阅解析。

### 2.1 高频遥测与事件流（Pub/Sub）

| Zenoh Key（前缀 `{prefix}` 默认 `doso/default`） | Protobuf 消息 | QoS 策略 | 说明 |
| :--- | :--- | :--- | :--- |
| `{prefix}/obs/imu` | `doso.v1.ImuSample` | `RealTime` + `Drop` + `Express` + `RingChannel(4)` | 200Hz IMU 广播（`doso-brainstem` 直发） |
| `{prefix}/obs/joints` | `doso.v1.JointSample` | `RealTime` + `Drop` + `Express` + `RingChannel(4)` | 200Hz 16-DOF 关节状态广播（`doso-brainstem` 直发） |
| `{prefix}/obs/camera/frame` | `doso.v1.CameraFrame` | `InteractiveHigh` + `Drop` + `RingChannel(16)` | 相机原始帧流（透传 `authorization`） |
| `{prefix}/obs/camera/sample` | `doso.v1.CameraSample` | `InteractiveHigh` + `Drop` + `RingChannel(16)` | 带标定与时间戳的相机采样流（透传 `authorization`） |
| `{prefix}/obs/cloud` | `doso.v1.CloudFrame` | `InteractiveHigh` + `Drop` + `RingChannel(16)` | 实时点云帧流 |
| `{prefix}/motion/body_state` | `doso.v1.BodyState` | `InteractiveHigh` + `Drop` + `Express` | 机身姿态/状态变化 |
| `{prefix}/motion/control_state` | `doso.v1.ControlState` | `InteractiveHigh` + `Drop` + `Express` | 控制权与租约状态 |
| `{prefix}/motion/state` | `doso.v1.Snapshot` | `InteractiveHigh` + `Block` | 运动综合状态快照流 |
| `{prefix}/motion/velocity` | `doso.v1.VelocitySample` | `RealTime` + `Drop` + `Express` | 实时速度反馈 |
| `{prefix}/motion/odometry` | `doso.v1.OdometrySample` | `RealTime` + `Drop` + `Express` | 实时里程计 |
| `{prefix}/localization/pose` | `doso.v1.PoseSample` | `RealTime` + `Drop` + `Express` | 定位位姿流 |
| `{prefix}/localization/location` | `doso.v1.GeographicLocation` | `InteractiveHigh` + `Block` | GNSS 地理位置流 |
| `{prefix}/navigation/path` | `doso.v1.NavigationPath` | `InteractiveHigh` + `Block` | 导航规划路径流 |
| `{prefix}/navigation/task` | `doso.v1.Task` | `InteractiveHigh` + `Block` | 导航任务状态流 |
| `{prefix}/system/faults` | `doso.v1.FaultReport` | `InteractiveHigh` + `Block` | 系统故障流 |
| `{prefix}/tasks/run` | `doso.v1.Run` | `InteractiveHigh` + `Block` | 任务运行状态流 |
| `{prefix}/tasks/inspection` | `doso.v1.InspectionTask` | `InteractiveHigh` + `Block` | 巡检任务状态流 |

> 对于按请求参数过滤或携带独立生命周期的流，服务端在打开握手回复的 `attachment["topic"]` 中协商直发广播主题 `{prefix}/{topic_suffix}` 或会话隔离主题 `{prefix}/{topic_suffix}/s/{sid}`。客户端统一使用非阻塞 `RingChannel`，慢消费者不会阻塞 Zenoh RX 线程或拖死共享会话。

### 2.2 双向实时控制通道（Teleop / 16-DOF MIT ExternalControl）

| Zenoh Key | 方向 | Protobuf 消息 | QoS |
| :--- | :--- | :--- | :--- |
| `{prefix}/rpc/motion/teleop` | Client → Robot (Query) | 首帧 `TeleopRequest(Input)` | 会话握手、鉴权并签发 128-bit 会话令牌 |
| `{prefix}/motion/teleop/{sid}/cmd` | Client → Robot (Pub) | `doso.v1.TeleopRequest` | 高频速度 `RealTime`+`Drop`；生命周期/半关闭 `RealTime`+`Block` |
| `{prefix}/motion/teleop/{sid}/reply` | Robot → Client (Pub) | `doso.v1.TeleopReply` | `RealTime` + `Drop` + `Express` |
| `{prefix}/motion/teleop/{sid}/close` | Client → Robot (Pub) | 空字节（携带会话令牌） | 异常中止通知（正常半关闭在 `cmd` 带内按 FIFO 顺序发送） |
| `{prefix}/rpc/motion/external_control` | Client → Robot (Query) | 首帧 `ExternalControlRequest(Enter)` | 会话握手、鉴权并签发 128-bit 会话令牌 |
| `{prefix}/motion/external/{sid}/cmd` | Client → Robot (Pub) | `doso.v1.ExternalControlRequest` | 高频关节 `RealTime`+`Drop`；生命周期/半关闭 `RealTime`+`Block` |
| `{prefix}/motion/external/{sid}/reply` | Robot → Client (Pub) | `doso.v1.ExternalControlReply` | `RealTime` + `Drop` + `Express` |
| `{prefix}/motion/external/{sid}/close` | Client → Robot (Pub) | 空字节（携带会话令牌） | 异常中止并安全阻尼 |

> **断链保护**：服务端通过 `matching_listener()` 监测订阅者失配（宽限期 600ms）与双向流 6s 空闲保活超时（客户端空闲时每 2s 发轻量保活帧），在客户端崩溃或断网时自动回收任务并释放控制租约。

### 2.3 一元与多回复 RPC（Zenoh Queryable）

所有 8 个领域（`system`、`motion`、`observations`、`localization`、`maps`、`navigation`、`tasks`、`voice`）的一元 RPC 与多回复流查询统一挂载在：

```text
{prefix}/rpc/{domain_snake}/{method_snake}
```

示例：
- `doso/default/rpc/system/handshake`
- `doso/default/rpc/motion/stand_up`
- `doso/default/rpc/motion/set_speed_mode`
- `doso/default/rpc/motion/set_body_height`
- `doso/default/rpc/maps/point_cloud`（单次 Query 返回有序多条 `MapContent` 块回复，按分片空闲超时而非总 10s 截断）
- `doso/default/rpc/voice/chat`

### 2.4 鉴权、元数据透传与安全部署

- 鉴权 `x-api-key`、媒体访问令牌 `authorization`（`Bearer <viewer_token>`）、调用路径、会话 ID、128-bit 会话令牌与超时信息通过 Zenoh 原生 `attachment`（`u32` 长度前缀键值对）传输。
- 错误码与结构化 `doso-error-bin`（`doso.v1.ErrorDetail`）使用 `DSZ1` 魔数头 + `application/octet-stream` 编码通过 Queryable `reply_err` 透传，避免与 Zenoh 内置 `Timeout` 文本错误混淆。
- 每个会话隔离流与双向控制通道均校验服务端签发的 128-bit 随机 `session_token`（常量时间比较），防止未认证节点伪造 `cmd`/`close`/`reply` 帧。
- 若在不可信网络中需对直发广播主题（如 `{prefix}/obs/imu`、`{prefix}/obs/joints`）执行读取隔离，请配合 Zenoh 传输层认证（`transport/auth/usrpwd` 或 mTLS）与 `access_control` ACL，或使用网络分段/VLAN 隔离。

---

## 3. 服务端启动参数与平滑过渡

- **`doso-brainstem` / `brainstem-dds-bridge`**：
  - `--zenoh-listen` / `DOSO_ZENOH_LISTEN`：默认 `tcp/0.0.0.0:7447`（传 `off` 关闭）
  - `--zenoh-prefix` / `DOSO_ZENOH_PREFIX`：默认 `doso/default`（多机同网段建议配置唯一前缀）
  - `--zenoh-scouting` / `DOSO_ZENOH_SCOUTING`：默认 `false`（关闭组播自动发现，开启时仍禁用 peer-to-peer 自动互联与 gossip，杜绝多机互连串扰）
  - `--zenoh-shm` / `DOSO_ZENOH_SHM`：默认 `false`（与 Board-A 200Hz POSIX `doso-shm-ipc` 的 `--shm-enabled` 解耦）
  - `--api-key` / `DOSO_API_KEY`：同时作用于 Zenoh `:7447` 与 gRPC `:5052`
  - `--gateway-listen` / `BRAINSTEM_BASE_GATEWAY_LISTEN`：默认 `0.0.0.0:5052`（兼容旧 gRPC 客户端，传 `off` 可关闭）
  - `:5054` HTTP `/health` 与策略热部署接口保持不变（`/health` 新增上报 `zenoh_listen` 与 `zenoh_prefix`，位于 Ed25519 14 字段核心签名载荷之外以保持存量 OTA 验签兼容）。
- **ROS 2 互通**：可通过官方 `zenoh-bridge-ros2dds` 或 `rmw_zenoh_cpp` 直接接入同一 Zenoh 路由器/Peer 网络。
