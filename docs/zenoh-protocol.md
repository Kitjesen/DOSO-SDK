# DOSO Zenoh 通信协议与 Keyspace 规范

DOSO-SDK 与 `doso-brainstem` 已采用**纯 Rust Zenoh (`zenoh 1.10`) + Protobuf (`prost 0.14`)** 作为统一的一等主通信层，并保留双栈兼容能力（`http://` / `https://` 走原有 gRPC，`zenoh://...` 走纯 Rust Zenoh）。

---

## 1. 端点 URI 与传输模式

`RobotClient::connect(endpoint)`（以及 FFI / Python / C++ / Android / `doso-rl-runner`）根据 URI 自动选择传输栈：

| Endpoint 示例 | 底层传输 | 默认 Keyspace 前缀 | 适用场景 |
| :--- | :--- | :--- | :--- |
| `zenoh://192.168.66.190:7447` | Zenoh TCP (+ 同机透明 SHM) | `doso/default` | 标准局域网 / 同机默认连接 |
| `zenoh://192.168.66.190:7447/thunder-04` | Zenoh TCP (+ 同机透明 SHM) | `doso/thunder-04` | 多机群控命名空间隔离 |
| `zenoh+quic://192.168.66.190:7447` | Zenoh QUIC (TLS + 0-RTT 多路复用) | `doso/default` | Wi-Fi / 4G / 弱网低抖动控制 |
| `zenoh+udp://192.168.66.190:7447` | Zenoh UDP | `doso/default` | 极低延迟高频局域网遥操作 |
| `zenoh+tls://robot.example.com:7447` | Zenoh TLS (支持自定义 `tls_ca_certificate`) | `doso/default` | 跨网段加密控制 |
| `zenoh+ws://robot.example.com:7447` | Zenoh WebSocket | `doso/default` | 代理 / 防火墙穿透场景 |
| `zenoh://peer` | Zenoh Multicast 自动发现 (Peer 模式) | `doso/default` | 免 IP 零配置局域网直连 |
| `tcp/127.0.0.1:7447` / `quic/...` | 原生 Zenoh Locator | `doso/default` | 直接传入原生 Zenoh Locator |
| `http://192.168.66.190:5052` / `https://...` | 兼容层 HTTP/2 gRPC | — | 兼容旧版客户端 / LingTu / 云端过渡 |

同机通信自动启用 Zenoh 透明共享内存（`transport/shared_memory/enabled = true` + `transport_optimization`），零拷贝交付大负载与 200Hz 遥测。

---

## 2. 统一 8 域 Zenoh Keyspace

所有消息负载均为**原始未加 HTTP/2 封装的 Protobuf 字节（`doso.v1.*`）**，可直接被外部 `zenoh-python`、`zenoh-cpp`、`z_sub` 或 `zenoh-bridge-ros2dds` 订阅解析。

### 2.1 高频遥测与事件流（Pub/Sub）

| Zenoh Key（前缀 `{prefix}` 默认 `doso/default`） | Protobuf 消息 | QoS 策略 | 说明 |
| :--- | :--- | :--- | :--- |
| `{prefix}/obs/imu` | `doso.v1.ImuSample` | `RealTime` + `Drop` + `Express` + SHM | 200Hz IMU 广播（`doso-brainstem` 直发） |
| `{prefix}/obs/joints` | `doso.v1.JointSample` | `RealTime` + `Drop` + `Express` + SHM | 200Hz 16-DOF 关节状态广播（`doso-brainstem` 直发） |
| `{prefix}/obs/camera/frame` | `doso.v1.CameraFrame` | `InteractiveHigh` + `Block` | 相机原始帧流 |
| `{prefix}/obs/camera/sample` | `doso.v1.CameraSample` | `InteractiveHigh` + `Block` | 带标定与时间戳的相机采样流 |
| `{prefix}/obs/cloud` | `doso.v1.CloudFrame` | `InteractiveHigh` + `Block` | 实时点云帧流 |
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

> 对于按请求参数过滤或携带独立生命周期的流，服务端在打开握手回复的 `attachment["topic"]` 中协商直发广播主题 `{prefix}/{topic_suffix}` 或会话隔离主题 `{prefix}/{topic_suffix}/s/{sid}`。

### 2.2 双向实时控制通道（Teleop / 16-DOF MIT ExternalControl）

| Zenoh Key | 方向 | Protobuf 消息 | QoS |
| :--- | :--- | :--- | :--- |
| `{prefix}/rpc/motion/teleop` | Client → Robot (Query) | 首帧 `TeleopRequest(Input)` | 会话握手与鉴权 |
| `{prefix}/motion/teleop/{sid}/cmd` | Client → Robot (Pub) | `doso.v1.TeleopRequest` | `RealTime` + `Express` |
| `{prefix}/motion/teleop/{sid}/reply` | Robot → Client (Pub) | `doso.v1.TeleopReply` | `RealTime` + `Express` |
| `{prefix}/motion/teleop/{sid}/close` | Client → Robot (Pub) | 空字节 | 断流通知与自动释放租约 |
| `{prefix}/rpc/motion/external_control` | Client → Robot (Query) | 首帧 `ExternalControlRequest(Enter)` | 会话握手与鉴权 |
| `{prefix}/motion/external/{sid}/cmd` | Client → Robot (Pub) | `doso.v1.ExternalControlRequest` | `RealTime` + `Express` |
| `{prefix}/motion/external/{sid}/reply` | Robot → Client (Pub) | `doso.v1.ExternalControlReply` | `RealTime` + `Express` |
| `{prefix}/motion/external/{sid}/close` | Client → Robot (Pub) | 空字节 | 退出外部控制并安全阻尼 |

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
- `doso/default/rpc/maps/point_cloud`（单次 Query 返回有序多条 `MapContent` 块回复）
- `doso/default/rpc/voice/chat`

鉴权 `x-api-key`、调用路径、会话 ID 与超时信息通过 Zenoh 原生 `attachment` 紧凑二进制键值对传输；错误码与结构化 `doso-error-bin` (`doso.v1.ErrorDetail`) 通过 Queryable `reply_err` 无损透传。

---

## 3. 服务端启动参数与平滑过渡

- **`doso-brainstem` / `brainstem-dds-bridge`**：
  - `--zenoh-listen` / `DOSO_ZENOH_LISTEN`：默认 `tcp/0.0.0.0:7447`（传 `off` 关闭）
  - `--zenoh-prefix` / `DOSO_ZENOH_PREFIX`：默认 `doso/default`
  - `--gateway-listen` / `BRAINSTEM_BASE_GATEWAY_LISTEN`：默认 `0.0.0.0:5052`（兼容旧 gRPC 客户端，传 `off` 可在全量迁移后关闭）
  - `:5054` HTTP `/health` 与策略热部署接口保持不变（`/health` 新增上报 `zenoh_listen` 与 `zenoh_prefix`）。
- **ROS 2 互通**：可通过官方 `zenoh-bridge-ros2dds` 或 `rmw_zenoh_cpp` 直接接入同一 Zenoh 路由器/Peer 网络。
