# SDK 通信方案

更新：2026-11-30。八域 Rust SDK 与 `doso-brainstem` 已全面支持**纯 Rust Zenoh (`zenoh 1.10`) + Protobuf (`prost 0.14`)** 一等主通信栈（详细键空间、QoS、安全模型与 URI 规范见 [Zenoh 协议与 Keyspace 规范](zenoh-protocol.md)），同时保留 **gRPC / Tonic 0.14** 兼容层（`http://` / `https://`）供存量服务平滑过渡。

## 当前实施决定

统一客户接入默认优先使用纯 Rust Zenoh（`:7447`，支持 TCP / 可靠 UDP / QUIC / TLS / 可选组播发现与按需同机大负载 SHM）：

```text
应用 (Rust/Python/C++/Android/RL) → RobotClient("zenoh://<ip>:7447")
                                   → Zenoh (Protobuf ZBytes, Express/Drop, RingChannel)
                                   → doso-brainstem (:7447 全 8 域 + 200Hz 直发遥测)
```

过渡期保留原有 gRPC 兼容端口（可通过 `--gateway-listen off` 关闭）：

```text
应用 → RobotClient("http://<ip>:5052") → gRPC / Protobuf :5052 → BaseGateway / LingTu
本地诊断 / 云端回环 → :13145 / :13146 (doso-cloud-link 只读兼容)
OTA & 策略热部署 → HTTP :5054 (/health, /v1/policies/*)
```

协议统一维护于 [`proto/`](../proto/)。Rust 构建生成客户端与消息；`python scripts/generate_grpc.py --lingtu ../lingtu` 生成机器人端 Python bindings。八域共享连接，核心调用全部采用 async：
- 高频 IMU / 16-DOF 关节在 Zenoh 模式下由 `doso-brainstem` 200Hz 线程无锁读取本体状态并直发至 `doso/{ns}/obs/{imu,joints}`（`Express + Drop` + 客户端 `RingChannel`）。
- Board-A 本机 200Hz 零拷贝闭环控制由独立 POSIX 共享内存 `doso-shm-ipc`（`--shm-enabled`）提供；Zenoh 透明 SHM（默认 3072 B 阈值）与 `--shm-enabled` 解耦，仅在需要同机零拷贝大负载（相机/点云/地图）时通过 `--zenoh-shm true` 开启。
- 遥操作与 16-DOF MIT 外部控制采用低延迟双向实时通道（高频设定点走 `Drop`，生命周期转换与半关闭走可靠有序队列，带 128-bit 会话令牌与断链租约回收）。

## 选择依据

| 方案 | 官方能力与本项目用途 |
| :--- | :--- |
| [Zenoh Rust (`zenoh 1.10`)](https://github.com/eclipse-zenoh/zenoh) | 纯 Rust 零 C 依赖；统一 Pub/Sub（200Hz Express/Drop 广播）、Queryable RPC、QUIC/可靠 UDP/TCP/TLS 多传输与可选大负载 SHM；原生对接 ROS 2 |
| [Prost (`prost 0.14`)](https://github.com/tokio-rs/prost) | 复用全部 115 个 `doso.v1.*` Protobuf 契约，作为 Zenoh 原始二进制负载与 gRPC 共享同一份字段定义 |
| [Tonic / gRPC Rust (`tonic 0.14`)](https://github.com/grpc/grpc-rust) | 保留 HTTP/2 gRPC 兼容层与服务端 `Routes` 抽象，确保零破坏性平滑迁移 |
| [CycloneDDS](https://github.com/eclipse-cyclonedds/cyclonedds) | 可选机内桥接兼容；新接入推荐直接走 Zenoh 统一总线 |

详细键空间设计、URI 格式、安全部署与迁移步骤见 [Zenoh 协议与 Keyspace 规范](zenoh-protocol.md)。
