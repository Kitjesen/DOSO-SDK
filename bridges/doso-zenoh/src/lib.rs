//! Pure-Rust Zenoh transport layer for DOSO-SDK and `doso-brainstem`.
//!
//! Unifies cross-network (TCP/UDP/QUIC/TLS), inter-board, and zero-copy same-board SHM
//! communication over canonical Protobuf payloads and a clean 8-domain Zenoh keyspace.

pub mod body;
pub mod client;
pub mod codec;
pub mod keyspace;
pub mod server;

pub use client::{build_client_config, ZenohChannel};
pub use keyspace::{
    classify_grpc_path, normalize_prefix, rpc_key, topic_body_state, topic_control_state,
    topic_imu, topic_joints, RpcKind, ZenohEndpoint, DEFAULT_PREFIX, DEFAULT_ZENOH_PORT,
};
pub use server::{
    build_server_config, spawn_zenoh_server, ZenohServerConfig, ZenohServerHandle,
    ZenohTelemetryPublisher,
};
pub use zenoh;
