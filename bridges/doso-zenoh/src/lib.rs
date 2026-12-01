//! Pure-Rust Zenoh transport layer for DOSO-SDK and `doso-brainstem`.
//!
//! Unifies cross-network (TCP/UDP/QUIC/TLS), inter-board, and zero-copy same-board SHM
//! communication over canonical Protobuf payloads and a clean 8-domain Zenoh keyspace.

pub mod body;
#[cfg(feature = "client")]
pub mod client;
pub mod codec;
pub mod keyspace;
#[cfg(feature = "server")]
pub mod server;

#[cfg(feature = "client")]
pub use client::{build_client_config, ZenohChannel};
pub use keyspace::{
    classify_grpc_path, domain_rpc_wildcard, normalize_prefix, rpc_key, topic_body_state,
    topic_control_state, topic_imu, topic_joints, topic_liveliness_voice, topic_voice_events,
    topic_voice_state, RpcKind, ZenohEndpoint, DEFAULT_PREFIX, DEFAULT_ZENOH_PORT,
    NON_VOICE_DOMAINS,
};
#[cfg(feature = "server")]
pub use server::{
    build_server_config, spawn_zenoh_server, LivelinessFlag, ZenohServerConfig, ZenohServerHandle,
    ZenohTelemetryPublisher,
};
pub use zenoh;
