//! Canonical DOSO Zenoh Keyspace & Endpoint URI parser across all 8 domains.
//!
//! Key layout under `{prefix}` (default `doso/default`):
//! - High-frequency telemetry streams (Pub/Sub, Express + Drop + SHM locally):
//!   - `{prefix}/obs/imu`
//!   - `{prefix}/obs/joints`
//!   - `{prefix}/obs/camera/frame`
//!   - `{prefix}/obs/camera/sample`
//!   - `{prefix}/obs/cloud/{cloud|map|scan}`
//!   - `{prefix}/motion/{body_state|control_state|state|velocity|odometry}`
//!   - `{prefix}/localization/{pose|location}`
//!   - `{prefix}/navigation/path`
//!   - `{prefix}/navigation/task/{task_id}`
//!   - `{prefix}/system/faults`
//!   - `{prefix}/tasks/run/{run_id}`
//!   - `{prefix}/tasks/inspection/{task_id}`
//! - Bidirectional real-time control sessions:
//!   - `{prefix}/motion/teleop/{sid}/{cmd|reply|close}`
//!   - `{prefix}/motion/external/{sid}/{cmd|reply|close}`
//! - Unary & multi-reply RPCs (Zenoh Queryable, raw Protobuf payloads):
//!   - `{prefix}/rpc/{domain}/{method}`

use anyhow::{bail, Result};

pub const DEFAULT_PREFIX: &str = "doso/default";
pub const DEFAULT_ZENOH_PORT: u16 = 7447;

/// Parsed Zenoh connection specification accepted by `RobotClient::connect`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ZenohEndpoint {
    /// Zenoh connect locators (e.g. `tcp/192.168.66.190:7447`). Empty means multicast peer scouting.
    pub connect: Vec<String>,
    /// Keyspace prefix without leading or trailing slash (e.g. `doso/default`).
    pub prefix: String,
    /// Optional TLS CA certificate PEM bytes for `zenoh+tls://` or `zenoh+quic://`.
    pub tls_ca_pem: Option<Vec<u8>>,
    /// Disable multicast scouting when explicit connect endpoints are supplied.
    pub explicit_only: bool,
}

impl ZenohEndpoint {
    /// Returns true if the raw endpoint string selects the Zenoh transport.
    pub fn is_zenoh_uri(raw: &str) -> bool {
        let s = raw.trim();
        s.starts_with("zenoh://")
            || s.starts_with("zenoh+tcp://")
            || s.starts_with("zenoh+udp://")
            || s.starts_with("zenoh+quic://")
            || s.starts_with("zenoh+tls://")
            || s.starts_with("zenoh+ws://")
            || s.starts_with("tcp/")
            || s.starts_with("udp/")
            || s.starts_with("quic/")
            || s.starts_with("tls/")
            || s.starts_with("ws/")
    }

    /// Parse a Zenoh URI or native Zenoh locator into connect endpoints and keyspace prefix.
    ///
    /// Accepted formats:
    /// - `zenoh://192.168.66.190:7447` -> `tcp/192.168.66.190:7447`, prefix `doso/default`
    /// - `zenoh://192.168.66.190:7447/thunder-04` -> `tcp/192.168.66.190:7447`, prefix `doso/thunder-04`
    /// - `zenoh+udp://192.168.66.190:7447` -> `udp/192.168.66.190:7447`
    /// - `zenoh+quic://192.168.66.190:7447` -> `quic/192.168.66.190:7447`
    /// - `zenoh+tls://192.168.66.190:7447` -> `tls/192.168.66.190:7447`
    /// - `zenoh://peer` or `zenoh://` -> multicast scouting in peer mode, prefix `doso/default`
    /// - `tcp/192.168.66.190:7447` -> direct Zenoh locator, prefix `doso/default`
    pub fn parse(raw: &str, prefix_override: Option<&str>) -> Result<Self> {
        let s = raw.trim();
        if s.is_empty() {
            bail!("Zenoh endpoint must not be empty");
        }

        // Direct Zenoh locator(s) separated by comma (e.g. `tcp/127.0.0.1:7447`).
        if s.starts_with("tcp/")
            || s.starts_with("udp/")
            || s.starts_with("quic/")
            || s.starts_with("tls/")
            || s.starts_with("ws/")
        {
            let connect: Vec<String> = s
                .split(',')
                .map(str::trim)
                .filter(|item| !item.is_empty())
                .map(str::to_owned)
                .collect();
            if connect.is_empty() {
                bail!("Zenoh locator list is empty");
            }
            let prefix = normalize_prefix(prefix_override.unwrap_or(DEFAULT_PREFIX))?;
            return Ok(Self {
                connect,
                prefix,
                tls_ca_pem: None,
                explicit_only: true,
            });
        }

        let (proto, rest) = if let Some(r) = s.strip_prefix("zenoh://") {
            ("tcp", r)
        } else if let Some(r) = s.strip_prefix("zenoh+tcp://") {
            ("tcp", r)
        } else if let Some(r) = s.strip_prefix("zenoh+udp://") {
            ("udp", r)
        } else if let Some(r) = s.strip_prefix("zenoh+quic://") {
            ("quic", r)
        } else if let Some(r) = s.strip_prefix("zenoh+tls://") {
            ("tls", r)
        } else if let Some(r) = s.strip_prefix("zenoh+ws://") {
            ("ws", r)
        } else {
            bail!("unsupported Zenoh endpoint scheme: {s}");
        };

        let (authority, path_tail) = match rest.split_once('/') {
            Some((a, p)) => (a.trim(), p.trim().trim_matches('/')),
            None => (rest.trim(), ""),
        };

        let prefix = if let Some(ov) = prefix_override {
            normalize_prefix(ov)?
        } else if path_tail.is_empty() {
            DEFAULT_PREFIX.to_owned()
        } else if path_tail.starts_with("doso/") {
            normalize_prefix(path_tail)?
        } else {
            normalize_prefix(&format!("doso/{path_tail}"))?
        };

        if authority.is_empty() || authority.eq_ignore_ascii_case("peer") {
            return Ok(Self {
                connect: Vec::new(),
                prefix,
                tls_ca_pem: None,
                explicit_only: false,
            });
        }

        let connect: Vec<String> = authority
            .split(',')
            .map(str::trim)
            .filter(|h| !h.is_empty())
            .map(|host_port| {
                let has_port = if host_port.starts_with('[') {
                    host_port.contains("]:")
                } else {
                    host_port.contains(':')
                };
                if has_port {
                    format!("{proto}/{host_port}")
                } else {
                    format!("{proto}/{host_port}:{DEFAULT_ZENOH_PORT}")
                }
            })
            .collect();

        let explicit_only = !connect.is_empty();
        Ok(Self {
            connect,
            prefix,
            tls_ca_pem: None,
            explicit_only,
        })
    }
}

pub fn normalize_prefix(raw: &str) -> Result<String> {
    let trimmed = raw.trim().trim_matches('/');
    if trimmed.is_empty() || trimmed.contains('*') || trimmed.contains('?') || trimmed.contains(' ')
    {
        bail!("invalid Zenoh keyspace prefix: {raw}");
    }
    Ok(trimmed.to_owned())
}

/// Classification of every `doso.v1.*` gRPC path into its native Zenoh communication pattern.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RpcKind {
    /// Request -> single Protobuf reply over Zenoh Queryable (`{prefix}/rpc/{domain}/{method}`).
    Unary,
    /// Request -> ordered multi-reply stream over a single Zenoh Queryable (e.g. `Maps.PointCloud`).
    MultiReplyQuery,
    /// Server-streaming telemetry/event subscription (`{prefix}/{topic_suffix}`) with initial auth/snapshot query.
    ServerStream {
        topic_suffix: &'static str,
        /// True for 50-200Hz real-time topics using Express + Drop QoS & SHM.
        realtime: bool,
    },
    /// Bidirectional real-time stream (`Teleop` or `ExternalControl`) over `{prefix}/{channel}/{sid}/{cmd|reply|close}`.
    BidiStream {
        channel: &'static str,
        realtime: bool,
    },
}

/// Convert CamelCase gRPC service/method name into snake_case Zenoh key segment.
pub fn to_snake_case(input: &str) -> String {
    let mut out = String::with_capacity(input.len() + 4);
    let chars: Vec<char> = input.chars().collect();
    for (i, &c) in chars.iter().enumerate() {
        if c.is_ascii_uppercase() {
            let needs_sep = i > 0
                && (!chars[i - 1].is_ascii_uppercase()
                    || (i + 1 < chars.len() && chars[i + 1].is_ascii_lowercase()));
            if needs_sep {
                out.push('_');
            }
            out.push(c.to_ascii_lowercase());
        } else {
            out.push(c);
        }
    }
    out
}

/// Parse `/doso.v1.<Service>/<Method>` into `(domain_snake, method_snake)`.
pub fn parse_grpc_path(path: &str) -> Result<(String, String)> {
    let trimmed = path.trim_start_matches('/');
    let Some((full_svc, method)) = trimmed.split_once('/') else {
        bail!("invalid gRPC path: {path}");
    };
    let svc = full_svc.rsplit('.').next().unwrap_or(full_svc);
    if svc.is_empty() || method.is_empty() {
        bail!("invalid gRPC path: {path}");
    }
    Ok((to_snake_case(svc), to_snake_case(method)))
}

/// Canonical Zenoh Queryable key for any RPC path: `{prefix}/rpc/{domain}/{method}`.
pub fn rpc_key(prefix: &str, grpc_path: &str) -> Result<String> {
    let (domain, method) = parse_grpc_path(grpc_path)?;
    Ok(format!("{prefix}/rpc/{domain}/{method}"))
}

/// Classify a `/doso.v1.<Service>/<Method>` path into its native Zenoh pattern.
pub fn classify_grpc_path(path: &str) -> RpcKind {
    match path {
        // High-frequency real-time telemetry topics (Express + Drop + SHM)
        "/doso.v1.Observations/WatchImu" => RpcKind::ServerStream {
            topic_suffix: "obs/imu",
            realtime: true,
        },
        "/doso.v1.Observations/WatchJoints" => RpcKind::ServerStream {
            topic_suffix: "obs/joints",
            realtime: true,
        },
        "/doso.v1.Observations/WatchCamera" => RpcKind::ServerStream {
            topic_suffix: "obs/camera/frame",
            realtime: false,
        },
        "/doso.v1.Observations/WatchCameraSamples" => RpcKind::ServerStream {
            topic_suffix: "obs/camera/sample",
            realtime: false,
        },
        "/doso.v1.Observations/WatchPointCloud" => RpcKind::ServerStream {
            topic_suffix: "obs/cloud",
            realtime: false,
        },
        // Motion / system / localization / navigation / tasks event streams
        "/doso.v1.Motion/WatchBodyState" => RpcKind::ServerStream {
            topic_suffix: "motion/body_state",
            realtime: false,
        },
        "/doso.v1.Motion/WatchControlState" => RpcKind::ServerStream {
            topic_suffix: "motion/control_state",
            realtime: false,
        },
        "/doso.v1.Motion/WatchState" | "/doso.v1.Motion/WatchStateAt" => RpcKind::ServerStream {
            topic_suffix: "motion/state",
            realtime: false,
        },
        "/doso.v1.Motion/WatchVelocity" => RpcKind::ServerStream {
            topic_suffix: "motion/velocity",
            realtime: true,
        },
        "/doso.v1.Motion/WatchOdometry" => RpcKind::ServerStream {
            topic_suffix: "motion/odometry",
            realtime: true,
        },
        "/doso.v1.Localization/WatchPose" => RpcKind::ServerStream {
            topic_suffix: "localization/pose",
            realtime: true,
        },
        "/doso.v1.Localization/WatchLocation" => RpcKind::ServerStream {
            topic_suffix: "localization/location",
            realtime: false,
        },
        "/doso.v1.Navigation/WatchPath" => RpcKind::ServerStream {
            topic_suffix: "navigation/path",
            realtime: false,
        },
        "/doso.v1.Navigation/Watch" => RpcKind::ServerStream {
            topic_suffix: "navigation/task",
            realtime: false,
        },
        "/doso.v1.System/WatchFaults" => RpcKind::ServerStream {
            topic_suffix: "system/faults",
            realtime: false,
        },
        "/doso.v1.Tasks/Watch" => RpcKind::ServerStream {
            topic_suffix: "tasks/run",
            realtime: false,
        },
        "/doso.v1.Tasks/WatchInspection" => RpcKind::ServerStream {
            topic_suffix: "tasks/inspection",
            realtime: false,
        },
        // Multi-reply ordered chunk download over Zenoh Query
        "/doso.v1.Maps/PointCloud" => RpcKind::MultiReplyQuery,
        // Bidirectional real-time control loops
        "/doso.v1.Motion/Teleop" => RpcKind::BidiStream {
            channel: "motion/teleop",
            realtime: true,
        },
        "/doso.v1.Motion/ExternalControl" => RpcKind::BidiStream {
            channel: "motion/external",
            realtime: true,
        },
        // All remaining 95+ unary RPCs across all 8 domains
        _ => RpcKind::Unary,
    }
}

/// Topic keys used by direct publishers (e.g. 200Hz brainstem telemetry) and subscribers.
pub fn topic_imu(prefix: &str) -> String {
    format!("{prefix}/obs/imu")
}

pub fn topic_joints(prefix: &str) -> String {
    format!("{prefix}/obs/joints")
}

pub fn topic_body_state(prefix: &str) -> String {
    format!("{prefix}/motion/body_state")
}

pub fn topic_control_state(prefix: &str) -> String {
    format!("{prefix}/motion/control_state")
}

/// Per-session stream key for server-streaming relays where the server routes per-request streams.
pub fn stream_session_topic(prefix: &str, topic_suffix: &str, sid: &str) -> String {
    format!("{prefix}/{topic_suffix}/s/{sid}")
}

pub fn bidi_cmd_topic(prefix: &str, channel: &str, sid: &str) -> String {
    format!("{prefix}/{channel}/{sid}/cmd")
}

pub fn bidi_reply_topic(prefix: &str, channel: &str, sid: &str) -> String {
    format!("{prefix}/{channel}/{sid}/reply")
}

pub fn bidi_close_topic(prefix: &str, channel: &str, sid: &str) -> String {
    format!("{prefix}/{channel}/{sid}/close")
}

/// Generate a URL-safe random 16-hex-char session ID using OS CSPRNG.
pub fn new_session_id() -> String {
    let mut bytes = [0u8; 8];
    let _ = getrandom::fill(&mut bytes);
    let mut out = String::with_capacity(16);
    for b in bytes {
        use std::fmt::Write;
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_zenoh_uris_and_locators() {
        let ep = ZenohEndpoint::parse("zenoh://192.168.66.190:7447", None).unwrap();
        assert_eq!(ep.connect, vec!["tcp/192.168.66.190:7447"]);
        assert_eq!(ep.prefix, "doso/default");

        let ep2 = ZenohEndpoint::parse("zenoh+quic://192.168.66.190/thunder-04", None).unwrap();
        assert_eq!(ep2.connect, vec!["quic/192.168.66.190:7447"]);
        assert_eq!(ep2.prefix, "doso/thunder-04");

        let ep3 = ZenohEndpoint::parse("zenoh://peer", None).unwrap();
        assert!(ep3.connect.is_empty());
        assert!(!ep3.explicit_only);

        let ep4 = ZenohEndpoint::parse("udp/127.0.0.1:7447", Some("doso/dog4")).unwrap();
        assert_eq!(ep4.connect, vec!["udp/127.0.0.1:7447"]);
        assert_eq!(ep4.prefix, "doso/dog4");
    }

    #[test]
    fn maps_grpc_paths_to_clean_zenoh_keys() {
        assert_eq!(
            rpc_key("doso/default", "/doso.v1.Motion/SetBodyHeight").unwrap(),
            "doso/default/rpc/motion/set_body_height"
        );
        assert_eq!(
            rpc_key("doso/default", "/doso.v1.Motion/SetSpeedMode").unwrap(),
            "doso/default/rpc/motion/set_speed_mode"
        );
        assert_eq!(
            rpc_key("doso/default", "/doso.v1.Voice/Chat").unwrap(),
            "doso/default/rpc/voice/chat"
        );
        assert_eq!(
            classify_grpc_path("/doso.v1.Observations/WatchImu"),
            RpcKind::ServerStream {
                topic_suffix: "obs/imu",
                realtime: true
            }
        );
        assert_eq!(
            classify_grpc_path("/doso.v1.Motion/ExternalControl"),
            RpcKind::BidiStream {
                channel: "motion/external",
                realtime: true
            }
        );
    }
}
