//! Canonical DOSO Zenoh Keyspace & Endpoint URI parser across all 8 domains.
//!
//! Key layout under `{prefix}` (default `doso/default`):
//! - High-frequency telemetry streams (Pub/Sub, Express + Drop):
//!   - `{prefix}/obs/imu`
//!   - `{prefix}/obs/joints`
//!   - `{prefix}/obs/camera/frame`
//!   - `{prefix}/obs/camera/sample`
//!   - `{prefix}/obs/cloud`
//!   - `{prefix}/motion/{body_state|control_state|state|velocity|odometry}`
//!   - `{prefix}/localization/{pose|location}`
//!   - `{prefix}/navigation/path`
//!   - `{prefix}/navigation/task`
//!   - `{prefix}/system/faults`
//!   - `{prefix}/tasks/run`
//!   - `{prefix}/tasks/inspection`
//! - Voice real-time streams & bidirectional audio:
//!   - `{prefix}/voice/state`
//!   - `{prefix}/voice/events`
//!   - `{prefix}/voice/chat/s/{sid}`
//!   - `{prefix}/voice/audio/{sid}/{cmd|reply|close}`
//!   - `{prefix}/liveliness/voice`
//! - Bidirectional real-time control sessions:
//!   - `{prefix}/motion/teleop/{sid}/{cmd|reply|close}`
//!   - `{prefix}/motion/external/{sid}/{cmd|reply|close}`
//! - Unary & multi-reply RPCs (Zenoh Queryable, raw Protobuf payloads):
//!   - `{prefix}/rpc/{domain}/{method}`

use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use anyhow::{bail, Result};

pub const DEFAULT_PREFIX: &str = "doso/default";
pub const DEFAULT_ZENOH_PORT: u16 = 7447;

/// Canonical non-voice domains owned by `doso-brainstem` when Voice (`AskMe`) attaches
/// natively to the onboard Zenoh router on `{prefix}/rpc/voice/**`.
pub const NON_VOICE_DOMAINS: &[&str] = &[
    "system",
    "motion",
    "observations",
    "localization",
    "maps",
    "navigation",
    "tasks",
];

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

    /// Returns true if a `zenoh[+proto]://` URI carries an explicit keyspace path segment.
    pub fn has_explicit_prefix(raw: &str) -> bool {
        let s = raw.trim();
        let rest = s
            .strip_prefix("zenoh://")
            .or_else(|| s.strip_prefix("zenoh+tcp://"))
            .or_else(|| s.strip_prefix("zenoh+udp://"))
            .or_else(|| s.strip_prefix("zenoh+quic://"))
            .or_else(|| s.strip_prefix("zenoh+tls://"))
            .or_else(|| s.strip_prefix("zenoh+ws://"));
        let Some(rest) = rest else {
            return false;
        };
        let Some((_, tail)) = rest.split_once('/') else {
            return false;
        };
        let (path_raw, _) = split_params(tail);
        !path_raw.trim().trim_matches('/').is_empty()
    }

    /// Parse a Zenoh URI or native Zenoh locator into connect endpoints and keyspace prefix.
    ///
    /// Accepted formats:
    /// - `zenoh://192.168.66.190:7447` -> `tcp/192.168.66.190:7447`, prefix `doso/default`
    /// - `zenoh://192.168.66.190:7447/thunder-04` -> `tcp/192.168.66.190:7447`, prefix `doso/thunder-04`
    /// - `zenoh+udp://192.168.66.190:7447` -> `udp/192.168.66.190:7447?rel=1` (reliable UDP by default)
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
        if is_direct_locator(s) {
            let mut connect = Vec::new();
            for item in s.split(',') {
                let loc = item.trim();
                if loc.is_empty() {
                    bail!("Zenoh locator list must not contain empty entries: {s}");
                }
                if !is_direct_locator(loc) {
                    bail!("unsupported Zenoh direct locator scheme: {loc}");
                }
                let (_, addr_and_params) = loc
                    .split_once('/')
                    .expect("direct locator contains scheme slash");
                let (addr_part, _) = split_params(addr_and_params);
                if addr_part.trim().is_empty() {
                    bail!("Zenoh locator is missing host address: {loc}");
                }
                connect.push(loc.to_owned());
            }
            if connect.is_empty() {
                bail!("Zenoh locator list is empty");
            }
            validate_zenoh_locators(&connect)?;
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

        let (authority_raw, tail_raw) = match rest.split_once('/') {
            Some((a, p)) => (a.trim(), p.trim()),
            None => (rest.trim(), ""),
        };
        let (path_raw, tail_params) = split_params(tail_raw);
        let path_tail = path_raw.trim().trim_matches('/');

        let prefix = if let Some(ov) = prefix_override {
            normalize_prefix(ov)?
        } else if path_tail.is_empty() {
            DEFAULT_PREFIX.to_owned()
        } else if path_tail.starts_with("doso/") {
            normalize_prefix(path_tail)?
        } else {
            normalize_prefix(&format!("doso/{path_tail}"))?
        };

        if authority_raw.is_empty() || authority_raw.eq_ignore_ascii_case("peer") {
            if matches!(proto, "tls" | "quic") {
                bail!(
                    "zenoh+{proto}:// requires an explicit host endpoint (peer scouting is not allowed for TLS/QUIC)"
                );
            }
            return Ok(Self {
                connect: Vec::new(),
                prefix,
                tls_ca_pem: None,
                explicit_only: false,
            });
        }

        let mut connect = Vec::new();
        for raw_entry in authority_raw.split(',') {
            let entry = raw_entry.trim();
            if entry.is_empty() {
                bail!("Zenoh endpoint host list must not contain empty entries: {s}");
            }
            let (host_port_raw, item_params) = split_params(entry);
            let host_port = normalize_host_port(host_port_raw.trim())?;
            let effective_params = if !item_params.is_empty() {
                item_params
            } else {
                tail_params
            };
            let params = if proto == "udp" {
                ensure_udp_reliability_param(effective_params)
            } else {
                effective_params.to_owned()
            };
            connect.push(format!("{proto}/{host_port}{params}"));
        }

        if connect.is_empty() {
            bail!("Zenoh endpoint must specify at least one host: {s}");
        }
        validate_zenoh_locators(&connect)?;

        Ok(Self {
            connect,
            prefix,
            tls_ca_pem: None,
            explicit_only: true,
        })
    }
}

fn is_direct_locator(s: &str) -> bool {
    s.starts_with("tcp/")
        || s.starts_with("udp/")
        || s.starts_with("quic/")
        || s.starts_with("tls/")
        || s.starts_with("ws/")
}

/// Split an authority or path tail at the first `?` or `#` parameter delimiter.
fn split_params(s: &str) -> (&str, &str) {
    match s.find(['?', '#']) {
        Some(idx) => (&s[..idx], &s[idx..]),
        None => (s, ""),
    }
}

/// Validate host[:port] (supporting bracketed IPv6 `[::1]` / `[::1]:7447`) and append
/// `DEFAULT_ZENOH_PORT` when no port is present.
fn normalize_host_port(host_port: &str) -> Result<String> {
    if host_port.is_empty() {
        bail!("Zenoh endpoint host must not be empty");
    }
    if host_port.starts_with('[') {
        let Some(close) = host_port.find(']') else {
            bail!("unclosed IPv6 bracket in Zenoh endpoint: {host_port}");
        };
        if close <= 1 {
            bail!("empty IPv6 address in Zenoh endpoint: {host_port}");
        }
        let after = &host_port[close + 1..];
        if after.is_empty() {
            return Ok(format!("{host_port}:{DEFAULT_ZENOH_PORT}"));
        }
        let Some(port_str) = after.strip_prefix(':') else {
            bail!("invalid IPv6 host/port syntax in Zenoh endpoint: {host_port}");
        };
        let port: u16 = port_str
            .parse()
            .map_err(|_| anyhow::anyhow!("invalid port in Zenoh endpoint: {host_port}"))?;
        if port == 0 {
            bail!("port must be non-zero in Zenoh endpoint: {host_port}");
        }
        return Ok(host_port.to_owned());
    }

    let colons = host_port.bytes().filter(|&b| b == b':').count();
    if colons > 1 {
        bail!("IPv6 address must be enclosed in brackets (e.g. [::1]): {host_port}");
    }
    if colons == 1 {
        let (host, port_str) = host_port.split_once(':').expect("single colon");
        if host.is_empty() {
            bail!("missing host before port in Zenoh endpoint: {host_port}");
        }
        let port: u16 = port_str
            .parse()
            .map_err(|_| anyhow::anyhow!("invalid port in Zenoh endpoint: {host_port}"))?;
        if port == 0 {
            bail!("port must be non-zero in Zenoh endpoint: {host_port}");
        }
        return Ok(host_port.to_owned());
    }
    Ok(format!("{host_port}:{DEFAULT_ZENOH_PORT}"))
}

/// Ensure `zenoh+udp://` defaults to reliable UDP (`?rel=1`) unless the caller explicitly
/// specified `rel=` (e.g. `?rel=0`).
fn ensure_udp_reliability_param(params: &str) -> String {
    if params.is_empty() {
        return "?rel=1".to_owned();
    }
    // Check query section (before `#`) for explicit `rel=` metadata parameter.
    let (query_part, cfg_part) = match params.find('#') {
        Some(idx) => (&params[..idx], &params[idx..]),
        None => (params, ""),
    };
    if let Some(q) = query_part.strip_prefix('?') {
        let has_rel = q.split([';', '&']).any(|kv| kv.trim().starts_with("rel="));
        if has_rel {
            return params.to_owned();
        }
        if q.is_empty() {
            return format!("?rel=1{cfg_part}");
        }
        return format!("?rel=1;{q}{cfg_part}");
    }
    format!("?rel=1{params}")
}

/// Validate locator syntax against Zenoh's own configuration parser.
pub(crate) fn validate_zenoh_locators(locators: &[String]) -> Result<()> {
    let mut json = String::from("[");
    for (idx, item) in locators.iter().enumerate() {
        if idx > 0 {
            json.push(',');
        }
        json.push('"');
        for ch in item.chars() {
            match ch {
                '"' => json.push_str("\\\""),
                '\\' => json.push_str("\\\\"),
                c => json.push(c),
            }
        }
        json.push('"');
    }
    json.push(']');

    let mut cfg = zenoh::Config::default();
    cfg.insert_json5("connect/endpoints", &json)
        .map_err(|e| anyhow::anyhow!("invalid Zenoh locator(s) {locators:?}: {e}"))?;
    Ok(())
}

pub fn normalize_prefix(raw: &str) -> Result<String> {
    let trimmed = raw.trim().trim_matches('/');
    if trimmed.is_empty()
        || trimmed.contains('*')
        || trimmed.contains('?')
        || trimmed.contains('#')
        || trimmed.contains('$')
        || trimmed.contains("//")
        || trimmed.chars().any(char::is_whitespace)
    {
        bail!("invalid Zenoh keyspace prefix: {raw}");
    }
    let ke = zenoh::key_expr::KeyExpr::try_from(trimmed)
        .map_err(|e| anyhow::anyhow!("invalid Zenoh keyspace prefix '{raw}': {e}"))?;
    if ke.is_wild() {
        bail!("Zenoh keyspace prefix must not contain wildcards: {raw}");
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
        /// True for 50-200Hz real-time topics using Express + Drop QoS & latest-wins RingChannel.
        realtime: bool,
    },
    /// Bidirectional real-time stream (`Teleop` or `ExternalControl`) over `{prefix}/{channel}/{sid}/{cmd|reply|close}`.
    BidiStream {
        channel: &'static str,
        realtime: bool,
    },
}

impl RpcKind {
    /// True if server-stream publications should use `CongestionControl::Drop` so a stalled
    /// consumer never triggers Zenoh's 5s `wait_before_close` shared-session teardown.
    pub fn drop_on_congestion(&self) -> bool {
        match self {
            Self::ServerStream {
                topic_suffix,
                realtime,
            } => {
                *realtime
                    || matches!(
                        *topic_suffix,
                        "obs/camera/frame" | "obs/camera/sample" | "obs/cloud" | "voice/events"
                    )
            }
            _ => false,
        }
    }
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
        // High-frequency real-time telemetry topics (Express + Drop + RingChannel)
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
        // Voice state, event, and streaming chat subscriptions
        "/doso.v1.Voice/WatchState" => RpcKind::ServerStream {
            topic_suffix: "voice/state",
            realtime: false,
        },
        "/doso.v1.Voice/WatchEvents" => RpcKind::ServerStream {
            topic_suffix: "voice/events",
            realtime: false,
        },
        "/doso.v1.Voice/ChatStream" => RpcKind::ServerStream {
            topic_suffix: "voice/chat",
            realtime: false,
        },
        // Multi-reply ordered chunk download over Zenoh Query
        "/doso.v1.Maps/PointCloud" | "/doso.v1.Voice/GetPlaybackAudio" => RpcKind::MultiReplyQuery,
        // Bidirectional real-time control & audio loops
        "/doso.v1.Motion/Teleop" => RpcKind::BidiStream {
            channel: "motion/teleop",
            realtime: true,
        },
        "/doso.v1.Motion/ExternalControl" => RpcKind::BidiStream {
            channel: "motion/external",
            realtime: true,
        },
        "/doso.v1.Voice/AudioStream" => RpcKind::BidiStream {
            channel: "voice/audio",
            realtime: true,
        },
        // All remaining unary RPCs across all 8 domains
        _ => RpcKind::Unary,
    }
}

/// Topic keys used by direct publishers (e.g. 200Hz brainstem telemetry, native AskMe voice)
/// and subscribers.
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

pub fn topic_voice_state(prefix: &str) -> String {
    format!("{prefix}/voice/state")
}

pub fn topic_voice_events(prefix: &str) -> String {
    format!("{prefix}/voice/events")
}

pub fn topic_liveliness_voice(prefix: &str) -> String {
    format!("{prefix}/liveliness/voice")
}

pub fn domain_rpc_wildcard(prefix: &str, domain: &str) -> String {
    format!("{prefix}/rpc/{domain}/**")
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

/// Generate a URL-safe random 16-hex-char session ID using OS CSPRNG (with monotonic fallback).
pub fn new_session_id() -> String {
    static FALLBACK_COUNTER: AtomicU64 = AtomicU64::new(1);
    let mut bytes = [0u8; 8];
    if getrandom::fill(&mut bytes).is_err() {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0);
        let seq = FALLBACK_COUNTER.fetch_add(1, Ordering::Relaxed);
        let mixed = now ^ seq.rotate_left(21).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        bytes = mixed.to_le_bytes();
    }
    hex_encode(&bytes)
}

/// Generate a cryptographically random 32-hex-char (128-bit) per-session auth token.
pub fn new_session_token() -> Result<String> {
    let mut bytes = [0u8; 16];
    getrandom::fill(&mut bytes)
        .map_err(|e| anyhow::anyhow!("failed generating Zenoh session token: {e}"))?;
    Ok(hex_encode(&bytes))
}

fn hex_encode(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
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
        assert!(!ZenohEndpoint::has_explicit_prefix(
            "zenoh://192.168.66.190:7447"
        ));

        let ep2 = ZenohEndpoint::parse("zenoh+quic://192.168.66.190/thunder-04", None).unwrap();
        assert_eq!(ep2.connect, vec!["quic/192.168.66.190:7447"]);
        assert_eq!(ep2.prefix, "doso/thunder-04");
        assert!(ZenohEndpoint::has_explicit_prefix(
            "zenoh+quic://192.168.66.190/thunder-04"
        ));

        let ep3 = ZenohEndpoint::parse("zenoh://peer", None).unwrap();
        assert!(ep3.connect.is_empty());
        assert!(!ep3.explicit_only);

        let ep4 = ZenohEndpoint::parse("udp/127.0.0.1:7447", Some("doso/dog4")).unwrap();
        assert_eq!(ep4.connect, vec!["udp/127.0.0.1:7447"]);
        assert_eq!(ep4.prefix, "doso/dog4");

        // Reliable UDP default + query/config param handling
        let ep5 = ZenohEndpoint::parse("zenoh+udp://192.168.1.10", None).unwrap();
        assert_eq!(ep5.connect, vec!["udp/192.168.1.10:7447?rel=1"]);

        let ep6 = ZenohEndpoint::parse("zenoh+udp://192.168.1.10?rel=0", None).unwrap();
        assert_eq!(ep6.connect, vec!["udp/192.168.1.10:7447?rel=0"]);

        let ep7 = ZenohEndpoint::parse("zenoh+udp://192.168.1.10:7448/dog2?rel=1", None).unwrap();
        assert_eq!(ep7.connect, vec!["udp/192.168.1.10:7448?rel=1"]);
        assert_eq!(ep7.prefix, "doso/dog2");

        // Bracketed IPv6 with and without port
        let ep8 = ZenohEndpoint::parse("zenoh://[::1]", None).unwrap();
        assert_eq!(ep8.connect, vec!["tcp/[::1]:7447"]);
        let ep9 = ZenohEndpoint::parse("zenoh://[::1]:7448/dog3", None).unwrap();
        assert_eq!(ep9.connect, vec!["tcp/[::1]:7448"]);
        assert_eq!(ep9.prefix, "doso/dog3");
    }

    #[test]
    fn rejects_malformed_uris_prefixes_and_tls_peer_downgrade() {
        for bad in [
            "zenoh+tls://peer",
            "zenoh+quic://peer",
            "zenoh+tls://",
            "zenoh+quic://",
            "zenoh://,",
            "zenoh:// , /ns",
            "zenoh://::1",
            "zenoh://127.0.0.1:",
            "zenoh://[::1]:",
            "tcp/",
            "tls/",
            "quic/",
            "tcp/127.0.0.1:7447,bogus/1.2.3.4:7447",
        ] {
            assert!(
                ZenohEndpoint::parse(bad, None).is_err(),
                "expected parse error for {bad}"
            );
        }

        for bad_prefix in ["", "doso//bad", "doso/#bad", "doso/$bad", "doso/*"] {
            assert!(
                normalize_prefix(bad_prefix).is_err(),
                "expected invalid prefix error for {bad_prefix}"
            );
        }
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
