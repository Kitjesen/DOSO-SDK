//! Pure-Rust Zenoh server bridge + direct 200Hz Express telemetry publisher.
//!
//! Serves ALL 8 `doso.v1.*` domains in-process directly over Zenoh, while allowing
//! `doso-brainstem` to publish high-frequency IMU / 16-DOF Joint / BodyState streams
//! directly onto canonical Zenoh topics (`doso/{ns}/obs/imu`, `doso/{ns}/obs/joints`).
//!
//! # Security note
//! Application-level `x-api-key` authentication gates `{prefix}/rpc/**` queries, and each
//! per-session server stream / bidirectional control channel is protected by a 128-bit CSPRNG
//! per-session token (`ATTACH_SESSION_TOKEN`) validated in constant time on every control/command
//! sample. On untrusted networks where direct broadcast topics (`{prefix}/obs/imu`, etc.) must
//! also be access-controlled, pair this with Zenoh transport authentication (`transport/auth/usrpwd`
//! or mTLS) and `access_control` ACL rules or network isolation.

use std::collections::HashSet;
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;
use std::task::{Context, Poll};
use std::time::Duration;

use anyhow::{bail, Result};
use bytes::Bytes;
use http::HeaderValue;
use http_body::{Body, Frame};
use http_body_util::BodyExt;
use prost::Message;
use tokio::sync::{mpsc, oneshot, watch, Semaphore};
use tonic::service::Routes;
use tonic::Status;
use tower_service::Service;
use zenoh::bytes::{Encoding, ZBytes};
use zenoh::handlers::{RingChannel, RingChannelHandler};
use zenoh::liveliness::LivelinessToken;
use zenoh::pubsub::{Publisher, Subscriber};
use zenoh::qos::{CongestionControl, Priority};
use zenoh::query::Query;
use zenoh::sample::{Sample, SampleKind};
use zenoh::Session;

use crate::client::{
    drop_zenoh, encode_base64, open_zenoh_session, serde_json_array, serde_json_string,
    spawn_zenoh_task, wait_for_matching_subscriber, ManagedSession, MatchListener, SafeZenoh,
    ATTACH_TOPIC,
};
use crate::codec::{
    constant_time_eq, decode_attachment, encode_attachment, encode_grpc_frame, encode_status_error,
    format_grpc_timeout, GrpcFrameSplitter, ATTACH_API_KEY, ATTACH_AUTHORIZATION, ATTACH_ERR_CODE,
    ATTACH_GRPC_PATH, ATTACH_HAS_FIRST_FRAME, ATTACH_PING, ATTACH_SESSION_ID, ATTACH_SESSION_TOKEN,
    ATTACH_STREAM_END, ATTACH_TIMEOUT_MS,
};
use crate::keyspace::{
    bidi_close_topic, bidi_cmd_topic, bidi_reply_topic, classify_grpc_path, domain_rpc_wildcard,
    new_session_token, normalize_prefix, stream_session_topic, topic_body_state,
    topic_control_state, topic_imu, topic_joints, validate_zenoh_locators, RpcKind, DEFAULT_PREFIX,
};

/// Maximum number of concurrent Zenoh RPC / stream handlers per server instance.
const MAX_CONCURRENT_QUERIES: usize = 256;

/// Grace window after a matched stream subscriber disappears before tearing down the server task
/// and releasing any `Teleop` / `ExternalControl` leases.
const SUBSCRIBER_DEPARTURE_GRACE: Duration = Duration::from_millis(600);

/// Maximum time a bidirectional control stream (`Teleop`/`ExternalControl`) may go without a valid
/// authenticated client command or transport keepalive (`ATTACH_PING`) before timing out.
const BIDI_IDLE_TIMEOUT: Duration = Duration::from_secs(6);

/// Server configuration for mounting DOSO services over pure-Rust Zenoh.
#[derive(Debug, Clone)]
pub struct ZenohServerConfig {
    /// Listen endpoints (e.g. `["tcp/0.0.0.0:7447"]` or `["tcp/127.0.0.1:0"]`).
    pub listen: Vec<String>,
    /// Optional upstream Zenoh router endpoints to connect to (used when a federated domain
    /// service such as Voice or Board-B mounts onto `doso-brainstem`'s onboard `:7447` router).
    pub connect: Vec<String>,
    /// Keyspace prefix (default `doso/default`).
    pub prefix: String,
    /// Run listening server in Zenoh `router` mode (default `true`) so federated onboard
    /// processes (e.g. AskMe Voice) and remote SDK clients can communicate through a single
    /// `:7447` endpoint without a separate `zenohd` daemon. Sibling robot auto-meshing remains
    /// disabled (`gossip = false`, `router`/`peer` autoconnect empty).
    pub router_mode: bool,
    /// Restrict RPC queryable registration to specific `doso.v1` domain names (snake_case, e.g.
    /// `["system", "motion", "observations"]`). `None` registers `{prefix}/rpc/**` (all domains).
    pub owned_domains: Option<Vec<String>>,
    /// Optional Zenoh liveliness tokens declared while this server is running (e.g.
    /// `["doso/default/liveliness/voice"]`).
    pub liveliness_tokens: Vec<String>,
    /// Enable multicast LAN scouting (default `false` so sibling robots never auto-mesh).
    /// When enabled, peer-to-peer autoconnect and gossip remain disabled so sibling robots
    /// do not mesh with each other while clients can still discover them.
    pub scouting_multicast: bool,
    /// Enable transparent Zenoh shared-memory zero-copy optimization on same host (default `false`).
    pub shm_enabled: bool,
    /// Optional expected `x-api-key` for validating RPC & broadcast-topic open queries.
    pub api_key: Option<String>,
    /// Optional TLS/QUIC listener public certificate chain (PEM bytes).
    pub tls_cert_pem: Option<Vec<u8>>,
    /// Optional TLS/QUIC listener private key (PEM bytes).
    pub tls_key_pem: Option<Vec<u8>>,
}

impl Default for ZenohServerConfig {
    fn default() -> Self {
        Self {
            listen: vec!["tcp/0.0.0.0:7447".to_owned()],
            connect: Vec::new(),
            prefix: DEFAULT_PREFIX.to_owned(),
            router_mode: true,
            owned_domains: None,
            liveliness_tokens: Vec::new(),
            scouting_multicast: false,
            shm_enabled: false,
            api_key: None,
            tls_cert_pem: None,
            tls_key_pem: None,
        }
    }
}

impl ZenohServerConfig {
    /// Attach server TLS/QUIC certificate and private key PEM bytes (required for `tls/` or `quic/`).
    pub fn with_tls_identity(mut self, cert_pem: Vec<u8>, key_pem: Vec<u8>) -> Self {
        self.tls_cert_pem = Some(cert_pem);
        self.tls_key_pem = Some(key_pem);
        self
    }
}

/// Build a Zenoh server `Config` (`router` when hosting the robot hub, `client` when attaching
/// a federated domain service to an existing router, or `peer` when `router_mode == false`).
pub fn build_server_config(cfg: &ZenohServerConfig) -> Result<zenoh::Config> {
    let mut zcfg = zenoh::Config::default();
    let mode = if cfg.router_mode && !cfg.listen.is_empty() {
        "\"router\""
    } else if cfg.listen.is_empty() && !cfg.connect.is_empty() {
        "\"client\""
    } else {
        "\"peer\""
    };
    zcfg.insert_json5("mode", mode)
        .map_err(|e| anyhow::anyhow!("zenoh server mode config error: {e}"))?;
    if !cfg.listen.is_empty() {
        validate_zenoh_locators(&cfg.listen)?;
        let json = serde_json_array(&cfg.listen);
        zcfg.insert_json5("listen/endpoints", &json)
            .map_err(|e| anyhow::anyhow!("zenoh listen/endpoints config error: {e}"))?;
    }
    if !cfg.connect.is_empty() {
        validate_zenoh_locators(&cfg.connect)?;
        let json = serde_json_array(&cfg.connect);
        zcfg.insert_json5("connect/endpoints", &json)
            .map_err(|e| anyhow::anyhow!("zenoh connect/endpoints config error: {e}"))?;
    }
    if cfg.scouting_multicast {
        zcfg.insert_json5("scouting/multicast/enabled", "true")
            .map_err(|e| anyhow::anyhow!("zenoh multicast scouting config error: {e}"))?;
        // Never auto-connect peer-to-peer so sibling robots on the same LAN/Wi-Fi cannot
        // cross-mesh telemetry or motion RPCs.
        zcfg.insert_json5(
            "scouting/multicast/autoconnect",
            r#"{ router: [], peer: [], client: ["router", "peer"] }"#,
        )
        .map_err(|e| anyhow::anyhow!("zenoh multicast autoconnect config error: {e}"))?;
        zcfg.insert_json5("scouting/gossip/enabled", "false")
            .map_err(|e| anyhow::anyhow!("zenoh gossip scouting config error: {e}"))?;
    } else {
        zcfg.insert_json5("scouting/multicast/enabled", "false")
            .map_err(|e| anyhow::anyhow!("zenoh multicast scouting config error: {e}"))?;
        zcfg.insert_json5("scouting/gossip/enabled", "false")
            .map_err(|e| anyhow::anyhow!("zenoh gossip scouting config error: {e}"))?;
    }

    match (&cfg.tls_cert_pem, &cfg.tls_key_pem) {
        (Some(cert), Some(key)) => {
            if cert.is_empty() || key.is_empty() {
                bail!("Zenoh server TLS certificate and private key must not be empty");
            }
            let cert_b64 = serde_json_string(&encode_base64(cert));
            let key_b64 = serde_json_string(&encode_base64(key));
            zcfg.insert_json5("transport/link/tls/listen_certificate_base64", &cert_b64)
                .map_err(|e| anyhow::anyhow!("zenoh server TLS cert config error: {e}"))?;
            zcfg.insert_json5("transport/link/tls/listen_private_key_base64", &key_b64)
                .map_err(|e| anyhow::anyhow!("zenoh server TLS key config error: {e}"))?;
        }
        (Some(_), None) | (None, Some(_)) => {
            bail!("both tls_cert_pem and tls_key_pem must be provided together");
        }
        (None, None) => {}
    }

    #[cfg(feature = "shared-memory")]
    {
        let shm = if cfg.shm_enabled { "true" } else { "false" };
        zcfg.insert_json5("transport/shared_memory/enabled", shm)
            .map_err(|e| anyhow::anyhow!("zenoh server shared_memory config error: {e}"))?;
        zcfg.insert_json5(
            "transport/shared_memory/transport_optimization/enabled",
            shm,
        )
        .map_err(|e| {
            anyhow::anyhow!("zenoh server shared_memory transport_optimization config error: {e}")
        })?;
    }
    #[cfg(not(feature = "shared-memory"))]
    {
        if cfg.shm_enabled {
            bail!("Zenoh shared-memory feature is not compiled into doso-zenoh");
        }
    }

    Ok(zcfg)
}

/// Direct high-frequency telemetry publisher mounted in `doso-brainstem`'s 200Hz loop.
///
/// Publishes raw Protobuf payloads onto canonical Zenoh keys (`{prefix}/obs/imu`, `{prefix}/obs/joints`,
/// `{prefix}/motion/body_state`) using `Priority::RealTime` + `CongestionControl::Drop` + `express(true)`.
pub struct ZenohTelemetryPublisher {
    imu_pub: Option<Publisher<'static>>,
    joints_pub: Option<Publisher<'static>>,
    body_state_pub: Option<Publisher<'static>>,
    control_state_pub: Option<Publisher<'static>>,
}

impl Drop for ZenohTelemetryPublisher {
    fn drop(&mut self) {
        if let Some(p) = self.imu_pub.take() {
            drop_zenoh(p);
        }
        if let Some(p) = self.joints_pub.take() {
            drop_zenoh(p);
        }
        if let Some(p) = self.body_state_pub.take() {
            drop_zenoh(p);
        }
        if let Some(p) = self.control_state_pub.take() {
            drop_zenoh(p);
        }
    }
}

impl ZenohTelemetryPublisher {
    pub async fn declare(session: &Session, prefix: &str) -> Result<Self> {
        let imu_pub = session
            .declare_publisher(topic_imu(prefix))
            .priority(Priority::RealTime)
            .congestion_control(CongestionControl::Drop)
            .express(true)
            .await
            .map_err(|e| anyhow::anyhow!("declare imu publisher failed: {e}"))?;
        let joints_pub = session
            .declare_publisher(topic_joints(prefix))
            .priority(Priority::RealTime)
            .congestion_control(CongestionControl::Drop)
            .express(true)
            .await
            .map_err(|e| anyhow::anyhow!("declare joints publisher failed: {e}"))?;
        let body_state_pub = session
            .declare_publisher(topic_body_state(prefix))
            .priority(Priority::InteractiveHigh)
            .congestion_control(CongestionControl::Drop)
            .express(true)
            .await
            .map_err(|e| anyhow::anyhow!("declare body_state publisher failed: {e}"))?;
        let control_state_pub = session
            .declare_publisher(topic_control_state(prefix))
            .priority(Priority::InteractiveHigh)
            .congestion_control(CongestionControl::Drop)
            .express(true)
            .await
            .map_err(|e| anyhow::anyhow!("declare control_state publisher failed: {e}"))?;
        Ok(Self {
            imu_pub: Some(imu_pub),
            joints_pub: Some(joints_pub),
            body_state_pub: Some(body_state_pub),
            control_state_pub: Some(control_state_pub),
        })
    }

    pub async fn publish_imu<M: Message>(&self, msg: &M) -> Result<()> {
        self.imu_pub
            .as_ref()
            .expect("publisher alive until drop")
            .put(ZBytes::from(msg.encode_to_vec()))
            .await
            .map_err(|e| anyhow::anyhow!("zenoh publish imu failed: {e}"))
    }

    pub async fn publish_joints<M: Message>(&self, msg: &M) -> Result<()> {
        self.joints_pub
            .as_ref()
            .expect("publisher alive until drop")
            .put(ZBytes::from(msg.encode_to_vec()))
            .await
            .map_err(|e| anyhow::anyhow!("zenoh publish joints failed: {e}"))
    }

    pub async fn publish_body_state<M: Message>(&self, msg: &M) -> Result<()> {
        self.body_state_pub
            .as_ref()
            .expect("publisher alive until drop")
            .put(ZBytes::from(msg.encode_to_vec()))
            .await
            .map_err(|e| anyhow::anyhow!("zenoh publish body_state failed: {e}"))
    }

    pub async fn publish_control_state<M: Message>(&self, msg: &M) -> Result<()> {
        self.control_state_pub
            .as_ref()
            .expect("publisher alive until drop")
            .put(ZBytes::from(msg.encode_to_vec()))
            .await
            .map_err(|e| anyhow::anyhow!("zenoh publish control_state failed: {e}"))
    }
}

/// Real-time Zenoh liveliness watcher tracking whether at least one remote service (e.g.
/// onboard AskMe Voice on `{prefix}/liveliness/voice`) is currently connected.
pub struct LivelinessFlag {
    alive: Arc<AtomicBool>,
    _sub: SafeZenoh<Subscriber<()>>,
}

impl LivelinessFlag {
    pub async fn watch(session: &Session, key: String, alive: Arc<AtomicBool>) -> Result<Self> {
        let count = Arc::new(AtomicUsize::new(0));
        let alive_cb = Arc::clone(&alive);
        let count_cb = Arc::clone(&count);
        let sub = session
            .liveliness()
            .declare_subscriber(key.clone())
            .history(true)
            .callback(move |sample| match sample.kind() {
                SampleKind::Put => {
                    count_cb.fetch_add(1, Ordering::AcqRel);
                    alive_cb.store(true, Ordering::Release);
                }
                SampleKind::Delete => {
                    let prev = count_cb
                        .fetch_update(Ordering::AcqRel, Ordering::Acquire, |c| {
                            Some(c.saturating_sub(1))
                        })
                        .unwrap_or(0);
                    if prev <= 1 {
                        alive_cb.store(false, Ordering::Release);
                    }
                }
            })
            .await
            .map_err(|e| anyhow::anyhow!("failed watching Zenoh liveliness {key}: {e}"))?;
        Ok(Self {
            alive,
            _sub: SafeZenoh::new(sub),
        })
    }

    pub fn is_alive(&self) -> bool {
        self.alive.load(Ordering::Acquire)
    }
}

/// Handle to a running Zenoh server serving DOSO domains.
pub struct ZenohServerHandle {
    pub session: Arc<ManagedSession>,
    pub prefix: String,
    pub task: tokio::task::JoinHandle<Result<()>>,
    liveliness_watchers: Vec<LivelinessFlag>,
}

impl ZenohServerHandle {
    /// Keep a [`LivelinessFlag`] alive for the lifetime of this server handle.
    pub fn attach_liveliness(&mut self, watcher: LivelinessFlag) {
        self.liveliness_watchers.push(watcher);
    }
}

fn validate_domain_name(raw: &str) -> Result<String> {
    let trimmed = raw.trim();
    if trimmed.is_empty()
        || !trimmed
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
    {
        bail!("invalid Zenoh RPC domain name: {raw}");
    }
    Ok(trimmed.to_owned())
}

/// Spawn a Zenoh server bridging all registered `tonic::service::Routes` in-process over Zenoh.
///
/// Any topic suffix listed in `direct_broadcast_topics` (e.g. `"obs/imu"`, `"obs/joints"`) is
/// advertised directly as a shared Zenoh Pub/Sub topic rather than spinning up a per-client relay,
/// allowing `doso-brainstem` to broadcast 200Hz telemetry once to unlimited subscribers.
pub async fn spawn_zenoh_server(
    cfg: ZenohServerConfig,
    routes: Routes,
    direct_broadcast_topics: HashSet<&'static str>,
    shutdown: oneshot::Receiver<()>,
) -> Result<ZenohServerHandle> {
    let prefix = normalize_prefix(&cfg.prefix)?;
    let zcfg = build_server_config(&cfg)?;
    let session = open_zenoh_session(zcfg).await?;

    let rpc_keys: Vec<String> = match &cfg.owned_domains {
        Some(domains) => {
            if domains.is_empty() {
                bail!("ZenohServerConfig.owned_domains must not be empty when Some(...)");
            }
            let mut keys = Vec::with_capacity(domains.len());
            for domain in domains {
                let clean = validate_domain_name(domain)?;
                keys.push(domain_rpc_wildcard(&prefix, &clean));
            }
            keys
        }
        None => vec![format!("{prefix}/rpc/**")],
    };

    let (query_tx, mut query_rx) = mpsc::channel::<Query>(MAX_CONCURRENT_QUERIES * 2);
    let mut queryables = Vec::with_capacity(rpc_keys.len());
    for key in rpc_keys {
        let tx = query_tx.clone();
        let q = session
            .declare_queryable(key.clone())
            .complete(true)
            .callback(move |query| {
                let _ = tx.try_send(query);
            })
            .await
            .map_err(|e| anyhow::anyhow!("failed declaring Zenoh queryable {key}: {e}"))?;
        queryables.push(SafeZenoh::new(q));
    }
    drop(query_tx);

    let mut liveliness_handles: Vec<SafeZenoh<LivelinessToken>> =
        Vec::with_capacity(cfg.liveliness_tokens.len());
    for token_key in &cfg.liveliness_tokens {
        let clean = normalize_prefix(token_key)?;
        let tok = session
            .liveliness()
            .declare_token(clean.clone())
            .await
            .map_err(|e| anyhow::anyhow!("failed declaring Zenoh liveliness token {clean}: {e}"))?;
        liveliness_handles.push(SafeZenoh::new(tok));
    }

    let session_task = Arc::clone(&session);
    let prefix_task = prefix.clone();
    let api_key = cfg.api_key.clone();
    let broadcast_topics = Arc::new(direct_broadcast_topics);
    let router = routes.prepare();
    let concurrency = Arc::new(Semaphore::new(MAX_CONCURRENT_QUERIES));
    let (cancel_tx, cancel_rx) = watch::channel(false);

    let task = spawn_zenoh_task(async move {
        let mut shutdown = shutdown;
        loop {
            tokio::select! {
                _ = &mut shutdown => break,
                res = query_rx.recv() => {
                    let Some(query) = res else { break; };
                    let Ok(permit) = Arc::clone(&concurrency).try_acquire_owned() else {
                        reply_status_err(
                            &query,
                            &Status::resource_exhausted("zenoh server concurrency limit reached"),
                        )
                        .await;
                        continue;
                    };
                    let session = Arc::clone(&session_task);
                    let prefix = prefix_task.clone();
                    let routes = router.clone();
                    let api_key = api_key.clone();
                    let broadcast_topics = Arc::clone(&broadcast_topics);
                    let child_cancel = cancel_rx.clone();
                    spawn_zenoh_task(async move {
                        let _permit = permit;
                        handle_query(
                            session,
                            prefix,
                            routes,
                            api_key,
                            broadcast_topics,
                            child_cancel,
                            query,
                        )
                        .await;
                    });
                }
            }
        }
        // Cancel all active stream/bidi tasks, drain briefly, drop queryables & liveliness tokens,
        // and close session so listen ports unbind immediately on shutdown.
        let _ = cancel_tx.send(true);
        drop(liveliness_handles);
        drop(queryables);
        let _ = tokio::time::timeout(
            Duration::from_secs(1),
            concurrency.acquire_many(MAX_CONCURRENT_QUERIES as u32),
        )
        .await;
        let _ = session_task.session().close().await;
        Ok(())
    });

    Ok(ZenohServerHandle {
        session,
        prefix,
        task,
        liveliness_watchers: Vec::new(),
    })
}

async fn reply_status_err(query: &Query, status: &Status) {
    let _ = query
        .reply_err(ZBytes::from(encode_status_error(status)))
        .encoding(Encoding::APPLICATION_OCTET_STREAM)
        .await;
}

async fn wait_cancel(rx: &mut watch::Receiver<bool>) {
    let _ = rx.wait_for(|&cancelled| cancelled).await;
}

/// Wait until a valid authenticated close sample arrives on `close_sub` (or the subscriber closes).
/// Unauthenticated / forged samples missing the per-session token are silently ignored.
async fn wait_valid_close(
    close_sub: &Subscriber<RingChannelHandler<Sample>>,
    expected_token: &str,
) {
    loop {
        match close_sub.recv_async().await {
            Ok(sample) => {
                let valid = sample
                    .attachment()
                    .map(|a| decode_attachment(&a.to_bytes()))
                    .and_then(|m| m.get(ATTACH_SESSION_TOKEN).cloned())
                    .is_some_and(|t| constant_time_eq(t.as_bytes(), expected_token.as_bytes()));
                if valid {
                    return;
                }
            }
            Err(_) => return,
        }
    }
}

/// Monitor a publisher's `MatchListener` and return once no matching subscriber remains for at
/// least `grace` continuously (detects abrupt client `SIGKILL` / Wi-Fi disconnect).
async fn watch_subscriber_departure(
    publisher: &Publisher<'_>,
    listener: SafeZenoh<MatchListener>,
    grace: Duration,
) {
    let mut unmatched_since = match publisher.matching_status().await {
        Ok(st) if !st.matching() => Some(tokio::time::Instant::now()),
        _ => None,
    };

    loop {
        if let Some(since) = unmatched_since {
            match tokio::time::timeout_at(since + grace, listener.recv_async()).await {
                Ok(Ok(status)) => {
                    if status.matching() {
                        unmatched_since = None;
                    }
                }
                Ok(Err(_)) => return,
                Err(_) => match publisher.matching_status().await {
                    Ok(st) if st.matching() => {
                        unmatched_since = None;
                    }
                    _ => return,
                },
            }
        } else {
            match listener.recv_async().await {
                Ok(status) => {
                    if !status.matching() {
                        unmatched_since = Some(tokio::time::Instant::now());
                    }
                }
                Err(_) => return,
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn handle_query(
    session: Arc<ManagedSession>,
    prefix: String,
    mut routes: Routes,
    expected_api_key: Option<String>,
    direct_broadcast_topics: Arc<HashSet<&'static str>>,
    cancel_rx: watch::Receiver<bool>,
    query: Query,
) {
    let meta = query
        .attachment()
        .map(|a| decode_attachment(&a.to_bytes()))
        .unwrap_or_default();
    let Some(grpc_path) = meta.get(ATTACH_GRPC_PATH).cloned() else {
        reply_status_err(
            &query,
            &Status::invalid_argument("missing grpc path attachment"),
        )
        .await;
        return;
    };
    let api_key = meta.get(ATTACH_API_KEY).cloned().unwrap_or_default();
    if let Some(expected) = &expected_api_key {
        if !constant_time_eq(api_key.as_bytes(), expected.as_bytes()) {
            reply_status_err(
                &query,
                &Status::unauthenticated("invalid or missing x-api-key"),
            )
            .await;
            return;
        }
    }
    let authorization = meta.get(ATTACH_AUTHORIZATION).cloned().unwrap_or_default();
    let sid = meta.get(ATTACH_SESSION_ID).cloned().unwrap_or_default();
    let timeout_ms = meta.get(ATTACH_TIMEOUT_MS).cloned();
    let has_first_frame_flag = meta.get(ATTACH_HAS_FIRST_FRAME).cloned();
    let raw_req = query
        .payload()
        .map(|p| p.to_bytes().into_owned())
        .unwrap_or_default();

    let kind = classify_grpc_path(&grpc_path);
    match kind {
        RpcKind::Unary => {
            handle_unary_query(
                routes,
                &grpc_path,
                &api_key,
                &authorization,
                timeout_ms.as_deref(),
                raw_req,
                query,
            )
            .await;
        }
        RpcKind::MultiReplyQuery => {
            handle_multi_reply_query(
                routes,
                &grpc_path,
                &api_key,
                &authorization,
                timeout_ms.as_deref(),
                raw_req,
                cancel_rx,
                query,
            )
            .await;
        }
        RpcKind::ServerStream {
            topic_suffix,
            realtime,
        } => {
            if direct_broadcast_topics.contains(topic_suffix) {
                // When `expected_api_key` is `None`, never bypass tonic-layer auth interceptors
                // inside `routes`: probe `routes.call` and reject on `Unauthenticated`/`PermissionDenied`.
                if expected_api_key.is_none() {
                    if let Ok(req) = build_tonic_request(
                        &grpc_path,
                        &api_key,
                        &authorization,
                        timeout_ms.as_deref(),
                        unary_request_body(raw_req.clone()),
                    ) {
                        let Ok(resp) = routes.call(req).await;
                        if let Some(st) = extract_grpc_status(resp.headers()) {
                            if matches!(
                                st.code(),
                                tonic::Code::Unauthenticated | tonic::Code::PermissionDenied
                            ) {
                                reply_status_err(&query, &st).await;
                                return;
                            }
                        }
                    }
                }
                let broadcast_key = format!("{prefix}/{topic_suffix}");
                let att = encode_attachment(&[(ATTACH_TOPIC, &broadcast_key)]);
                let _ = query
                    .reply(query.key_expr().clone(), ZBytes::new())
                    .attachment(ZBytes::from(att))
                    .await;
                return;
            }
            let drop_on_congestion = kind.drop_on_congestion();
            handle_server_stream_query(
                session,
                prefix,
                routes,
                &grpc_path,
                topic_suffix,
                realtime,
                drop_on_congestion,
                &api_key,
                &authorization,
                timeout_ms.as_deref(),
                &sid,
                raw_req,
                cancel_rx,
                query,
            )
            .await;
        }
        RpcKind::BidiStream { channel, realtime } => {
            handle_bidi_query(
                session,
                prefix,
                routes,
                &grpc_path,
                channel,
                realtime,
                &api_key,
                &authorization,
                timeout_ms.as_deref(),
                &sid,
                has_first_frame_flag.as_deref(),
                raw_req,
                cancel_rx,
                query,
            )
            .await;
        }
    }
}

fn build_tonic_request(
    grpc_path: &str,
    api_key: &str,
    authorization: &str,
    timeout_ms: Option<&str>,
    body: tonic::body::Body,
) -> Result<http::Request<tonic::body::Body>> {
    let mut builder = http::Request::builder()
        .method(http::Method::POST)
        .uri(grpc_path)
        .header(http::header::CONTENT_TYPE, "application/grpc")
        .header("te", "trailers");
    if !api_key.is_empty() {
        builder = builder.header("x-api-key", HeaderValue::from_str(api_key)?);
    }
    if !authorization.is_empty() {
        builder = builder.header("authorization", HeaderValue::from_str(authorization)?);
    }
    if let Some(ms_str) = timeout_ms.filter(|s| !s.is_empty()) {
        if let Ok(ms) = ms_str.parse::<u64>() {
            builder = builder.header(
                "grpc-timeout",
                HeaderValue::from_str(&format_grpc_timeout(ms))?,
            );
        }
    }
    Ok(builder.body(body)?)
}

fn parse_timeout_duration(timeout_ms: Option<&str>) -> Option<Duration> {
    timeout_ms
        .filter(|s| !s.is_empty())
        .and_then(|s| s.parse::<u64>().ok())
        .filter(|&ms| ms > 0)
        .map(Duration::from_millis)
}

fn extract_grpc_status(headers: &http::HeaderMap) -> Option<Status> {
    let status = Status::from_header_map(headers)?;
    if status.code() == tonic::Code::Ok {
        None
    } else {
        Some(status)
    }
}

struct ChannelRequestBody {
    rx: mpsc::Receiver<Vec<u8>>,
}

impl Body for ChannelRequestBody {
    type Data = Bytes;
    type Error = Status;

    fn poll_frame(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
    ) -> Poll<Option<Result<Frame<Self::Data>, Self::Error>>> {
        match self.rx.poll_recv(cx) {
            Poll::Pending => Poll::Pending,
            Poll::Ready(Some(raw)) => Poll::Ready(Some(Ok(Frame::data(encode_grpc_frame(&raw))))),
            Poll::Ready(None) => Poll::Ready(None),
        }
    }
}

fn unary_request_body(raw: Vec<u8>) -> tonic::body::Body {
    let (tx, rx) = mpsc::channel(1);
    let _ = tx.try_send(raw);
    tonic::body::Body::new(ChannelRequestBody { rx })
}

async fn handle_unary_query(
    mut routes: Routes,
    grpc_path: &str,
    api_key: &str,
    authorization: &str,
    timeout_ms: Option<&str>,
    raw_req: Vec<u8>,
    query: Query,
) {
    let req = match build_tonic_request(
        grpc_path,
        api_key,
        authorization,
        timeout_ms,
        unary_request_body(raw_req),
    ) {
        Ok(r) => r,
        Err(err) => {
            reply_status_err(&query, &Status::invalid_argument(err.to_string())).await;
            return;
        }
    };

    let deadline = parse_timeout_duration(timeout_ms);
    let exec = async move {
        let resp = routes
            .call(req)
            .await
            .map_err(|err| Status::internal(err.to_string()))?;

        if let Some(status) = extract_grpc_status(resp.headers()) {
            return Err(status);
        }

        let mut body = resp.into_body();
        let mut splitter = GrpcFrameSplitter::default();
        let mut payload_out: Option<Vec<u8>> = None;
        let mut trailer_err: Option<Status> = None;

        while let Some(frame_res) = body.frame().await {
            match frame_res {
                Ok(frame) => {
                    if let Some(data) = frame.data_ref() {
                        splitter.push(data);
                        match splitter.next_frame() {
                            Ok(Some(msg)) => payload_out = Some(msg),
                            Ok(None) => {}
                            Err(err) => {
                                return Err(Status::internal(format!(
                                    "invalid server gRPC response frame: {err}"
                                )));
                            }
                        }
                    }
                    if let Some(trailers) = frame.trailers_ref() {
                        if let Some(status) = extract_grpc_status(trailers) {
                            trailer_err = Some(status);
                        }
                    }
                }
                Err(status) => {
                    trailer_err = Some(status);
                    break;
                }
            }
        }

        if let Some(status) = trailer_err {
            return Err(status);
        }
        Ok(payload_out.unwrap_or_default())
    };

    let result = match deadline {
        Some(limit) => match tokio::time::timeout(limit, exec).await {
            Ok(res) => res,
            Err(_) => Err(Status::deadline_exceeded(format!(
                "Zenoh server unary handler {grpc_path} timed out"
            ))),
        },
        None => exec.await,
    };

    match result {
        Ok(payload) => {
            let _ = query
                .reply(query.key_expr().clone(), ZBytes::from(payload))
                .await;
        }
        Err(status) => {
            reply_status_err(&query, &status).await;
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn handle_multi_reply_query(
    mut routes: Routes,
    grpc_path: &str,
    api_key: &str,
    authorization: &str,
    timeout_ms: Option<&str>,
    raw_req: Vec<u8>,
    mut cancel_rx: watch::Receiver<bool>,
    query: Query,
) {
    let req = match build_tonic_request(
        grpc_path,
        api_key,
        authorization,
        timeout_ms,
        unary_request_body(raw_req),
    ) {
        Ok(r) => r,
        Err(err) => {
            reply_status_err(&query, &Status::invalid_argument(err.to_string())).await;
            return;
        }
    };

    let resp = match routes.call(req).await {
        Ok(r) => r,
        Err(err) => {
            reply_status_err(&query, &Status::internal(err.to_string())).await;
            return;
        }
    };

    if let Some(status) = extract_grpc_status(resp.headers()) {
        reply_status_err(&query, &status).await;
        return;
    }

    let mut body = resp.into_body();
    let mut splitter = GrpcFrameSplitter::default();
    loop {
        tokio::select! {
            biased;
            _ = wait_cancel(&mut cancel_rx) => return,
            next = body.frame() => {
                let Some(frame_res) = next else { break; };
                match frame_res {
                    Ok(frame) => {
                        if let Some(data) = frame.data_ref() {
                            splitter.push(data);
                            loop {
                                match splitter.next_frame() {
                                    Ok(Some(msg)) => {
                                        if query
                                            .reply(query.key_expr().clone(), ZBytes::from(msg))
                                            .await
                                            .is_err()
                                        {
                                            return;
                                        }
                                    }
                                    Ok(None) => break,
                                    Err(err) => {
                                        reply_status_err(
                                            &query,
                                            &Status::internal(format!(
                                                "invalid server multi-reply gRPC frame: {err}"
                                            )),
                                        )
                                        .await;
                                        return;
                                    }
                                }
                            }
                        }
                        if let Some(trailers) = frame.trailers_ref() {
                            if let Some(status) = extract_grpc_status(trailers) {
                                reply_status_err(&query, &status).await;
                                return;
                            }
                        }
                    }
                    Err(status) => {
                        reply_status_err(&query, &status).await;
                        return;
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn handle_server_stream_query(
    session: Arc<ManagedSession>,
    prefix: String,
    mut routes: Routes,
    grpc_path: &str,
    topic_suffix: &'static str,
    realtime: bool,
    drop_on_congestion: bool,
    api_key: &str,
    authorization: &str,
    timeout_ms: Option<&str>,
    sid: &str,
    raw_req: Vec<u8>,
    mut cancel_rx: watch::Receiver<bool>,
    query: Query,
) {
    if sid.is_empty() {
        reply_status_err(&query, &Status::invalid_argument("missing session id")).await;
        return;
    }
    let session_token = match new_session_token() {
        Ok(tok) => tok,
        Err(err) => {
            reply_status_err(&query, &Status::internal(err.to_string())).await;
            return;
        }
    };

    let req = match build_tonic_request(
        grpc_path,
        api_key,
        authorization,
        timeout_ms,
        unary_request_body(raw_req),
    ) {
        Ok(r) => r,
        Err(err) => {
            reply_status_err(&query, &Status::invalid_argument(err.to_string())).await;
            return;
        }
    };

    let resp = match routes.call(req).await {
        Ok(r) => r,
        Err(err) => {
            reply_status_err(&query, &Status::internal(err.to_string())).await;
            return;
        }
    };

    if let Some(status) = extract_grpc_status(resp.headers()) {
        reply_status_err(&query, &status).await;
        return;
    }

    let session_topic = stream_session_topic(&prefix, topic_suffix, sid);
    let close_topic = format!("{session_topic}/close");
    let close_sub = match session
        .declare_subscriber(close_topic)
        .with(RingChannel::new(4))
        .await
    {
        Ok(s) => SafeZenoh::new(s),
        Err(err) => {
            reply_status_err(&query, &Status::internal(err.to_string())).await;
            return;
        }
    };

    let priority = if realtime {
        Priority::RealTime
    } else {
        Priority::InteractiveHigh
    };
    let congestion = if drop_on_congestion {
        CongestionControl::Drop
    } else {
        CongestionControl::Block
    };
    let pub_handle = match session
        .declare_publisher(session_topic.clone())
        .priority(priority)
        .congestion_control(congestion)
        .express(true)
        .await
    {
        Ok(p) => SafeZenoh::new(p),
        Err(err) => {
            reply_status_err(&query, &Status::internal(err.to_string())).await;
            return;
        }
    };

    // Wait for the client's already-declared `session_sub` to propagate BEFORE replying to the
    // open query so finite streams never publish into 0 subscribers and hang the client.
    let match_timeout = parse_timeout_duration(timeout_ms)
        .unwrap_or(Duration::from_secs(3))
        .clamp(Duration::from_secs(2), Duration::from_secs(10));
    let Some(match_listener) = wait_for_matching_subscriber(&pub_handle, match_timeout).await
    else {
        reply_status_err(
            &query,
            &Status::unavailable("zenoh stream subscriber did not match in time"),
        )
        .await;
        return;
    };

    let att = encode_attachment(&[
        (ATTACH_TOPIC, &session_topic),
        (ATTACH_SESSION_TOKEN, &session_token),
    ]);
    if query
        .reply(query.key_expr().clone(), ZBytes::new())
        .attachment(ZBytes::from(att))
        .await
        .is_err()
    {
        return;
    }
    // Drop `Query` immediately so Zenoh sends `ResponseFinal` now instead of holding a dangling
    // client `QueryState` + timeout timer for the entire stream lifetime.
    drop(query);

    let data_att = encode_attachment(&[(ATTACH_SESSION_TOKEN, &session_token)]);
    let err_att = encode_attachment(&[
        (ATTACH_SESSION_TOKEN, &session_token),
        (ATTACH_ERR_CODE, "1"),
    ]);
    let end_att = encode_attachment(&[
        (ATTACH_SESSION_TOKEN, &session_token),
        (ATTACH_STREAM_END, "1"),
    ]);

    let departure =
        watch_subscriber_departure(&pub_handle, match_listener, SUBSCRIBER_DEPARTURE_GRACE);
    tokio::pin!(departure);

    let mut body = resp.into_body();
    let mut splitter = GrpcFrameSplitter::default();
    loop {
        tokio::select! {
            biased;
            _ = wait_cancel(&mut cancel_rx) => break,
            _ = wait_valid_close(&close_sub, &session_token) => break,
            _ = &mut departure => break,
            next = body.frame() => {
                match next {
                    Some(Ok(frame)) => {
                        if let Some(data) = frame.data_ref() {
                            splitter.push(data);
                            loop {
                                match splitter.next_frame() {
                                    Ok(Some(msg)) => {
                                        if pub_handle
                                            .put(ZBytes::from(msg))
                                            .attachment(ZBytes::from(data_att.clone()))
                                            .await
                                            .is_err()
                                        {
                                            return;
                                        }
                                    }
                                    Ok(None) => break,
                                    Err(err) => {
                                        let status = Status::internal(format!(
                                            "invalid server stream gRPC frame: {err}"
                                        ));
                                        let _ = pub_handle
                                            .put(ZBytes::from(encode_status_error(&status)))
                                            .attachment(ZBytes::from(err_att.clone()))
                                            .await;
                                        return;
                                    }
                                }
                            }
                        }
                        if let Some(trailers) = frame.trailers_ref() {
                            if let Some(status) = extract_grpc_status(trailers) {
                                let _ = pub_handle
                                    .put(ZBytes::from(encode_status_error(&status)))
                                    .attachment(ZBytes::from(err_att.clone()))
                                    .await;
                                return;
                            }
                        }
                    }
                    Some(Err(status)) => {
                        let _ = pub_handle
                            .put(ZBytes::from(encode_status_error(&status)))
                            .attachment(ZBytes::from(err_att.clone()))
                            .await;
                        return;
                    }
                    None => {
                        let _ = pub_handle
                            .put(ZBytes::new())
                            .attachment(ZBytes::from(end_att))
                            .await;
                        return;
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn handle_bidi_query(
    session: Arc<ManagedSession>,
    prefix: String,
    mut routes: Routes,
    grpc_path: &str,
    channel: &'static str,
    realtime: bool,
    api_key: &str,
    authorization: &str,
    timeout_ms: Option<&str>,
    sid: &str,
    has_first_frame_flag: Option<&str>,
    first_frame: Vec<u8>,
    mut cancel_rx: watch::Receiver<bool>,
    query: Query,
) {
    if sid.is_empty() {
        reply_status_err(&query, &Status::invalid_argument("missing session id")).await;
        return;
    }
    let session_token = match new_session_token() {
        Ok(tok) => tok,
        Err(err) => {
            reply_status_err(&query, &Status::internal(err.to_string())).await;
            return;
        }
    };

    let cmd_topic = bidi_cmd_topic(&prefix, channel, sid);
    let reply_topic = bidi_reply_topic(&prefix, channel, sid);
    let close_topic = bidi_close_topic(&prefix, channel, sid);

    let cmd_sub = match session
        .declare_subscriber(cmd_topic)
        .with(RingChannel::new(64))
        .await
    {
        Ok(s) => SafeZenoh::new(s),
        Err(err) => {
            reply_status_err(&query, &Status::internal(err.to_string())).await;
            return;
        }
    };
    let close_sub = match session
        .declare_subscriber(close_topic)
        .with(RingChannel::new(4))
        .await
    {
        Ok(s) => SafeZenoh::new(s),
        Err(err) => {
            reply_status_err(&query, &Status::internal(err.to_string())).await;
            return;
        }
    };
    let priority = if realtime {
        Priority::RealTime
    } else {
        Priority::InteractiveHigh
    };
    // Use `CongestionControl::Drop` on server-to-client bidi replies so a stalled client can
    // never trigger Zenoh's 5s `wait_before_close` teardown of the server's shared transport.
    let reply_pub = match session
        .declare_publisher(reply_topic)
        .priority(priority)
        .congestion_control(CongestionControl::Drop)
        .express(true)
        .await
    {
        Ok(p) => SafeZenoh::new(p),
        Err(err) => {
            reply_status_err(&query, &Status::internal(err.to_string())).await;
            return;
        }
    };

    let (req_tx, req_rx) = mpsc::channel(32);
    let immediate_eof = has_first_frame_flag == Some("0");
    let has_first = match has_first_frame_flag {
        Some("1") => true,
        Some("0") => false,
        _ => !first_frame.is_empty(),
    };
    if has_first {
        let _ = req_tx.send(first_frame).await;
    }

    let req = match build_tonic_request(
        grpc_path,
        api_key,
        authorization,
        timeout_ms,
        tonic::body::Body::new(ChannelRequestBody { rx: req_rx }),
    ) {
        Ok(r) => r,
        Err(err) => {
            reply_status_err(&query, &Status::invalid_argument(err.to_string())).await;
            return;
        }
    };

    let resp = match routes.call(req).await {
        Ok(r) => r,
        Err(err) => {
            reply_status_err(&query, &Status::internal(err.to_string())).await;
            return;
        }
    };

    if let Some(status) = extract_grpc_status(resp.headers()) {
        reply_status_err(&query, &status).await;
        return;
    }

    // Confirm client's `reply_sub` is matched before acknowledging open so initial replies are
    // never lost and we retain the `MatchListener` to detect abrupt client crash/disconnect.
    let match_timeout = parse_timeout_duration(timeout_ms)
        .unwrap_or(Duration::from_secs(3))
        .clamp(Duration::from_secs(2), Duration::from_secs(10));
    let Some(match_listener) = wait_for_matching_subscriber(&reply_pub, match_timeout).await else {
        reply_status_err(
            &query,
            &Status::unavailable("zenoh bidi reply subscriber did not match in time"),
        )
        .await;
        return;
    };

    let open_att = encode_attachment(&[(ATTACH_SESSION_TOKEN, &session_token)]);
    if query
        .reply(query.key_expr().clone(), ZBytes::new())
        .attachment(ZBytes::from(open_att))
        .await
        .is_err()
    {
        return;
    }
    // Drop `Query` immediately so Zenoh emits `ResponseFinal` right after handshake.
    drop(query);

    let (abort_tx, mut abort_rx) = watch::channel(false);
    let mut inbound_cancel_rx = cancel_rx.clone();
    let in_abort_tx = abort_tx.clone();
    let in_token = session_token.clone();

    // Relay authenticated incoming client frames from Zenoh -> tonic request stream.
    let inbound_task = spawn_zenoh_task(async move {
        if immediate_eof {
            drop(req_tx);
            return;
        }
        let mut idle_deadline = tokio::time::Instant::now() + BIDI_IDLE_TIMEOUT;
        loop {
            tokio::select! {
                biased;
                _ = wait_cancel(&mut inbound_cancel_rx) => {
                    let _ = in_abort_tx.send(true);
                    break;
                }
                _ = wait_valid_close(&close_sub, &in_token) => {
                    let _ = in_abort_tx.send(true);
                    break;
                }
                _ = tokio::time::sleep_until(idle_deadline) => {
                    let _ = in_abort_tx.send(true);
                    break;
                }
                sample = cmd_sub.recv_async() => {
                    let Ok(s) = sample else {
                        let _ = in_abort_tx.send(true);
                        break;
                    };
                    let meta = s
                        .attachment()
                        .map(|a| decode_attachment(&a.to_bytes()))
                        .unwrap_or_default();
                    let valid_tok = meta
                        .get(ATTACH_SESSION_TOKEN)
                        .is_some_and(|t| constant_time_eq(t.as_bytes(), in_token.as_bytes()));
                    if !valid_tok {
                        continue;
                    }
                    idle_deadline = tokio::time::Instant::now() + BIDI_IDLE_TIMEOUT;
                    if meta.contains_key(ATTACH_STREAM_END) {
                        // Clean FIFO in-band half-close: drop `req_tx` without aborting outbound
                        // replies so the tonic handler can send its final confirmation frame.
                        break;
                    }
                    if meta.contains_key(ATTACH_PING) {
                        continue;
                    }
                    let payload = s.payload().to_bytes().into_owned();
                    tokio::select! {
                        biased;
                        _ = wait_cancel(&mut inbound_cancel_rx) => {
                            let _ = in_abort_tx.send(true);
                            break;
                        }
                        _ = wait_valid_close(&close_sub, &in_token) => {
                            let _ = in_abort_tx.send(true);
                            break;
                        }
                        res = req_tx.send(payload) => {
                            if res.is_err() {
                                break;
                            }
                        }
                    }
                }
            }
        }
        drop(req_tx);
    });

    let data_att = encode_attachment(&[(ATTACH_SESSION_TOKEN, &session_token)]);
    let err_att = encode_attachment(&[
        (ATTACH_SESSION_TOKEN, &session_token),
        (ATTACH_ERR_CODE, "1"),
    ]);
    let end_att = encode_attachment(&[
        (ATTACH_SESSION_TOKEN, &session_token),
        (ATTACH_STREAM_END, "1"),
    ]);

    let departure =
        watch_subscriber_departure(&reply_pub, match_listener, SUBSCRIBER_DEPARTURE_GRACE);
    tokio::pin!(departure);

    let mut body = resp.into_body();
    let mut splitter = GrpcFrameSplitter::default();

    // Relay outbound server replies from tonic response stream -> Zenoh reply topic.
    let mut sent_terminal = false;
    loop {
        tokio::select! {
            biased;
            _ = wait_cancel(&mut cancel_rx) => {
                sent_terminal = true;
                break;
            }
            _ = wait_cancel(&mut abort_rx) => {
                sent_terminal = true;
                break;
            }
            _ = &mut departure => {
                let _ = abort_tx.send(true);
                sent_terminal = true;
                break;
            }
            next = body.frame() => {
                let Some(frame_res) = next else { break; };
                match frame_res {
                    Ok(frame) => {
                        if let Some(data) = frame.data_ref() {
                            splitter.push(data);
                            loop {
                                match splitter.next_frame() {
                                    Ok(Some(msg)) => {
                                        if reply_pub
                                            .put(ZBytes::from(msg))
                                            .attachment(ZBytes::from(data_att.clone()))
                                            .await
                                            .is_err()
                                        {
                                            sent_terminal = true;
                                            break;
                                        }
                                    }
                                    Ok(None) => break,
                                    Err(err) => {
                                        let status = Status::internal(format!(
                                            "invalid server bidi gRPC frame: {err}"
                                        ));
                                        let _ = reply_pub
                                            .put(ZBytes::from(encode_status_error(&status)))
                                            .attachment(ZBytes::from(err_att.clone()))
                                            .await;
                                        sent_terminal = true;
                                        break;
                                    }
                                }
                            }
                            if sent_terminal {
                                break;
                            }
                        }
                        if let Some(trailers) = frame.trailers_ref() {
                            if let Some(status) = extract_grpc_status(trailers) {
                                let _ = reply_pub
                                    .put(ZBytes::from(encode_status_error(&status)))
                                    .attachment(ZBytes::from(err_att.clone()))
                                    .await;
                                sent_terminal = true;
                                break;
                            }
                        }
                    }
                    Err(status) => {
                        let _ = reply_pub
                            .put(ZBytes::from(encode_status_error(&status)))
                            .attachment(ZBytes::from(err_att.clone()))
                            .await;
                        sent_terminal = true;
                        break;
                    }
                }
            }
        }
    }

    if !sent_terminal {
        let _ = reply_pub
            .put(ZBytes::new())
            .attachment(ZBytes::from(end_att))
            .await;
    }
    let _ = abort_tx.send(true);
    inbound_task.abort();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_server_config_disables_multicast_scouting_and_shm() {
        let cfg = ZenohServerConfig::default();
        assert!(!cfg.scouting_multicast);
        assert!(!cfg.shm_enabled);
        let zcfg = build_server_config(&cfg).unwrap();
        assert_eq!(
            zcfg.get_json("scouting/multicast/enabled").unwrap(),
            "false"
        );
        assert_eq!(zcfg.get_json("scouting/gossip/enabled").unwrap(), "false");
    }

    #[test]
    fn multicast_scouting_still_blocks_peer_autoconnect_and_gossip() {
        let cfg = ZenohServerConfig {
            scouting_multicast: true,
            ..Default::default()
        };
        let zcfg = build_server_config(&cfg).unwrap();
        assert_eq!(zcfg.get_json("scouting/multicast/enabled").unwrap(), "true");
        assert_eq!(zcfg.get_json("scouting/gossip/enabled").unwrap(), "false");
        let autoconnect = zcfg.get_json("scouting/multicast/autoconnect").unwrap();
        assert!(
            autoconnect.contains("\"peer\":[]") || autoconnect.contains("\"peer\": []"),
            "unexpected multicast autoconnect config: {autoconnect}"
        );
    }

    #[test]
    fn validates_server_tls_identity_pair() {
        let missing_key = ZenohServerConfig {
            tls_cert_pem: Some(b"cert".to_vec()),
            ..Default::default()
        };
        assert!(build_server_config(&missing_key).is_err());

        let ok_tls = ZenohServerConfig::default()
            .with_tls_identity(b"cert-pem".to_vec(), b"key-pem".to_vec());
        assert!(build_server_config(&ok_tls).is_ok());
    }
}
