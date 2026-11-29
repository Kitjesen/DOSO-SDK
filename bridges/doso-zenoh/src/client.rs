//! Pure-Rust Zenoh client transport implementing `tower::Service` for seamless `tonic` client parity.

use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;
use std::task::{Context, Poll};
use std::time::Duration;

use anyhow::{Context as _, Result};
use http_body_util::BodyExt;
use tonic::Status;
use tower_service::Service;
use zenoh::bytes::ZBytes;
use zenoh::handlers::{RingChannel, RingChannelHandler};
use zenoh::matching::{MatchingListener, MatchingStatus};
use zenoh::qos::{CongestionControl, Priority};
use zenoh::query::ConsolidationMode;
use zenoh::{Session, Wait as _};

use crate::body::{
    grpc_error_response, grpc_ok_response, grpc_unary_response, BodyEvent, CancelGuard,
    ZenohResponseBody,
};
use crate::codec::{
    collect_unary_proto, constant_time_eq, decode_attachment, decode_reply_error,
    decode_status_error, encode_attachment, is_high_rate_bidi_setpoint, parse_grpc_timeout_ms,
    GrpcFrameSplitter, ATTACH_API_KEY, ATTACH_AUTHORIZATION, ATTACH_ERR_CODE, ATTACH_GRPC_PATH,
    ATTACH_HAS_FIRST_FRAME, ATTACH_PING, ATTACH_SESSION_ID, ATTACH_SESSION_TOKEN,
    ATTACH_STREAM_END, ATTACH_TIMEOUT_MS,
};
use crate::keyspace::{
    bidi_close_topic, bidi_cmd_topic, bidi_reply_topic, classify_grpc_path, new_session_id,
    rpc_key, stream_session_topic, RpcKind, ZenohEndpoint,
};

pub const ATTACH_TOPIC: &str = "topic";

/// Default Zenoh query timeout used for `MultiReplyQuery` (`Maps.PointCloud`) when no explicit
/// `grpc-timeout` header was provided; per-chunk stalls are still bounded by `default_timeout`.
const MULTI_REPLY_TOTAL_TIMEOUT: Duration = Duration::from_secs(300);

/// Periodic transport-level liveness ping sent by idle bidirectional control streams (e.g.
/// `Teleop` held open between joystick commands) so server-side idle watchdogs distinguish
/// healthy idle sessions from crashed/disconnected clients.
const BIDI_KEEPALIVE_INTERVAL: Duration = Duration::from_secs(2);

pub(crate) type MatchListener = MatchingListener<RingChannelHandler<MatchingStatus>>;

/// Build a Zenoh client/peer `Config` from a parsed [`ZenohEndpoint`].
pub fn build_client_config(endpoint: &ZenohEndpoint) -> Result<zenoh::Config> {
    let mut cfg = zenoh::Config::default();
    if endpoint.connect.is_empty() {
        cfg.insert_json5("mode", "\"peer\"")
            .map_err(|e| anyhow::anyhow!("zenoh mode config error: {e}"))?;
    } else {
        cfg.insert_json5("mode", "\"client\"")
            .map_err(|e| anyhow::anyhow!("zenoh mode config error: {e}"))?;
        let endpoints_json = serde_json_array(&endpoint.connect);
        cfg.insert_json5("connect/endpoints", &endpoints_json)
            .map_err(|e| anyhow::anyhow!("zenoh connect/endpoints config error: {e}"))?;
        if endpoint.explicit_only {
            cfg.insert_json5("scouting/multicast/enabled", "false")
                .map_err(|e| anyhow::anyhow!("zenoh multicast scouting config error: {e}"))?;
            cfg.insert_json5("scouting/gossip/enabled", "false")
                .map_err(|e| anyhow::anyhow!("zenoh gossip scouting config error: {e}"))?;
        }
    }
    if let Some(ca_pem) = &endpoint.tls_ca_pem {
        let b64 = encode_base64(ca_pem);
        let quoted = serde_json_string(&b64);
        cfg.insert_json5("transport/link/tls/root_ca_certificate_base64", &quoted)
            .map_err(|e| anyhow::anyhow!("zenoh TLS CA config error: {e}"))?;
        cfg.insert_json5("transport/link/tls/verify_name_on_connect", "true")
            .map_err(|e| anyhow::anyhow!("zenoh TLS verify_name_on_connect config error: {e}"))?;
    }
    #[cfg(feature = "shared-memory")]
    {
        // Enable transparent zero-copy shared memory when communicating on the same host
        // (applies to payloads >= Zenoh's message_size_threshold, default 3072 B).
        cfg.insert_json5("transport/shared_memory/enabled", "true")
            .map_err(|e| anyhow::anyhow!("zenoh shared_memory config error: {e}"))?;
        cfg.insert_json5(
            "transport/shared_memory/transport_optimization/enabled",
            "true",
        )
        .map_err(|e| anyhow::anyhow!("zenoh shared_memory transport_optimization error: {e}"))?;
    }
    Ok(cfg)
}

pub(crate) fn serde_json_string(item: &str) -> String {
    let mut out = String::with_capacity(item.len() + 2);
    out.push('"');
    for ch in item.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

pub(crate) fn encode_base64(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0];
        let b1 = if chunk.len() > 1 { chunk[1] } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] } else { 0 };
        out.push(TABLE[(b0 >> 2) as usize] as char);
        out.push(TABLE[(((b0 & 0x03) << 4) | (b1 >> 4)) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[(((b1 & 0x0f) << 2) | (b2 >> 6)) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(TABLE[(b2 & 0x3f) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

/// Wait up to `max_wait` for at least one matching subscriber on `publisher`.
///
/// Returns `Some(listener)` once matched so the caller can continue monitoring subscriber
/// departure without missing any intermediate transition, or `None` if no subscriber matched.
pub(crate) async fn wait_for_matching_subscriber(
    publisher: &zenoh::pubsub::Publisher<'_>,
    max_wait: Duration,
) -> Option<MatchListener> {
    let listener = publisher
        .matching_listener()
        .with(RingChannel::new(8))
        .await
        .ok()?;
    if let Ok(status) = publisher.matching_status().await {
        if status.matching() {
            return Some(listener);
        }
    }
    let deadline = tokio::time::Instant::now() + max_wait;
    while let Ok(Ok(status)) = tokio::time::timeout_at(deadline, listener.recv_async()).await {
        if status.matching() {
            return Some(listener);
        }
    }
    if let Ok(status) = publisher.matching_status().await {
        if status.matching() {
            return Some(listener);
        }
    }
    None
}

pub(crate) fn serde_json_array(items: &[String]) -> String {
    let mut out = String::from("[");
    for (idx, item) in items.iter().enumerate() {
        if idx > 0 {
            out.push(',');
        }
        out.push('"');
        for ch in item.chars() {
            match ch {
                '"' => out.push_str("\\\""),
                '\\' => out.push_str("\\\\"),
                c => out.push(c),
            }
        }
        out.push('"');
    }
    out.push(']');
    out
}

/// Cloneable Zenoh transport channel implementing `tower::Service<http::Request<tonic::body::Body>>`.
#[derive(Clone)]
pub struct ZenohChannel {
    session: Arc<ManagedSession>,
    prefix: String,
    default_timeout: Duration,
}

impl std::fmt::Debug for ZenohChannel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ZenohChannel")
            .field("prefix", &self.prefix)
            .field("default_timeout", &self.default_timeout)
            .finish()
    }
}

/// Returns `true` when the current thread either has NO Tokio runtime or is running on a
/// `current_thread` Tokio scheduler where `block_in_place` / `tokio::spawn` would panic.
fn needs_fallback_runtime() -> bool {
    match tokio::runtime::Handle::try_current() {
        Ok(h) => h.runtime_flavor() == tokio::runtime::RuntimeFlavor::CurrentThread,
        Err(_) => true,
    }
}

fn zenoh_fallback_runtime() -> &'static tokio::runtime::Runtime {
    static RT: std::sync::OnceLock<tokio::runtime::Runtime> = std::sync::OnceLock::new();
    RT.get_or_init(|| {
        tokio::runtime::Builder::new_multi_thread()
            .worker_threads(4)
            .thread_name("doso-zenoh-rt")
            .enable_all()
            .build()
            .expect("failed creating fallback multi-thread runtime for Zenoh")
    })
}

/// Spawn a task that holds Zenoh entities safely even when called from a `current_thread`
/// Tokio runtime or a non-Tokio OS thread (e.g. FFI / drop outside runtime).
pub(crate) fn spawn_zenoh_task<F>(fut: F) -> tokio::task::JoinHandle<F::Output>
where
    F: Future + Send + 'static,
    F::Output: Send + 'static,
{
    if needs_fallback_runtime() {
        zenoh_fallback_runtime().spawn(fut)
    } else {
        tokio::spawn(fut)
    }
}

/// Drop a Zenoh entity safely without triggering `ZRuntime::block_in_place` panics on
/// `current_thread` or blocking when called outside a multi-thread runtime.
pub(crate) fn drop_zenoh<T: Send + 'static>(val: T) {
    if needs_fallback_runtime() {
        zenoh_fallback_runtime().spawn_blocking(move || drop(val));
    } else {
        drop(val);
    }
}

/// `zenoh::Session` wrapper whose `Drop` safely offloads `Session::close` without blocking
/// Tokio worker threads or panicking when dropped on `current_thread` / non-Tokio threads.
pub struct ManagedSession {
    inner: Option<Session>,
}

impl ManagedSession {
    pub(crate) fn new(session: Session) -> Self {
        Self {
            inner: Some(session),
        }
    }

    pub fn session(&self) -> &Session {
        self.inner.as_ref().expect("session alive until drop")
    }
}

impl std::ops::Deref for ManagedSession {
    type Target = Session;

    fn deref(&self) -> &Self::Target {
        self.session()
    }
}

impl Drop for ManagedSession {
    fn drop(&mut self) {
        if let Some(session) = self.inner.take() {
            match tokio::runtime::Handle::try_current() {
                Ok(h) if h.runtime_flavor() != tokio::runtime::RuntimeFlavor::CurrentThread => {
                    h.spawn(async move {
                        let _ = session.close().await;
                    });
                }
                _ => {
                    zenoh_fallback_runtime().spawn(async move {
                        let _ = session.close().await;
                    });
                }
            }
        }
    }
}

/// Open a Zenoh session inside a blocking worker thread so `tokio::time::timeout` can
/// truly interrupt slow connects even on `multi_thread` Tokio (where `zenoh::open().await`
/// otherwise runs `block_in_place` synchronously before yielding).
pub(crate) async fn open_zenoh_session_with_timeout(
    cfg: zenoh::Config,
    timeout: Option<Duration>,
) -> Result<Arc<ManagedSession>> {
    let (tx, rx) = tokio::sync::oneshot::channel();
    let opener = move || {
        let res = zenoh::open(cfg)
            .wait()
            .map_err(|e| anyhow::anyhow!("failed opening Zenoh session: {e}"));
        if let Err(Ok(session)) = tx.send(res) {
            // Caller timed out or cancelled while `zenoh::open` was in flight; close cleanly.
            let _ = session.close().wait();
        }
    };

    match tokio::runtime::Handle::try_current() {
        Ok(h) if h.runtime_flavor() != tokio::runtime::RuntimeFlavor::CurrentThread => {
            h.spawn_blocking(opener);
        }
        _ => {
            zenoh_fallback_runtime().spawn_blocking(opener);
        }
    }

    let opened = if let Some(limit) = timeout {
        tokio::time::timeout(limit, rx)
            .await
            .context("timed out opening Zenoh session")?
    } else {
        rx.await
    };

    let session = opened.map_err(|_| anyhow::anyhow!("Zenoh open task cancelled"))??;
    Ok(Arc::new(ManagedSession::new(session)))
}

/// Open a Zenoh session safely on both `multi_thread` and `current_thread` Tokio runtimes.
#[cfg(feature = "server")]
pub(crate) async fn open_zenoh_session(cfg: zenoh::Config) -> Result<Arc<ManagedSession>> {
    open_zenoh_session_with_timeout(cfg, None).await
}

fn is_direct_broadcast_candidate(topic_suffix: &str) -> bool {
    matches!(
        topic_suffix,
        "obs/imu" | "obs/joints" | "motion/body_state" | "motion/control_state"
    )
}

fn stream_channel_capacity(topic_suffix: &str, realtime: bool) -> usize {
    if realtime {
        4
    } else if matches!(
        topic_suffix,
        "obs/camera/frame" | "obs/camera/sample" | "obs/cloud"
    ) {
        16
    } else {
        64
    }
}

impl ZenohChannel {
    /// Open a new Zenoh session targeting `endpoint` (e.g. `zenoh://192.168.66.190:7447`).
    pub async fn connect(endpoint: &ZenohEndpoint, timeout: Duration) -> Result<Self> {
        let mut cfg = build_client_config(endpoint)?;
        let open_timeout_ms = timeout.as_millis().clamp(100, 60_000) as u64;
        cfg.insert_json5(
            "transport/unicast/open_timeout",
            &open_timeout_ms.to_string(),
        )
        .map_err(|e| anyhow::anyhow!("zenoh open_timeout config error: {e}"))?;
        let session = open_zenoh_session_with_timeout(cfg, Some(timeout)).await?;
        Ok(Self {
            session,
            prefix: endpoint.prefix.clone(),
            default_timeout: timeout,
        })
    }

    /// Wrap an existing Zenoh [`Session`] (useful for in-process or shared-session tests).
    pub fn from_session(session: Session, prefix: impl Into<String>, timeout: Duration) -> Self {
        Self {
            session: Arc::new(ManagedSession::new(session)),
            prefix: prefix.into(),
            default_timeout: timeout,
        }
    }

    pub fn session(&self) -> &Session {
        self.session.session()
    }

    pub fn prefix(&self) -> &str {
        &self.prefix
    }

    async fn dispatch(
        self,
        req: http::Request<tonic::body::Body>,
    ) -> std::result::Result<http::Response<tonic::body::Body>, tonic::Status> {
        let path = req.uri().path().to_owned();
        let api_key = req
            .headers()
            .get("x-api-key")
            .and_then(|v| v.to_str().ok())
            .unwrap_or("")
            .to_owned();
        let authorization = req
            .headers()
            .get("authorization")
            .and_then(|v| v.to_str().ok())
            .unwrap_or("")
            .to_owned();
        let explicit_timeout_ms = req
            .headers()
            .get("grpc-timeout")
            .and_then(|v| v.to_str().ok())
            .and_then(parse_grpc_timeout_ms);
        let timeout_ms =
            explicit_timeout_ms.unwrap_or_else(|| self.default_timeout.as_millis().max(1) as u64);
        let timeout = Duration::from_millis(timeout_ms);

        let key = match rpc_key(&self.prefix, &path) {
            Ok(k) => k,
            Err(err) => {
                return Ok(grpc_error_response(Status::invalid_argument(
                    err.to_string(),
                )))
            }
        };

        match classify_grpc_path(&path) {
            RpcKind::Unary => {
                let raw_req = match collect_unary_proto(req.into_body()).await {
                    Ok(b) => b,
                    Err(err) => {
                        return Ok(grpc_error_response(Status::invalid_argument(
                            err.to_string(),
                        )))
                    }
                };
                self.call_unary(
                    &key,
                    &path,
                    &api_key,
                    &authorization,
                    timeout,
                    explicit_timeout_ms,
                    raw_req,
                )
                .await
            }
            RpcKind::MultiReplyQuery => {
                let raw_req = match collect_unary_proto(req.into_body()).await {
                    Ok(b) => b,
                    Err(err) => {
                        return Ok(grpc_error_response(Status::invalid_argument(
                            err.to_string(),
                        )))
                    }
                };
                self.call_multi_reply(
                    &key,
                    &path,
                    &api_key,
                    &authorization,
                    timeout,
                    explicit_timeout_ms,
                    raw_req,
                )
                .await
            }
            RpcKind::ServerStream {
                topic_suffix,
                realtime,
            } => {
                let raw_req = match collect_unary_proto(req.into_body()).await {
                    Ok(b) => b,
                    Err(err) => {
                        return Ok(grpc_error_response(Status::invalid_argument(
                            err.to_string(),
                        )))
                    }
                };
                self.call_server_stream(
                    &key,
                    &path,
                    topic_suffix,
                    realtime,
                    &api_key,
                    &authorization,
                    timeout,
                    explicit_timeout_ms,
                    raw_req,
                )
                .await
            }
            RpcKind::BidiStream { channel, realtime } => {
                self.call_bidi_stream(
                    &key,
                    &path,
                    channel,
                    realtime,
                    &api_key,
                    &authorization,
                    timeout,
                    explicit_timeout_ms,
                    req.into_body(),
                )
                .await
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    async fn call_unary(
        &self,
        key: &str,
        grpc_path: &str,
        api_key: &str,
        authorization: &str,
        timeout: Duration,
        explicit_timeout_ms: Option<u64>,
        raw_req: Vec<u8>,
    ) -> std::result::Result<http::Response<tonic::body::Body>, Status> {
        let timeout_str = explicit_timeout_ms
            .map(|ms| ms.to_string())
            .unwrap_or_default();
        let att = encode_attachment(&[
            (ATTACH_GRPC_PATH, grpc_path),
            (ATTACH_API_KEY, api_key),
            (ATTACH_AUTHORIZATION, authorization),
            (ATTACH_TIMEOUT_MS, &timeout_str),
        ]);
        let replies = match self
            .session
            .get(key)
            .payload(ZBytes::from(raw_req))
            .attachment(ZBytes::from(att))
            .consolidation(ConsolidationMode::None)
            .timeout(timeout)
            .await
        {
            Ok(r) => r,
            Err(err) => {
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh query failed: {err}"
                ))))
            }
        };

        let out =
            match tokio::time::timeout(timeout + Duration::from_millis(250), replies.recv_async())
                .await
            {
                Ok(Ok(reply)) => match reply.result() {
                    Ok(sample) => Ok(grpc_unary_response(
                        sample.payload().to_bytes().into_owned(),
                    )),
                    Err(err) => Ok(grpc_error_response(decode_reply_error(err))),
                },
                Ok(Err(_)) => Ok(grpc_error_response(Status::unavailable(format!(
                    "no Zenoh queryable answered {key}"
                )))),
                Err(_) => Ok(grpc_error_response(Status::deadline_exceeded(format!(
                    "Zenoh RPC {grpc_path} timed out"
                )))),
            };
        drop_zenoh(replies);
        out
    }

    #[allow(clippy::too_many_arguments)]
    async fn call_multi_reply(
        &self,
        key: &str,
        grpc_path: &str,
        api_key: &str,
        authorization: &str,
        timeout: Duration,
        explicit_timeout_ms: Option<u64>,
        raw_req: Vec<u8>,
    ) -> std::result::Result<http::Response<tonic::body::Body>, Status> {
        let timeout_str = explicit_timeout_ms
            .map(|ms| ms.to_string())
            .unwrap_or_default();
        let att = encode_attachment(&[
            (ATTACH_GRPC_PATH, grpc_path),
            (ATTACH_API_KEY, api_key),
            (ATTACH_AUTHORIZATION, authorization),
            (ATTACH_TIMEOUT_MS, &timeout_str),
        ]);
        // When no explicit `grpc-timeout` is supplied (e.g. large `Maps.PointCloud` downloads),
        // allow up to `MULTI_REPLY_TOTAL_TIMEOUT` total while still enforcing `idle_timeout`
        // between consecutive chunks.
        let query_timeout = if explicit_timeout_ms.is_some() {
            timeout
        } else {
            self.default_timeout.max(MULTI_REPLY_TOTAL_TIMEOUT)
        };
        let idle_timeout = timeout;

        let replies = match self
            .session
            .get(key)
            .payload(ZBytes::from(raw_req))
            .attachment(ZBytes::from(att))
            .consolidation(ConsolidationMode::None)
            .timeout(query_timeout)
            .await
        {
            Ok(r) => r,
            Err(err) => {
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh multi-reply query failed: {err}"
                ))))
            }
        };

        let (tx, rx) = tokio::sync::mpsc::channel(32);
        let path_owned = grpc_path.to_owned();
        spawn_zenoh_task(async move {
            let mut got_any = false;
            loop {
                tokio::select! {
                    biased;
                    _ = tx.closed() => break,
                    step = tokio::time::timeout(idle_timeout, replies.recv_async()) => {
                        match step {
                            Ok(Ok(reply)) => {
                                got_any = true;
                                match reply.result() {
                                    Ok(sample) => {
                                        let bytes = sample.payload().to_bytes().into_owned();
                                        if tx.send(BodyEvent::Message(bytes)).await.is_err() {
                                            break;
                                        }
                                    }
                                    Err(err) => {
                                        let _ = tx.send(BodyEvent::End(decode_reply_error(err))).await;
                                        break;
                                    }
                                }
                            }
                            Ok(Err(_)) => {
                                let status = if got_any {
                                    Status::ok("")
                                } else {
                                    Status::unavailable(
                                        "no Zenoh queryable answered streaming query",
                                    )
                                };
                                let _ = tx.send(BodyEvent::End(status)).await;
                                break;
                            }
                            Err(_) => {
                                let _ = tx
                                    .send(BodyEvent::End(Status::deadline_exceeded(format!(
                                        "Zenoh streaming query {path_owned} timed out"
                                    ))))
                                    .await;
                                break;
                            }
                        }
                    }
                }
            }
            drop(replies);
        });

        Ok(grpc_ok_response(
            ZenohResponseBody::new(rx, None).into_tonic_body(),
        ))
    }

    #[allow(clippy::too_many_arguments)]
    async fn call_server_stream(
        &self,
        rpc_key: &str,
        grpc_path: &str,
        topic_suffix: &'static str,
        realtime: bool,
        api_key: &str,
        authorization: &str,
        timeout: Duration,
        explicit_timeout_ms: Option<u64>,
        raw_req: Vec<u8>,
    ) -> std::result::Result<http::Response<tonic::body::Body>, Status> {
        let sid = new_session_id();
        let session_topic = stream_session_topic(&self.prefix, topic_suffix, &sid);
        let broadcast_topic = format!("{}/{topic_suffix}", self.prefix);
        let ring_cap = stream_channel_capacity(topic_suffix, realtime);

        // Non-blocking RingChannel guarantees a slow consumer NEVER stalls Zenoh's RX thread.
        let session_sub = match self
            .session
            .declare_subscriber(session_topic.clone())
            .with(RingChannel::new(ring_cap))
            .await
        {
            Ok(sub) => sub,
            Err(err) => {
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh subscribe failed: {err}"
                ))))
            }
        };
        let broadcast_sub = if is_direct_broadcast_candidate(topic_suffix) {
            self.session
                .declare_subscriber(broadcast_topic.clone())
                .with(RingChannel::new(ring_cap))
                .await
                .ok()
        } else {
            None
        };

        let timeout_str = explicit_timeout_ms
            .map(|ms| ms.to_string())
            .unwrap_or_default();
        let att = encode_attachment(&[
            (ATTACH_GRPC_PATH, grpc_path),
            (ATTACH_API_KEY, api_key),
            (ATTACH_AUTHORIZATION, authorization),
            (ATTACH_SESSION_ID, &sid),
            (ATTACH_TIMEOUT_MS, &timeout_str),
        ]);
        let replies = match self
            .session
            .get(rpc_key)
            .payload(ZBytes::from(raw_req))
            .attachment(ZBytes::from(att))
            .consolidation(ConsolidationMode::None)
            .timeout(timeout)
            .await
        {
            Ok(r) => r,
            Err(err) => {
                drop_zenoh(session_sub);
                drop_zenoh(broadcast_sub);
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh stream open query failed: {err}"
                ))));
            }
        };

        let open_res =
            tokio::time::timeout(timeout + Duration::from_millis(250), replies.recv_async()).await;
        drop_zenoh(replies);

        let (initial_msg, use_broadcast, session_token) = match open_res {
            Ok(Ok(reply)) => match reply.result() {
                Ok(sample) => {
                    let initial = sample.payload().to_bytes().into_owned();
                    let meta = sample
                        .attachment()
                        .map(|a| decode_attachment(&a.to_bytes()))
                        .unwrap_or_default();
                    let use_bcast = meta.get(ATTACH_TOPIC).map(String::as_str)
                        == Some(broadcast_topic.as_str());
                    let s_tok = meta.get(ATTACH_SESSION_TOKEN).cloned();
                    (
                        if initial.is_empty() {
                            None
                        } else {
                            Some(initial)
                        },
                        use_bcast,
                        s_tok,
                    )
                }
                Err(err) => {
                    drop_zenoh(session_sub);
                    drop_zenoh(broadcast_sub);
                    return Ok(grpc_error_response(decode_reply_error(err)));
                }
            },
            Ok(Err(_)) => {
                drop_zenoh(session_sub);
                drop_zenoh(broadcast_sub);
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "no Zenoh queryable answered stream {rpc_key}"
                ))));
            }
            Err(_) => {
                drop_zenoh(session_sub);
                drop_zenoh(broadcast_sub);
                return Ok(grpc_error_response(Status::deadline_exceeded(format!(
                    "Zenoh stream open {grpc_path} timed out"
                ))));
            }
        };

        let active_sub = if use_broadcast {
            drop_zenoh(session_sub);
            match broadcast_sub {
                Some(b) => b,
                None => match self
                    .session
                    .declare_subscriber(broadcast_topic.clone())
                    .with(RingChannel::new(ring_cap))
                    .await
                {
                    Ok(b) => b,
                    Err(err) => {
                        return Ok(grpc_error_response(Status::unavailable(format!(
                            "failed subscribing to Zenoh broadcast topic: {err}"
                        ))))
                    }
                },
            }
        } else {
            drop_zenoh(broadcast_sub);
            session_sub
        };

        let (tx, rx) = tokio::sync::mpsc::channel(ring_cap);
        if let Some(first) = initial_msg {
            let _ = tx.send(BodyEvent::Message(first)).await;
        }

        let close_session = Arc::clone(&self.session);
        let close_key = format!("{session_topic}/close");
        let send_close = !use_broadcast;
        let close_token = session_token.clone();
        let guard = CancelGuard::new(move || {
            if send_close {
                spawn_zenoh_task(async move {
                    let mut req = close_session
                        .put(&close_key, ZBytes::new())
                        .priority(Priority::InteractiveHigh)
                        .express(true);
                    if let Some(tok) = close_token.as_deref() {
                        req = req.attachment(ZBytes::from(encode_attachment(&[(
                            ATTACH_SESSION_TOKEN,
                            tok,
                        )])));
                    }
                    let _ = req.await;
                });
            }
        });

        spawn_zenoh_task(async move {
            loop {
                tokio::select! {
                    biased;
                    _ = tx.closed() => break,
                    res = active_sub.recv_async() => {
                        let Ok(sample) = res else {
                            let _ = tx.send(BodyEvent::End(Status::unavailable("zenoh subscription ended"))).await;
                            break;
                        };
                        if !use_broadcast {
                            if let Some(att) = sample.attachment() {
                                let meta = decode_attachment(&att.to_bytes());
                                if let Some(expected_tok) = session_token.as_deref() {
                                    let valid_tok = meta
                                        .get(ATTACH_SESSION_TOKEN)
                                        .is_some_and(|t| constant_time_eq(t.as_bytes(), expected_tok.as_bytes()));
                                    if !valid_tok {
                                        continue;
                                    }
                                }
                                if meta.contains_key(ATTACH_ERR_CODE) {
                                    let status = decode_status_error(&sample.payload().to_bytes());
                                    let _ = tx.send(BodyEvent::End(status)).await;
                                    break;
                                }
                                if meta.contains_key(ATTACH_STREAM_END) {
                                    let _ = tx.send(BodyEvent::End(Status::ok(""))).await;
                                    break;
                                }
                            } else if session_token.is_some() {
                                continue;
                            }
                        }
                        let raw = sample.payload().to_bytes().into_owned();
                        if tx.send(BodyEvent::Message(raw)).await.is_err() {
                            break;
                        }
                    }
                }
            }
            drop(active_sub);
        });

        Ok(grpc_ok_response(
            ZenohResponseBody::new(rx, Some(guard)).into_tonic_body(),
        ))
    }

    #[allow(clippy::too_many_arguments)]
    async fn call_bidi_stream(
        &self,
        rpc_key: &str,
        grpc_path: &str,
        channel: &'static str,
        realtime: bool,
        api_key: &str,
        authorization: &str,
        timeout: Duration,
        explicit_timeout_ms: Option<u64>,
        mut req_body: tonic::body::Body,
    ) -> std::result::Result<http::Response<tonic::body::Body>, Status> {
        let sid = new_session_id();
        let cmd_topic = bidi_cmd_topic(&self.prefix, channel, &sid);
        let reply_topic = bidi_reply_topic(&self.prefix, channel, &sid);
        let close_topic = bidi_close_topic(&self.prefix, channel, &sid);

        // Non-blocking RingChannel prevents slow bidi consumers from stalling Zenoh's RX thread.
        let reply_sub = match self
            .session
            .declare_subscriber(reply_topic)
            .with(RingChannel::new(64))
            .await
        {
            Ok(sub) => sub,
            Err(err) => {
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh bidi reply subscribe failed: {err}"
                ))))
            }
        };

        let priority = if realtime {
            Priority::RealTime
        } else {
            Priority::InteractiveHigh
        };
        // Both publishers share the same `cmd_topic` and priority so healthy links preserve
        // strict FIFO ordering:
        // - `cmd_pub_rt` (`Drop`) carries high-rate 50-200Hz setpoints (`Velocity`/`Frame`) so
        //   link congestion drops stale setpoints instead of triggering Zenoh's 5s session kill.
        // - `cmd_pub_ctrl` (`Block`) carries reliable lifecycle transitions (`Claim`/`Hold`/
        //   `Close`/`Enable`/`Disable`/`Heartbeat`) and in-band `ATTACH_STREAM_END` half-close.
        let cmd_pub_rt = match self
            .session
            .declare_publisher(cmd_topic.clone())
            .priority(priority)
            .congestion_control(CongestionControl::Drop)
            .express(true)
            .await
        {
            Ok(p) => p,
            Err(err) => {
                drop_zenoh(reply_sub);
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh bidi realtime cmd publisher failed: {err}"
                ))));
            }
        };
        let cmd_pub_ctrl = match self
            .session
            .declare_publisher(cmd_topic)
            .priority(priority)
            .congestion_control(CongestionControl::Block)
            .express(true)
            .await
        {
            Ok(p) => p,
            Err(err) => {
                drop_zenoh(reply_sub);
                drop_zenoh(cmd_pub_rt);
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh bidi control cmd publisher failed: {err}"
                ))));
            }
        };

        // Read the first outbound gRPC frame (Input for Teleop, Enter for ExternalControl) so we
        // pass it in the open query (guarantees zero race between subscriber readiness and handshake).
        let mut splitter = GrpcFrameSplitter::default();
        let first_frame = loop {
            match splitter.next_frame() {
                Ok(Some(f)) => break Some(f),
                Ok(None) => {}
                Err(err) => {
                    drop_zenoh(reply_sub);
                    drop_zenoh(cmd_pub_rt);
                    drop_zenoh(cmd_pub_ctrl);
                    return Ok(grpc_error_response(Status::invalid_argument(format!(
                        "invalid initial bidi gRPC frame: {err}"
                    ))));
                }
            }
            match tokio::time::timeout(timeout, req_body.frame()).await {
                Ok(Some(Ok(frame))) => {
                    if let Some(data) = frame.data_ref() {
                        splitter.push(data);
                    }
                }
                Ok(Some(Err(err))) => {
                    drop_zenoh(reply_sub);
                    drop_zenoh(cmd_pub_rt);
                    drop_zenoh(cmd_pub_ctrl);
                    return Ok(grpc_error_response(Status::invalid_argument(format!(
                        "bidi request stream error: {err}"
                    ))));
                }
                Ok(None) => break None,
                Err(_) => {
                    drop_zenoh(reply_sub);
                    drop_zenoh(cmd_pub_rt);
                    drop_zenoh(cmd_pub_ctrl);
                    return Ok(grpc_error_response(Status::deadline_exceeded(
                        "timed out waiting for initial bidi request frame",
                    )));
                }
            }
        };

        let has_first = if first_frame.is_some() { "1" } else { "0" };
        let timeout_str = explicit_timeout_ms
            .map(|ms| ms.to_string())
            .unwrap_or_default();
        let att = encode_attachment(&[
            (ATTACH_GRPC_PATH, grpc_path),
            (ATTACH_API_KEY, api_key),
            (ATTACH_AUTHORIZATION, authorization),
            (ATTACH_SESSION_ID, &sid),
            (ATTACH_TIMEOUT_MS, &timeout_str),
            (ATTACH_HAS_FIRST_FRAME, has_first),
        ]);
        let replies = match self
            .session
            .get(rpc_key)
            .payload(ZBytes::from(first_frame.unwrap_or_default()))
            .attachment(ZBytes::from(att))
            .consolidation(ConsolidationMode::None)
            .timeout(timeout)
            .await
        {
            Ok(r) => r,
            Err(err) => {
                drop_zenoh(reply_sub);
                drop_zenoh(cmd_pub_rt);
                drop_zenoh(cmd_pub_ctrl);
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh bidi open query failed: {err}"
                ))));
            }
        };

        let open_res =
            tokio::time::timeout(timeout + Duration::from_millis(250), replies.recv_async()).await;
        drop_zenoh(replies);

        let (initial_reply, session_token) = match open_res {
            Ok(Ok(reply)) => match reply.result() {
                Ok(sample) => {
                    let bytes = sample.payload().to_bytes().into_owned();
                    let s_tok = sample
                        .attachment()
                        .map(|a| decode_attachment(&a.to_bytes()))
                        .and_then(|m| m.get(ATTACH_SESSION_TOKEN).cloned());
                    (if bytes.is_empty() { None } else { Some(bytes) }, s_tok)
                }
                Err(err) => {
                    drop_zenoh(reply_sub);
                    drop_zenoh(cmd_pub_rt);
                    drop_zenoh(cmd_pub_ctrl);
                    return Ok(grpc_error_response(decode_reply_error(err)));
                }
            },
            Ok(Err(_)) => {
                drop_zenoh(reply_sub);
                drop_zenoh(cmd_pub_rt);
                drop_zenoh(cmd_pub_ctrl);
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "no Zenoh queryable answered bidi stream {rpc_key}"
                ))));
            }
            Err(_) => {
                drop_zenoh(reply_sub);
                drop_zenoh(cmd_pub_rt);
                drop_zenoh(cmd_pub_ctrl);
                return Ok(grpc_error_response(Status::deadline_exceeded(format!(
                    "Zenoh bidi open {grpc_path} timed out"
                ))));
            }
        };

        let (tx, rx) = tokio::sync::mpsc::channel(64);
        if let Some(first_rep) = initial_reply {
            let _ = tx.send(BodyEvent::Message(first_rep)).await;
        }

        // Pump subsequent client frames from tonic request body -> Zenoh cmd publisher.
        let tx_up = tx.clone();
        let up_token = session_token.clone();
        let match_wait = timeout.max(Duration::from_secs(2));
        let pump_task = spawn_zenoh_task(async move {
            let Some(_cmd_match_listener) =
                wait_for_matching_subscriber(&cmd_pub_ctrl, match_wait).await
            else {
                let _ = tx_up
                    .send(BodyEvent::End(Status::unavailable(
                        "zenoh bidi command subscriber did not match",
                    )))
                    .await;
                return;
            };

            let base_att = up_token
                .as_deref()
                .map(|t| encode_attachment(&[(ATTACH_SESSION_TOKEN, t)]));
            let ping_att = match up_token.as_deref() {
                Some(t) => encode_attachment(&[(ATTACH_SESSION_TOKEN, t), (ATTACH_PING, "1")]),
                None => encode_attachment(&[(ATTACH_PING, "1")]),
            };
            let end_att = match up_token.as_deref() {
                Some(t) => {
                    encode_attachment(&[(ATTACH_SESSION_TOKEN, t), (ATTACH_STREAM_END, "1")])
                }
                None => encode_attachment(&[(ATTACH_STREAM_END, "1")]),
            };

            let mut keepalive = tokio::time::interval(BIDI_KEEPALIVE_INTERVAL);
            keepalive.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
            keepalive.tick().await; // consume immediate first tick

            let mut clean_eof = true;
            'pump: loop {
                loop {
                    match splitter.next_frame() {
                        Ok(Some(raw)) => {
                            let is_setpoint = is_high_rate_bidi_setpoint(channel, &raw);
                            let pub_ref = if is_setpoint {
                                &cmd_pub_rt
                            } else {
                                &cmd_pub_ctrl
                            };
                            let mut put = pub_ref.put(ZBytes::from(raw));
                            if let Some(att) = &base_att {
                                put = put.attachment(ZBytes::from(att.clone()));
                            }
                            if put.await.is_err() {
                                clean_eof = false;
                                break 'pump;
                            }
                            keepalive.reset();
                        }
                        Ok(None) => break,
                        Err(err) => {
                            let _ = tx_up
                                .send(BodyEvent::End(Status::invalid_argument(format!(
                                    "invalid bidi gRPC frame: {err}"
                                ))))
                                .await;
                            clean_eof = false;
                            break 'pump;
                        }
                    }
                }
                tokio::select! {
                    _ = tx_up.closed() => {
                        clean_eof = false;
                        break 'pump;
                    }
                    _ = keepalive.tick() => {
                        let _ = cmd_pub_rt
                            .put(ZBytes::new())
                            .attachment(ZBytes::from(ping_att.clone()))
                            .await;
                    }
                    next = req_body.frame() => {
                        match next {
                            Some(Ok(frame)) => {
                                if let Some(data) = frame.data_ref() {
                                    splitter.push(data);
                                }
                            }
                            Some(Err(_)) => {
                                clean_eof = false;
                                break 'pump;
                            }
                            None => break 'pump,
                        }
                    }
                }
            }

            if clean_eof {
                // Send half-close in-band on `cmd_topic` so it is strictly FIFO-ordered after
                // the final `Action::Close` / `Release` command.
                let _ = cmd_pub_ctrl
                    .put(ZBytes::new())
                    .attachment(ZBytes::from(end_att))
                    .await;
            }
        });

        // Abort handler on CancelGuard drop (notifies server immediately on `close_topic`).
        let close_session_dn = Arc::clone(&self.session);
        let close_topic_dn = close_topic;
        let close_token_dn = session_token.clone();
        let guard = CancelGuard::new(move || {
            pump_task.abort();
            spawn_zenoh_task(async move {
                let mut req = close_session_dn
                    .put(&close_topic_dn, ZBytes::new())
                    .priority(Priority::InteractiveHigh)
                    .express(true);
                if let Some(tok) = close_token_dn.as_deref() {
                    req = req.attachment(ZBytes::from(encode_attachment(&[(
                        ATTACH_SESSION_TOKEN,
                        tok,
                    )])));
                }
                let _ = req.await;
            });
        });

        spawn_zenoh_task(async move {
            loop {
                tokio::select! {
                    biased;
                    _ = tx.closed() => break,
                    res = reply_sub.recv_async() => {
                        let Ok(sample) = res else {
                            let _ = tx.send(BodyEvent::End(Status::unavailable("zenoh bidi reply stream ended"))).await;
                            break;
                        };
                        if let Some(att) = sample.attachment() {
                            let meta = decode_attachment(&att.to_bytes());
                            if let Some(expected_tok) = session_token.as_deref() {
                                let valid_tok = meta
                                    .get(ATTACH_SESSION_TOKEN)
                                    .is_some_and(|t| constant_time_eq(t.as_bytes(), expected_tok.as_bytes()));
                                if !valid_tok {
                                    continue;
                                }
                            }
                            if meta.contains_key(ATTACH_ERR_CODE) {
                                let status = decode_status_error(&sample.payload().to_bytes());
                                let _ = tx.send(BodyEvent::End(status)).await;
                                break;
                            }
                            if meta.contains_key(ATTACH_STREAM_END) {
                                let _ = tx.send(BodyEvent::End(Status::ok(""))).await;
                                break;
                            }
                        } else if session_token.is_some() {
                            continue;
                        }
                        let raw = sample.payload().to_bytes().into_owned();
                        if tx.send(BodyEvent::Message(raw)).await.is_err() {
                            break;
                        }
                    }
                }
            }
            drop(reply_sub);
        });

        Ok(grpc_ok_response(
            ZenohResponseBody::new(rx, Some(guard)).into_tonic_body(),
        ))
    }
}

impl Service<http::Request<tonic::body::Body>> for ZenohChannel {
    type Response = http::Response<tonic::body::Body>;
    type Error = Status;
    type Future = Pin<Box<dyn Future<Output = Result<Self::Response, Self::Error>> + Send>>;

    fn poll_ready(&mut self, _cx: &mut Context<'_>) -> Poll<Result<(), Self::Error>> {
        Poll::Ready(Ok(()))
    }

    fn call(&mut self, req: http::Request<tonic::body::Body>) -> Self::Future {
        let this = self.clone();
        Box::pin(this.dispatch(req))
    }
}
