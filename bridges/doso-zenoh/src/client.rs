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
use zenoh::qos::{CongestionControl, Priority};
use zenoh::query::ConsolidationMode;
use zenoh::Session;

use crate::body::{
    grpc_error_response, grpc_ok_response, grpc_unary_response, BodyEvent, CancelGuard,
    ZenohResponseBody,
};
use crate::codec::{
    collect_unary_proto, decode_attachment, decode_status_error, encode_attachment,
    parse_grpc_timeout_ms, GrpcFrameSplitter, ATTACH_API_KEY, ATTACH_ERR_CODE, ATTACH_GRPC_PATH,
    ATTACH_SESSION_ID, ATTACH_STREAM_END, ATTACH_TIMEOUT_MS,
};
use crate::keyspace::{
    bidi_close_topic, bidi_cmd_topic, bidi_reply_topic, classify_grpc_path, new_session_id,
    rpc_key, stream_session_topic, RpcKind, ZenohEndpoint,
};

pub const ATTACH_TOPIC: &str = "topic";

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
            let _ = cfg.insert_json5("scouting/multicast/enabled", "false");
            let _ = cfg.insert_json5("scouting/gossip/enabled", "false");
        }
    }
    if let Some(ca_pem) = &endpoint.tls_ca_pem {
        let b64 = encode_base64(ca_pem);
        let quoted = serde_json_string(&b64);
        cfg.insert_json5("transport/link/tls/root_ca_certificate_base64", &quoted)
            .map_err(|e| anyhow::anyhow!("zenoh TLS CA config error: {e}"))?;
        let _ = cfg.insert_json5("transport/link/tls/verify_name_on_connect", "true");
    }
    // Enable transparent zero-copy shared memory when communicating on the same host.
    let _ = cfg.insert_json5("transport/shared_memory/enabled", "true");
    let _ = cfg.insert_json5(
        "transport/shared_memory/transport_optimization/enabled",
        "true",
    );
    Ok(cfg)
}

fn serde_json_string(item: &str) -> String {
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

fn encode_base64(input: &[u8]) -> String {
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

pub(crate) async fn wait_for_matching_subscriber(
    publisher: &zenoh::pubsub::Publisher<'_>,
    max_wait: Duration,
) {
    if let Ok(status) = publisher.matching_status().await {
        if status.matching() {
            return;
        }
    }
    let Ok(listener) = publisher.matching_listener().await else {
        return;
    };
    if let Ok(status) = publisher.matching_status().await {
        if status.matching() {
            return;
        }
    }
    let deadline = tokio::time::Instant::now() + max_wait;
    while let Ok(Ok(status)) = tokio::time::timeout_at(deadline, listener.recv_async()).await {
        if status.matching() {
            return;
        }
    }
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

fn is_current_thread_runtime() -> bool {
    tokio::runtime::Handle::try_current()
        .map(|h| h.runtime_flavor() == tokio::runtime::RuntimeFlavor::CurrentThread)
        .unwrap_or(false)
}

fn zenoh_fallback_runtime() -> &'static tokio::runtime::Runtime {
    static RT: std::sync::OnceLock<tokio::runtime::Runtime> = std::sync::OnceLock::new();
    RT.get_or_init(|| {
        tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .thread_name("doso-zenoh-rt")
            .enable_all()
            .build()
            .expect("failed creating fallback multi-thread runtime for Zenoh")
    })
}

/// Spawn a task that holds Zenoh entities safely even when called from a `current_thread` Tokio runtime.
pub(crate) fn spawn_zenoh_task<F>(fut: F) -> tokio::task::JoinHandle<F::Output>
where
    F: Future + Send + 'static,
    F::Output: Send + 'static,
{
    if is_current_thread_runtime() {
        zenoh_fallback_runtime().spawn(fut)
    } else {
        tokio::spawn(fut)
    }
}

/// Drop a Zenoh entity safely without triggering `ZRuntime::block_in_place` panics on `current_thread`.
pub(crate) fn drop_zenoh<T: Send + 'static>(val: T) {
    if is_current_thread_runtime() {
        zenoh_fallback_runtime().spawn_blocking(move || drop(val));
    } else {
        drop(val);
    }
}

/// `zenoh::Session` wrapper whose `Drop` safely offloads `Session::close` when dropped on a
/// `current_thread` Tokio scheduler (such as default `#[tokio::test]`).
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
            if is_current_thread_runtime() {
                zenoh_fallback_runtime().spawn(async move {
                    let _ = session.close().await;
                });
            } else {
                drop(session);
            }
        }
    }
}

/// Open a Zenoh session safely on both `multi_thread` and `current_thread` Tokio runtimes.
pub(crate) async fn open_zenoh_session(cfg: zenoh::Config) -> Result<Arc<ManagedSession>> {
    if is_current_thread_runtime() {
        let (tx, rx) = tokio::sync::oneshot::channel();
        zenoh_fallback_runtime().spawn(async move {
            let res = zenoh::open(cfg)
                .await
                .map_err(|e| anyhow::anyhow!("failed opening Zenoh session: {e}"));
            let _ = tx.send(res);
        });
        let session = rx
            .await
            .map_err(|_| anyhow::anyhow!("Zenoh runtime task cancelled"))??;
        Ok(Arc::new(ManagedSession::new(session)))
    } else {
        let session = zenoh::open(cfg)
            .await
            .map_err(|e| anyhow::anyhow!("failed opening Zenoh session: {e}"))?;
        Ok(Arc::new(ManagedSession::new(session)))
    }
}

impl ZenohChannel {
    /// Open a new Zenoh session targeting `endpoint` (e.g. `zenoh://192.168.66.190:7447`).
    pub async fn connect(endpoint: &ZenohEndpoint, timeout: Duration) -> Result<Self> {
        let cfg = build_client_config(endpoint)?;
        let session = tokio::time::timeout(timeout, open_zenoh_session(cfg))
            .await
            .context("timed out opening Zenoh session")??;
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
                self.call_unary(&key, &path, &api_key, timeout, explicit_timeout_ms, raw_req)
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
                self.call_multi_reply(&key, &path, &api_key, timeout, explicit_timeout_ms, raw_req)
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
                    timeout,
                    explicit_timeout_ms,
                    req.into_body(),
                )
                .await
            }
        }
    }

    async fn call_unary(
        &self,
        key: &str,
        grpc_path: &str,
        api_key: &str,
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
                    Err(err) => Ok(grpc_error_response(decode_status_error(
                        &err.payload().to_bytes(),
                    ))),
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

    async fn call_multi_reply(
        &self,
        key: &str,
        grpc_path: &str,
        api_key: &str,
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
                    "zenoh multi-reply query failed: {err}"
                ))))
            }
        };

        let (tx, rx) = tokio::sync::mpsc::channel(32);
        spawn_zenoh_task(async move {
            let mut got_any = false;
            while let Ok(reply) = replies.recv_async().await {
                got_any = true;
                match reply.result() {
                    Ok(sample) => {
                        let bytes = sample.payload().to_bytes().into_owned();
                        if tx.send(BodyEvent::Message(bytes)).await.is_err() {
                            return;
                        }
                    }
                    Err(err) => {
                        let _ = tx
                            .send(BodyEvent::End(decode_status_error(
                                &err.payload().to_bytes(),
                            )))
                            .await;
                        return;
                    }
                }
            }
            let status = if got_any {
                Status::ok("")
            } else {
                Status::unavailable("no Zenoh queryable answered streaming query")
            };
            let _ = tx.send(BodyEvent::End(status)).await;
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
        _realtime: bool,
        api_key: &str,
        timeout: Duration,
        explicit_timeout_ms: Option<u64>,
        raw_req: Vec<u8>,
    ) -> std::result::Result<http::Response<tonic::body::Body>, Status> {
        let sid = new_session_id();
        let session_topic = stream_session_topic(&self.prefix, topic_suffix, &sid);
        let broadcast_topic = format!("{}/{topic_suffix}", self.prefix);

        // Subscribe to BOTH the per-session stream topic and (when relevant) the shared broadcast
        // topic before sending the open query so zero early samples are missed.
        let session_sub = match self.session.declare_subscriber(session_topic.clone()).await {
            Ok(sub) => sub,
            Err(err) => {
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh subscribe failed: {err}"
                ))))
            }
        };
        let broadcast_sub = self
            .session
            .declare_subscriber(broadcast_topic.clone())
            .await
            .ok();

        let timeout_str = explicit_timeout_ms
            .map(|ms| ms.to_string())
            .unwrap_or_default();
        let att = encode_attachment(&[
            (ATTACH_GRPC_PATH, grpc_path),
            (ATTACH_API_KEY, api_key),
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

        let (initial_msg, use_broadcast) = match open_res {
            Ok(Ok(reply)) => match reply.result() {
                Ok(sample) => {
                    let initial = sample.payload().to_bytes().into_owned();
                    let meta = sample
                        .attachment()
                        .map(|a| decode_attachment(&a.to_bytes()))
                        .unwrap_or_default();
                    let use_bcast = meta.get(ATTACH_TOPIC).map(String::as_str)
                        == Some(broadcast_topic.as_str());
                    (
                        if initial.is_empty() {
                            None
                        } else {
                            Some(initial)
                        },
                        use_bcast,
                    )
                }
                Err(err) => {
                    drop_zenoh(session_sub);
                    drop_zenoh(broadcast_sub);
                    return Ok(grpc_error_response(decode_status_error(
                        &err.payload().to_bytes(),
                    )));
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
                None => {
                    return Ok(grpc_error_response(Status::unavailable(
                        "failed subscribing to Zenoh broadcast topic",
                    )))
                }
            }
        } else {
            drop_zenoh(broadcast_sub);
            session_sub
        };

        let (tx, rx) = tokio::sync::mpsc::channel(64);
        if let Some(first) = initial_msg {
            let _ = tx.send(BodyEvent::Message(first)).await;
        }

        let close_session = Arc::clone(&self.session);
        let close_key = format!("{session_topic}/close");
        let send_close = !use_broadcast;
        let guard = CancelGuard::new(move || {
            if send_close {
                spawn_zenoh_task(async move {
                    let _ = close_session
                        .put(&close_key, ZBytes::new())
                        .priority(Priority::InteractiveHigh)
                        .express(true)
                        .await;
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
                        if let Some(att) = sample.attachment() {
                            let meta = decode_attachment(&att.to_bytes());
                            if meta.contains_key(ATTACH_ERR_CODE) {
                                let status = decode_status_error(&sample.payload().to_bytes());
                                let _ = tx.send(BodyEvent::End(status)).await;
                                break;
                            }
                            if meta.contains_key(ATTACH_STREAM_END) {
                                let _ = tx.send(BodyEvent::End(Status::ok(""))).await;
                                break;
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
        timeout: Duration,
        explicit_timeout_ms: Option<u64>,
        mut req_body: tonic::body::Body,
    ) -> std::result::Result<http::Response<tonic::body::Body>, Status> {
        let sid = new_session_id();
        let cmd_topic = bidi_cmd_topic(&self.prefix, channel, &sid);
        let reply_topic = bidi_reply_topic(&self.prefix, channel, &sid);
        let close_topic = bidi_close_topic(&self.prefix, channel, &sid);

        let reply_sub = match self.session.declare_subscriber(reply_topic).await {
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
        let cmd_pub = match self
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
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh bidi cmd publisher failed: {err}"
                ))));
            }
        };

        // Read the first outbound gRPC frame (Input for Teleop, Enter for ExternalControl) so we
        // pass it in the open query (guarantees zero race between subscriber readiness and handshake).
        let mut splitter = GrpcFrameSplitter::default();
        let first_frame = loop {
            if let Ok(Some(f)) = splitter.next_frame() {
                break Some(f);
            }
            match tokio::time::timeout(timeout, req_body.frame()).await {
                Ok(Some(Ok(frame))) => {
                    if let Some(data) = frame.data_ref() {
                        splitter.push(data);
                    }
                }
                Ok(Some(Err(err))) => {
                    drop_zenoh(reply_sub);
                    drop_zenoh(cmd_pub);
                    return Ok(grpc_error_response(Status::invalid_argument(format!(
                        "bidi request stream error: {err}"
                    ))));
                }
                Ok(None) => break None,
                Err(_) => {
                    drop_zenoh(reply_sub);
                    drop_zenoh(cmd_pub);
                    return Ok(grpc_error_response(Status::deadline_exceeded(
                        "timed out waiting for initial bidi request frame",
                    )));
                }
            }
        };

        let timeout_str = explicit_timeout_ms
            .map(|ms| ms.to_string())
            .unwrap_or_default();
        let att = encode_attachment(&[
            (ATTACH_GRPC_PATH, grpc_path),
            (ATTACH_API_KEY, api_key),
            (ATTACH_SESSION_ID, &sid),
            (ATTACH_TIMEOUT_MS, &timeout_str),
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
                drop_zenoh(cmd_pub);
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "zenoh bidi open query failed: {err}"
                ))));
            }
        };

        let open_res =
            tokio::time::timeout(timeout + Duration::from_millis(250), replies.recv_async()).await;
        drop_zenoh(replies);

        let initial_reply = match open_res {
            Ok(Ok(reply)) => match reply.result() {
                Ok(sample) => {
                    let bytes = sample.payload().to_bytes().into_owned();
                    if bytes.is_empty() {
                        None
                    } else {
                        Some(bytes)
                    }
                }
                Err(err) => {
                    drop_zenoh(reply_sub);
                    drop_zenoh(cmd_pub);
                    return Ok(grpc_error_response(decode_status_error(
                        &err.payload().to_bytes(),
                    )));
                }
            },
            Ok(Err(_)) => {
                drop_zenoh(reply_sub);
                drop_zenoh(cmd_pub);
                return Ok(grpc_error_response(Status::unavailable(format!(
                    "no Zenoh queryable answered bidi stream {rpc_key}"
                ))));
            }
            Err(_) => {
                drop_zenoh(reply_sub);
                drop_zenoh(cmd_pub);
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
        let close_session_up = Arc::clone(&self.session);
        let close_topic_up = close_topic.clone();
        let pump_task = spawn_zenoh_task(async move {
            wait_for_matching_subscriber(&cmd_pub, Duration::from_millis(300)).await;
            loop {
                while let Ok(Some(raw)) = splitter.next_frame() {
                    if cmd_pub.put(ZBytes::from(raw)).await.is_err() {
                        return;
                    }
                }
                match req_body.frame().await {
                    Some(Ok(frame)) => {
                        if let Some(data) = frame.data_ref() {
                            splitter.push(data);
                        }
                    }
                    Some(Err(_)) | None => break,
                }
            }
            let _ = close_session_up
                .put(&close_topic_up, ZBytes::new())
                .priority(Priority::InteractiveHigh)
                .express(true)
                .await;
        });

        // Pump server replies from Zenoh reply subscriber -> tonic response body.
        let close_session_dn = Arc::clone(&self.session);
        let close_topic_dn = close_topic;
        let guard = CancelGuard::new(move || {
            pump_task.abort();
            spawn_zenoh_task(async move {
                let _ = close_session_dn
                    .put(&close_topic_dn, ZBytes::new())
                    .priority(Priority::InteractiveHigh)
                    .express(true)
                    .await;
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
                            if meta.contains_key(ATTACH_ERR_CODE) {
                                let status = decode_status_error(&sample.payload().to_bytes());
                                let _ = tx.send(BodyEvent::End(status)).await;
                                break;
                            }
                            if meta.contains_key(ATTACH_STREAM_END) {
                                let _ = tx.send(BodyEvent::End(Status::ok(""))).await;
                                break;
                            }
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
