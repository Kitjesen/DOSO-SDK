//! Pure-Rust Zenoh server bridge + direct 200Hz Express/SHM telemetry publisher.
//!
//! Serves ALL 8 `doso.v1.*` domains in-process directly over Zenoh with zero TCP loopback,
//! while allowing `doso-brainstem` to publish high-frequency IMU / 16-DOF Joint / BodyState
//! streams directly onto canonical Zenoh topics (`doso/{ns}/obs/imu`, `doso/{ns}/obs/joints`).

use std::collections::HashSet;
use std::pin::Pin;
use std::sync::Arc;
use std::task::{Context, Poll};
use std::time::Duration;

use anyhow::Result;
use bytes::Bytes;
use http::HeaderValue;
use http_body::{Body, Frame};
use http_body_util::BodyExt;
use prost::Message;
use tokio::sync::{mpsc, oneshot};
use tonic::service::Routes;
use tonic::Status;
use tower_service::Service;
use zenoh::bytes::ZBytes;
use zenoh::pubsub::Publisher;
use zenoh::qos::{CongestionControl, Priority};
use zenoh::query::Query;
use zenoh::Session;

use crate::client::{
    drop_zenoh, open_zenoh_session, serde_json_array, spawn_zenoh_task,
    wait_for_matching_subscriber, ManagedSession, ATTACH_TOPIC,
};
use crate::codec::{
    decode_attachment, encode_attachment, encode_grpc_frame, encode_status_error,
    GrpcFrameSplitter, ATTACH_API_KEY, ATTACH_ERR_CODE, ATTACH_GRPC_PATH, ATTACH_SESSION_ID,
    ATTACH_STREAM_END, ATTACH_TIMEOUT_MS,
};
use crate::keyspace::{
    bidi_close_topic, bidi_cmd_topic, bidi_reply_topic, classify_grpc_path, normalize_prefix,
    stream_session_topic, topic_body_state, topic_control_state, topic_imu, topic_joints, RpcKind,
    DEFAULT_PREFIX,
};

/// Server configuration for mounting DOSO services over pure-Rust Zenoh.
#[derive(Debug, Clone)]
pub struct ZenohServerConfig {
    /// Listen endpoints (e.g. `["tcp/0.0.0.0:7447"]` or `["tcp/127.0.0.1:0"]`).
    pub listen: Vec<String>,
    /// Keyspace prefix (default `doso/default`).
    pub prefix: String,
    /// Enable multicast LAN scouting (default true in production, false in isolated tests).
    pub scouting_multicast: bool,
    /// Enable transparent Zenoh shared-memory zero-copy optimization on same host.
    pub shm_enabled: bool,
    /// Optional expected `x-api-key` for validating broadcast-topic open queries.
    pub api_key: Option<String>,
}

impl Default for ZenohServerConfig {
    fn default() -> Self {
        Self {
            listen: vec!["tcp/0.0.0.0:7447".to_owned()],
            prefix: DEFAULT_PREFIX.to_owned(),
            scouting_multicast: true,
            shm_enabled: true,
            api_key: None,
        }
    }
}

/// Build a Zenoh peer/router server `Config`.
pub fn build_server_config(cfg: &ZenohServerConfig) -> Result<zenoh::Config> {
    let mut zcfg = zenoh::Config::default();
    zcfg.insert_json5("mode", "\"peer\"")
        .map_err(|e| anyhow::anyhow!("zenoh server mode config error: {e}"))?;
    if !cfg.listen.is_empty() {
        let json = serde_json_array(&cfg.listen);
        zcfg.insert_json5("listen/endpoints", &json)
            .map_err(|e| anyhow::anyhow!("zenoh listen/endpoints config error: {e}"))?;
    }
    let scout = if cfg.scouting_multicast {
        "true"
    } else {
        "false"
    };
    let _ = zcfg.insert_json5("scouting/multicast/enabled", scout);
    let _ = zcfg.insert_json5("scouting/gossip/enabled", scout);
    let shm = if cfg.shm_enabled { "true" } else { "false" };
    let _ = zcfg.insert_json5("transport/shared_memory/enabled", shm);
    let _ = zcfg.insert_json5(
        "transport/shared_memory/transport_optimization/enabled",
        shm,
    );
    Ok(zcfg)
}

/// Direct high-frequency telemetry publisher mounted in `doso-brainstem`'s 200Hz loop.
///
/// Publishes raw Protobuf payloads onto canonical Zenoh keys (`{prefix}/obs/imu`, `{prefix}/obs/joints`,
/// `{prefix}/motion/body_state`) using `Priority::RealTime` + `CongestionControl::Drop` + `express(true)`
/// with transparent Zenoh SHM zero-copy on same-host subscribers.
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

/// Handle to a running Zenoh server serving all 8 DOSO domains.
pub struct ZenohServerHandle {
    pub session: Arc<ManagedSession>,
    pub prefix: String,
    pub task: tokio::task::JoinHandle<Result<()>>,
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
    let rpc_wildcard = format!("{prefix}/rpc/**");
    let queryable = session
        .declare_queryable(rpc_wildcard.clone())
        .complete(true)
        .await
        .map_err(|e| anyhow::anyhow!("failed declaring Zenoh queryable {rpc_wildcard}: {e}"))?;

    let session_task = Arc::clone(&session);
    let prefix_task = prefix.clone();
    let api_key = cfg.api_key.clone();
    let broadcast_topics = Arc::new(direct_broadcast_topics);
    let router = routes.prepare();

    let task = spawn_zenoh_task(async move {
        let mut shutdown = shutdown;
        loop {
            tokio::select! {
                _ = &mut shutdown => break,
                res = queryable.recv_async() => {
                    let Ok(query) = res else { break; };
                    let session = Arc::clone(&session_task);
                    let prefix = prefix_task.clone();
                    let routes = router.clone();
                    let api_key = api_key.clone();
                    let broadcast_topics = Arc::clone(&broadcast_topics);
                    spawn_zenoh_task(async move {
                        handle_query(session, prefix, routes, api_key, broadcast_topics, query).await;
                    });
                }
            }
        }
        drop(queryable);
        Ok(())
    });

    Ok(ZenohServerHandle {
        session,
        prefix,
        task,
    })
}

async fn handle_query(
    session: Arc<ManagedSession>,
    prefix: String,
    routes: Routes,
    expected_api_key: Option<String>,
    direct_broadcast_topics: Arc<HashSet<&'static str>>,
    query: Query,
) {
    let meta = query
        .attachment()
        .map(|a| decode_attachment(&a.to_bytes()))
        .unwrap_or_default();
    let Some(grpc_path) = meta.get(ATTACH_GRPC_PATH).cloned() else {
        let _ = query
            .reply_err(ZBytes::from(encode_status_error(
                &Status::invalid_argument("missing grpc path attachment"),
            )))
            .await;
        return;
    };
    let api_key = meta.get(ATTACH_API_KEY).cloned().unwrap_or_default();
    if let Some(expected) = &expected_api_key {
        if api_key != *expected {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(&Status::unauthenticated(
                    "invalid or missing x-api-key",
                ))))
                .await;
            return;
        }
    }
    let sid = meta.get(ATTACH_SESSION_ID).cloned().unwrap_or_default();
    let timeout_ms = meta.get(ATTACH_TIMEOUT_MS).cloned();
    let raw_req = query
        .payload()
        .map(|p| p.to_bytes().into_owned())
        .unwrap_or_default();

    match classify_grpc_path(&grpc_path) {
        RpcKind::Unary => {
            handle_unary_query(
                routes,
                &grpc_path,
                &api_key,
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
                timeout_ms.as_deref(),
                raw_req,
                query,
            )
            .await;
        }
        RpcKind::ServerStream {
            topic_suffix,
            realtime,
        } => {
            if direct_broadcast_topics.contains(topic_suffix) {
                let broadcast_key = format!("{prefix}/{topic_suffix}");
                let att = encode_attachment(&[(ATTACH_TOPIC, &broadcast_key)]);
                let _ = query
                    .reply(query.key_expr().clone(), ZBytes::new())
                    .attachment(ZBytes::from(att))
                    .await;
                return;
            }
            handle_server_stream_query(
                session,
                prefix,
                routes,
                &grpc_path,
                topic_suffix,
                realtime,
                &api_key,
                timeout_ms.as_deref(),
                &sid,
                raw_req,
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
                timeout_ms.as_deref(),
                &sid,
                raw_req,
                query,
            )
            .await;
        }
    }
}

fn build_tonic_request(
    grpc_path: &str,
    api_key: &str,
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
    if let Some(ms) = timeout_ms.filter(|s| !s.is_empty()) {
        builder = builder.header("grpc-timeout", HeaderValue::from_str(&format!("{ms}m"))?);
    }
    Ok(builder.body(body)?)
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
    timeout_ms: Option<&str>,
    raw_req: Vec<u8>,
    query: Query,
) {
    let req = match build_tonic_request(grpc_path, api_key, timeout_ms, unary_request_body(raw_req))
    {
        Ok(r) => r,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(
                    &Status::invalid_argument(err.to_string()),
                )))
                .await;
            return;
        }
    };

    let resp = match routes.call(req).await {
        Ok(r) => r,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(&Status::internal(
                    err.to_string(),
                ))))
                .await;
            return;
        }
    };

    if let Some(status) = extract_grpc_status(resp.headers()) {
        let _ = query
            .reply_err(ZBytes::from(encode_status_error(&status)))
            .await;
        return;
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
                    if let Ok(Some(msg)) = splitter.next_frame() {
                        payload_out = Some(msg);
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
        let _ = query
            .reply_err(ZBytes::from(encode_status_error(&status)))
            .await;
        return;
    }

    let _ = query
        .reply(
            query.key_expr().clone(),
            ZBytes::from(payload_out.unwrap_or_default()),
        )
        .await;
}

async fn handle_multi_reply_query(
    mut routes: Routes,
    grpc_path: &str,
    api_key: &str,
    timeout_ms: Option<&str>,
    raw_req: Vec<u8>,
    query: Query,
) {
    let req = match build_tonic_request(grpc_path, api_key, timeout_ms, unary_request_body(raw_req))
    {
        Ok(r) => r,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(
                    &Status::invalid_argument(err.to_string()),
                )))
                .await;
            return;
        }
    };

    let resp = match routes.call(req).await {
        Ok(r) => r,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(&Status::internal(
                    err.to_string(),
                ))))
                .await;
            return;
        }
    };

    if let Some(status) = extract_grpc_status(resp.headers()) {
        let _ = query
            .reply_err(ZBytes::from(encode_status_error(&status)))
            .await;
        return;
    }

    let mut body = resp.into_body();
    let mut splitter = GrpcFrameSplitter::default();
    while let Some(frame_res) = body.frame().await {
        match frame_res {
            Ok(frame) => {
                if let Some(data) = frame.data_ref() {
                    splitter.push(data);
                    while let Ok(Some(msg)) = splitter.next_frame() {
                        if query
                            .reply(query.key_expr().clone(), ZBytes::from(msg))
                            .await
                            .is_err()
                        {
                            return;
                        }
                    }
                }
                if let Some(trailers) = frame.trailers_ref() {
                    if let Some(status) = extract_grpc_status(trailers) {
                        let _ = query
                            .reply_err(ZBytes::from(encode_status_error(&status)))
                            .await;
                        return;
                    }
                }
            }
            Err(status) => {
                let _ = query
                    .reply_err(ZBytes::from(encode_status_error(&status)))
                    .await;
                return;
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
    api_key: &str,
    timeout_ms: Option<&str>,
    sid: &str,
    raw_req: Vec<u8>,
    query: Query,
) {
    let req = match build_tonic_request(grpc_path, api_key, timeout_ms, unary_request_body(raw_req))
    {
        Ok(r) => r,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(
                    &Status::invalid_argument(err.to_string()),
                )))
                .await;
            return;
        }
    };

    let resp = match routes.call(req).await {
        Ok(r) => r,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(&Status::internal(
                    err.to_string(),
                ))))
                .await;
            return;
        }
    };

    if let Some(status) = extract_grpc_status(resp.headers()) {
        let _ = query
            .reply_err(ZBytes::from(encode_status_error(&status)))
            .await;
        return;
    }

    let session_topic = stream_session_topic(&prefix, topic_suffix, sid);
    let close_topic = format!("{session_topic}/close");
    let close_sub = match session.declare_subscriber(close_topic).await {
        Ok(s) => s,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(&Status::internal(
                    err.to_string(),
                ))))
                .await;
            return;
        }
    };

    let priority = if realtime {
        Priority::RealTime
    } else {
        Priority::InteractiveHigh
    };
    let congestion = if realtime {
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
        Ok(p) => p,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(&Status::internal(
                    err.to_string(),
                ))))
                .await;
            return;
        }
    };

    let att = encode_attachment(&[(ATTACH_TOPIC, &session_topic)]);
    if query
        .reply(query.key_expr().clone(), ZBytes::new())
        .attachment(ZBytes::from(att))
        .await
        .is_err()
    {
        return;
    }

    wait_for_matching_subscriber(&pub_handle, Duration::from_millis(300)).await;

    let mut body = resp.into_body();
    let mut splitter = GrpcFrameSplitter::default();
    loop {
        tokio::select! {
            _ = close_sub.recv_async() => break,
            next = body.frame() => {
                match next {
                    Some(Ok(frame)) => {
                        if let Some(data) = frame.data_ref() {
                            splitter.push(data);
                            while let Ok(Some(msg)) = splitter.next_frame() {
                                if pub_handle.put(ZBytes::from(msg)).await.is_err() {
                                    return;
                                }
                            }
                        }
                        if let Some(trailers) = frame.trailers_ref() {
                            if let Some(status) = extract_grpc_status(trailers) {
                                let err_att = encode_attachment(&[(ATTACH_ERR_CODE, "1")]);
                                let _ = pub_handle
                                    .put(ZBytes::from(encode_status_error(&status)))
                                    .attachment(ZBytes::from(err_att))
                                    .await;
                                return;
                            }
                        }
                    }
                    Some(Err(status)) => {
                        let err_att = encode_attachment(&[(ATTACH_ERR_CODE, "1")]);
                        let _ = pub_handle
                            .put(ZBytes::from(encode_status_error(&status)))
                            .attachment(ZBytes::from(err_att))
                            .await;
                        return;
                    }
                    None => {
                        let end_att = encode_attachment(&[(ATTACH_STREAM_END, "1")]);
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
    timeout_ms: Option<&str>,
    sid: &str,
    first_frame: Vec<u8>,
    query: Query,
) {
    let cmd_topic = bidi_cmd_topic(&prefix, channel, sid);
    let reply_topic = bidi_reply_topic(&prefix, channel, sid);
    let close_topic = bidi_close_topic(&prefix, channel, sid);

    let cmd_sub = match session.declare_subscriber(cmd_topic).await {
        Ok(s) => s,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(&Status::internal(
                    err.to_string(),
                ))))
                .await;
            return;
        }
    };
    let close_sub = match session.declare_subscriber(close_topic).await {
        Ok(s) => s,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(&Status::internal(
                    err.to_string(),
                ))))
                .await;
            return;
        }
    };
    let priority = if realtime {
        Priority::RealTime
    } else {
        Priority::InteractiveHigh
    };
    let reply_pub = match session
        .declare_publisher(reply_topic)
        .priority(priority)
        .congestion_control(CongestionControl::Block)
        .express(true)
        .await
    {
        Ok(p) => p,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(&Status::internal(
                    err.to_string(),
                ))))
                .await;
            return;
        }
    };

    let (req_tx, req_rx) = mpsc::channel(32);
    if !first_frame.is_empty() {
        let _ = req_tx.send(first_frame).await;
    }

    let req = match build_tonic_request(
        grpc_path,
        api_key,
        timeout_ms,
        tonic::body::Body::new(ChannelRequestBody { rx: req_rx }),
    ) {
        Ok(r) => r,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(
                    &Status::invalid_argument(err.to_string()),
                )))
                .await;
            return;
        }
    };

    let resp = match routes.call(req).await {
        Ok(r) => r,
        Err(err) => {
            let _ = query
                .reply_err(ZBytes::from(encode_status_error(&Status::internal(
                    err.to_string(),
                ))))
                .await;
            return;
        }
    };

    if let Some(status) = extract_grpc_status(resp.headers()) {
        let _ = query
            .reply_err(ZBytes::from(encode_status_error(&status)))
            .await;
        return;
    }

    // Acknowledge bidi session open immediately; subsequent replies stream on `reply_topic`.
    if query
        .reply(query.key_expr().clone(), ZBytes::new())
        .await
        .is_err()
    {
        return;
    }

    wait_for_matching_subscriber(&reply_pub, Duration::from_millis(300)).await;

    let mut body = resp.into_body();
    let mut splitter = GrpcFrameSplitter::default();

    // Relay incoming client frames from Zenoh -> tonic request stream.
    let inbound_task = spawn_zenoh_task(async move {
        loop {
            tokio::select! {
                _ = close_sub.recv_async() => break,
                sample = cmd_sub.recv_async() => {
                    let Ok(s) = sample else { break; };
                    if req_tx.send(s.payload().to_bytes().into_owned()).await.is_err() {
                        break;
                    }
                }
            }
        }
        drop(req_tx);
    });

    // Relay outbound server replies from tonic response stream -> Zenoh reply topic.
    while let Some(frame_res) = body.frame().await {
        match frame_res {
            Ok(frame) => {
                if let Some(data) = frame.data_ref() {
                    splitter.push(data);
                    while let Ok(Some(msg)) = splitter.next_frame() {
                        if reply_pub.put(ZBytes::from(msg)).await.is_err() {
                            inbound_task.abort();
                            return;
                        }
                    }
                }
                if let Some(trailers) = frame.trailers_ref() {
                    if let Some(status) = extract_grpc_status(trailers) {
                        let err_att = encode_attachment(&[(ATTACH_ERR_CODE, "1")]);
                        let _ = reply_pub
                            .put(ZBytes::from(encode_status_error(&status)))
                            .attachment(ZBytes::from(err_att))
                            .await;
                        inbound_task.abort();
                        return;
                    }
                }
            }
            Err(status) => {
                let err_att = encode_attachment(&[(ATTACH_ERR_CODE, "1")]);
                let _ = reply_pub
                    .put(ZBytes::from(encode_status_error(&status)))
                    .attachment(ZBytes::from(err_att))
                    .await;
                inbound_task.abort();
                return;
            }
        }
    }

    let end_att = encode_attachment(&[(ATTACH_STREAM_END, "1")]);
    let _ = reply_pub
        .put(ZBytes::new())
        .attachment(ZBytes::from(end_att))
        .await;
    inbound_task.abort();
}
