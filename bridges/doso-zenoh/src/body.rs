//! Streaming `http_body::Body` adapter producing gRPC-framed Protobuf bytes + gRPC trailers.

use std::pin::Pin;
use std::task::{Context, Poll};

use bytes::Bytes;
use http::{HeaderMap, HeaderValue};
use http_body::{Body, Frame};
use tokio::sync::mpsc;
use tonic::Status;

use crate::codec::encode_grpc_frame;

/// One item emitted onto a Zenoh-backed gRPC response body.
pub enum BodyEvent {
    /// Raw Protobuf message bytes (will be framed with 5-byte gRPC header).
    Message(Vec<u8>),
    /// Terminal gRPC status (OK or error) emitted as HTTP/2 trailers.
    End(Status),
}

/// Optional drop callback used to notify the remote Zenoh session when a client cancels a stream.
pub struct CancelGuard(Option<Box<dyn FnOnce() + Send + 'static>>);

impl CancelGuard {
    pub fn new(f: impl FnOnce() + Send + 'static) -> Self {
        Self(Some(Box::new(f)))
    }
}

impl Drop for CancelGuard {
    fn drop(&mut self) {
        if let Some(f) = self.0.take() {
            f();
        }
    }
}

/// `http_body::Body` backed by an `mpsc::Receiver<BodyEvent>`, directly consumable by `tonic::Streaming<T>`.
pub struct ZenohResponseBody {
    rx: mpsc::Receiver<BodyEvent>,
    done: bool,
    _guard: Option<CancelGuard>,
}

impl ZenohResponseBody {
    pub fn new(rx: mpsc::Receiver<BodyEvent>, guard: Option<CancelGuard>) -> Self {
        Self {
            rx,
            done: false,
            _guard: guard,
        }
    }

    pub fn into_tonic_body(self) -> tonic::body::Body {
        tonic::body::Body::new(self)
    }
}

fn trailers_for_status(status: &Status) -> HeaderMap {
    let mut trailers = status.metadata().clone().into_headers();
    let code_str = (status.code() as i32).to_string();
    if let Ok(val) = HeaderValue::from_str(&code_str) {
        trailers.insert("grpc-status", val);
    }
    if !status.message().is_empty() {
        let encoded = percent_encode(status.message());
        if let Ok(val) = HeaderValue::from_str(&encoded) {
            trailers.insert("grpc-message", val);
        }
    }
    trailers
}

fn percent_encode(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for b in input.bytes() {
        if matches!(b, 0x20..=0x7E) && b != b'%' {
            out.push(b as char);
        } else {
            use std::fmt::Write;
            let _ = write!(&mut out, "%{b:02X}");
        }
    }
    out
}

impl Body for ZenohResponseBody {
    type Data = Bytes;
    type Error = Status;

    fn poll_frame(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
    ) -> Poll<Option<Result<Frame<Self::Data>, Self::Error>>> {
        if self.done {
            return Poll::Ready(None);
        }
        match self.rx.poll_recv(cx) {
            Poll::Pending => Poll::Pending,
            Poll::Ready(Some(BodyEvent::Message(raw))) => {
                Poll::Ready(Some(Ok(Frame::data(encode_grpc_frame(&raw)))))
            }
            Poll::Ready(Some(BodyEvent::End(status))) => {
                self.done = true;
                Poll::Ready(Some(Ok(Frame::trailers(trailers_for_status(&status)))))
            }
            Poll::Ready(None) => {
                self.done = true;
                Poll::Ready(Some(Ok(Frame::trailers(trailers_for_status(
                    &Status::unavailable("zenoh response stream terminated unexpectedly"),
                )))))
            }
        }
    }

    fn is_end_stream(&self) -> bool {
        self.done
    }
}

/// Build an `http::Response<tonic::body::Body>` with standard `application/grpc` headers.
pub fn grpc_ok_response(body: tonic::body::Body) -> http::Response<tonic::body::Body> {
    http::Response::builder()
        .status(http::StatusCode::OK)
        .header(http::header::CONTENT_TYPE, "application/grpc")
        .body(body)
        .expect("valid gRPC HTTP response")
}

/// Build an immediate single-message unary `http::Response<tonic::body::Body>`.
pub fn grpc_unary_response(raw_proto: Vec<u8>) -> http::Response<tonic::body::Body> {
    let (tx, rx) = mpsc::channel(2);
    let _ = tx.try_send(BodyEvent::Message(raw_proto));
    let _ = tx.try_send(BodyEvent::End(Status::ok("")));
    grpc_ok_response(ZenohResponseBody::new(rx, None).into_tonic_body())
}

/// Build an immediate error `http::Response<tonic::body::Body>` carrying gRPC status in trailers.
pub fn grpc_error_response(status: Status) -> http::Response<tonic::body::Body> {
    let (tx, rx) = mpsc::channel(1);
    let _ = tx.try_send(BodyEvent::End(status));
    grpc_ok_response(ZenohResponseBody::new(rx, None).into_tonic_body())
}
