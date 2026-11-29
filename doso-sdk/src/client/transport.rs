use std::future::Future;
use std::pin::Pin;
use std::task::{Context, Poll};
use std::time::Duration;

use doso_zenoh::{ZenohChannel, ZenohEndpoint};
use tonic::transport::{Certificate, Channel, ClientTlsConfig, Endpoint};
use tower_service::Service;

use crate::{Error, ErrorKind, Result};

pub(crate) type TransportError = Box<dyn std::error::Error + Send + Sync + 'static>;

/// Dual-stack client transport supporting both native pure-Rust Zenoh (`zenoh://...`)
/// and legacy gRPC (`http://` / `https://`) with zero changes to public SDK methods.
#[derive(Clone, Debug)]
pub(crate) enum ClientTransport {
    Grpc(Channel),
    Zenoh(ZenohChannel),
}

impl ClientTransport {
    pub(crate) fn is_zenoh(&self) -> bool {
        matches!(self, Self::Zenoh(_))
    }

    pub(crate) fn zenoh_session(&self) -> Option<&doso_zenoh::zenoh::Session> {
        match self {
            Self::Zenoh(ch) => Some(ch.session()),
            Self::Grpc(_) => None,
        }
    }

    pub(crate) fn zenoh_prefix(&self) -> Option<&str> {
        match self {
            Self::Zenoh(ch) => Some(ch.prefix()),
            Self::Grpc(_) => None,
        }
    }
}

impl Service<http::Request<tonic::body::Body>> for ClientTransport {
    type Response = http::Response<tonic::body::Body>;
    type Error = TransportError;
    type Future =
        Pin<Box<dyn Future<Output = std::result::Result<Self::Response, Self::Error>> + Send>>;

    fn poll_ready(&mut self, cx: &mut Context<'_>) -> Poll<std::result::Result<(), Self::Error>> {
        match self {
            Self::Grpc(ch) => ch.poll_ready(cx).map_err(|e| Box::new(e) as TransportError),
            Self::Zenoh(ch) => ch.poll_ready(cx).map_err(|e| Box::new(e) as TransportError),
        }
    }

    fn call(&mut self, req: http::Request<tonic::body::Body>) -> Self::Future {
        match self {
            Self::Grpc(ch) => {
                let fut = ch.call(req);
                Box::pin(async move { fut.await.map_err(|e| Box::new(e) as TransportError) })
            }
            Self::Zenoh(ch) => {
                let fut = ch.call(req);
                Box::pin(async move { fut.await.map_err(|e| Box::new(e) as TransportError) })
            }
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) enum EndpointSpec {
    Grpc(Box<Endpoint>),
    Zenoh(ZenohEndpoint),
}

impl EndpointSpec {
    pub(crate) fn raw_uses_tls(raw: &str) -> bool {
        let s = raw.trim();
        if s.starts_with("https://")
            || s.starts_with("zenoh+tls://")
            || s.starts_with("zenoh+quic://")
        {
            return true;
        }
        if s.starts_with("tls/") || s.starts_with("quic/") {
            let mut entries = s.split(',').map(str::trim).filter(|e| !e.is_empty());
            let mut saw_any = false;
            for entry in entries.by_ref() {
                saw_any = true;
                if !(entry.starts_with("tls/") || entry.starts_with("quic/")) {
                    return false;
                }
            }
            return saw_any;
        }
        false
    }

    pub(crate) fn matches_target(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Zenoh(a), Self::Zenoh(b)) => a == b,
            (Self::Grpc(a), Self::Grpc(b)) => a.uri() == b.uri(),
            _ => false,
        }
    }

    pub(crate) fn parse(
        raw: &str,
        timeout: Duration,
        tls_ca_certificate: Option<&[u8]>,
        zenoh_prefix: Option<&str>,
    ) -> Result<Self> {
        if ZenohEndpoint::is_zenoh_uri(raw) {
            let mut ep = ZenohEndpoint::parse(raw, zenoh_prefix)
                .map_err(|e| Error::invalid(e.to_string()))?;
            if let Some(cert) = tls_ca_certificate {
                if cert.is_empty() {
                    return Err(Error::invalid("TLS CA certificate must not be empty"));
                }
                let all_tls = !ep.connect.is_empty()
                    && ep
                        .connect
                        .iter()
                        .all(|c| c.starts_with("tls/") || c.starts_with("quic/"));
                if !all_tls {
                    return Err(Error::invalid(
                        "TLS CA certificate requires every endpoint to use https, zenoh+tls, or zenoh+quic",
                    ));
                }
                if ep.connect.iter().any(|c| locator_disables_tls_verify(c)) {
                    return Err(Error::invalid(
                        "TLS locator must not disable verify_name_on_connect when a CA certificate is set",
                    ));
                }
                ep.tls_ca_pem = Some(cert.to_vec());
            }
            return Ok(Self::Zenoh(ep));
        }

        if tls_ca_certificate.is_some() && !raw.starts_with("https://") {
            return Err(Error::invalid(
                "TLS CA certificate requires an https endpoint",
            ));
        }
        let mut endpoint = Endpoint::from_shared(raw.to_owned())
            .map_err(|e| Error::invalid(e.to_string()))?
            .connect_timeout(timeout)
            .tcp_nodelay(true);
        if raw.starts_with("https://") {
            let mut tls = ClientTlsConfig::new().with_native_roots();
            if let Some(certificate) = tls_ca_certificate {
                if certificate.is_empty() {
                    return Err(Error::invalid("TLS CA certificate must not be empty"));
                }
                tls = tls.ca_certificate(Certificate::from_pem(certificate));
            }
            endpoint = endpoint
                .tls_config(tls)
                .map_err(|e| Error::invalid(e.to_string()))?;
        } else if !raw.starts_with("http://") {
            return Err(Error::invalid(
                "endpoint must use zenoh://, http://, or https://",
            ));
        }
        Ok(Self::Grpc(Box::new(endpoint)))
    }

    pub(crate) async fn connect(&self, timeout: Duration) -> Result<ClientTransport> {
        match self {
            Self::Grpc(ep) => {
                let ch = ep
                    .connect()
                    .await
                    .map_err(|e| Error::new(ErrorKind::Transport, e.to_string()))?;
                Ok(ClientTransport::Grpc(ch))
            }
            Self::Zenoh(ep) => {
                let ch = ZenohChannel::connect(ep, timeout)
                    .await
                    .map_err(|e| Error::new(ErrorKind::Transport, e.to_string()))?;
                Ok(ClientTransport::Zenoh(ch))
            }
        }
    }
}

fn locator_disables_tls_verify(locator: &str) -> bool {
    let Some((_, cfg)) = locator.split_once('#') else {
        return false;
    };
    cfg.split([';', '&']).any(|kv| {
        let Some((k, v)) = kv.split_once('=') else {
            return false;
        };
        k.trim().eq_ignore_ascii_case("verify_name_on_connect")
            && v.trim().eq_ignore_ascii_case("false")
    })
}
