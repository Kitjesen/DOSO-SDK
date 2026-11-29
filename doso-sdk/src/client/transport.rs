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
                let uses_tls = ep
                    .connect
                    .iter()
                    .any(|c| c.starts_with("tls/") || c.starts_with("quic/"));
                if !uses_tls {
                    return Err(Error::invalid(
                        "TLS CA certificate requires an https, zenoh+tls, or zenoh+quic endpoint",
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
