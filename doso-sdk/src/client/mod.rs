mod transport;

use crate::{
    common::text, new_request_id, rpc, CommandReceipt, Error, Localization, Maps, Motion,
    Navigation, Observations, Result, System, SystemInfo, Tasks, Voice,
};
use std::time::Duration;
use tonic::{metadata::MetadataValue, Request, Response};
use transport::{ClientTransport, EndpointSpec};

const PROTOCOL_VERSION: u32 = 2;

/// Connection settings for a DOSO robot via [`RobotClient`].
#[derive(Debug, Clone)]
pub struct RobotConfig {
    pub endpoint: String,
    pub client_id: String,
    pub api_key: Option<String>,
    pub timeout: Duration,
    /// Additional PEM CA certificate for `https://`, `zenoh+tls://`, or `zenoh+quic://` endpoints.
    pub tls_ca_certificate: Option<Vec<u8>>,
    /// Optional Zenoh keyspace prefix override (default `doso/default`, or parsed from `zenoh://host:port/<ns>`).
    pub zenoh_prefix: Option<String>,
}

/// Backwards-compatible alias for [`RobotConfig`].
pub type Config = RobotConfig;

impl RobotConfig {
    pub fn new(endpoint: impl Into<String>) -> Self {
        Self {
            endpoint: endpoint.into(),
            client_id: "doso-sdk".into(),
            api_key: None,
            timeout: Duration::from_secs(10),
            tls_ca_certificate: None,
            zenoh_prefix: None,
        }
    }

    /// Build a Zenoh transport configuration (e.g. `zenoh://192.168.66.190:7447` or `zenoh://peer`).
    pub fn zenoh(endpoint: impl Into<String>) -> Self {
        Self::new(endpoint)
    }

    /// Override the Zenoh keyspace prefix (default `doso/default`).
    pub fn with_zenoh_prefix(mut self, prefix: impl Into<String>) -> Self {
        self.zenoh_prefix = Some(prefix.into());
        self
    }
}

/// Unified customer client representing a complete DOSO robot.
///
/// Supports both native pure-Rust Zenoh (`zenoh://...`, `zenoh+quic://...`, `zenoh+udp://...`,
/// `zenoh+tls://...`, `zenoh://peer`) and legacy gRPC (`http://`, `https://`).
/// All high-level domains and optional low-level RL streams share configuration,
/// authentication metadata, and lifecycle guarantees through this handle.
pub struct RobotClient {
    pub(crate) channel: ClientTransport,
    pub(crate) info: SystemInfo,
    endpoint: EndpointSpec,
    client_id: String,
    api_key: Option<MetadataValue<tonic::metadata::Ascii>>,
    pub(crate) timeout: Duration,
    tls_ca_certificate: Option<Vec<u8>>,
    zenoh_prefix: Option<String>,
}

/// Backwards-compatible alias for [`RobotClient`].
pub type DosoClient = RobotClient;

impl RobotClient {
    /// Connect and complete a read-only protocol handshake.
    pub async fn connect(endpoint: impl Into<String>) -> Result<Self> {
        Self::with_config(RobotConfig::new(endpoint)).await
    }

    pub async fn with_config(config: RobotConfig) -> Result<Self> {
        text(&config.client_id, "client_id")?;
        if config.timeout.is_zero() {
            return Err(Error::invalid("timeout must be positive"));
        }
        let endpoint = EndpointSpec::parse(
            &config.endpoint,
            config.timeout,
            config.tls_ca_certificate.as_deref(),
            config.zenoh_prefix.as_deref(),
        )?;
        let api_key = config
            .api_key
            .map(|key| {
                let mut value = MetadataValue::try_from(key)
                    .map_err(|_| Error::invalid("invalid API key metadata"))?;
                value.set_sensitive(true);
                Ok(value)
            })
            .transpose()?;
        let channel = endpoint.connect(config.timeout).await?;
        let mut client = Self {
            channel,
            info: SystemInfo::default(),
            endpoint,
            client_id: config.client_id,
            api_key,
            timeout: config.timeout,
            tls_ca_certificate: config.tls_ca_certificate,
            zenoh_prefix: config.zenoh_prefix,
        };
        client.info = client.handshake(client.channel.clone()).await?;
        Ok(client)
    }

    /// Returns `true` when this client is communicating over the native pure-Rust Zenoh transport.
    pub fn is_zenoh(&self) -> bool {
        self.channel.is_zenoh()
    }

    /// Active Zenoh keyspace prefix when using Zenoh transport (e.g. `doso/default`).
    pub fn zenoh_prefix(&self) -> Option<&str> {
        self.channel.zenoh_prefix()
    }

    /// Underlying Zenoh [`doso_zenoh::zenoh::Session`] when connected via Zenoh.
    pub fn zenoh_session(&self) -> Option<&doso_zenoh::zenoh::Session> {
        self.channel.zenoh_session()
    }

    /// Open a new transport and refresh identity after a successful read-only handshake.
    /// Existing streams are not restored, commands are not replayed, and control is not reclaimed.
    /// On failure, the previous channel and last successful identity snapshot are retained.
    pub async fn reconnect(&mut self) -> Result<()> {
        let channel = self.endpoint.connect(self.timeout).await?;
        let info = self.handshake(channel.clone()).await?;
        if self.info.robot_id.is_some() && self.info.robot_id != info.robot_id {
            return Err(Error::protocol("robot identity changed during reconnect"));
        }
        self.channel = channel;
        self.info = info;
        Ok(())
    }

    async fn handshake(&self, channel: ClientTransport) -> Result<SystemInfo> {
        let reply = Self::read(
            rpc::system_client::SystemClient::new(channel)
                .handshake(self.request(rpc::Handshake {
                    protocol_version: PROTOCOL_VERSION,
                    client_id: self.client_id.clone(),
                    sdk_version: env!("CARGO_PKG_VERSION").into(),
                }))
                .await,
        )?;
        if reply.protocol_version != PROTOCOL_VERSION {
            return Err(Error::protocol(format!(
                "unsupported server protocol version: {}",
                reply.protocol_version
            )));
        }
        reply
            .info
            .ok_or_else(|| Error::protocol("handshake response is missing system info"))
    }

    /// Resolve the transport channel for low-level 50-200 Hz external joint control.
    /// When handshake advertised `SystemInfo.low_level_endpoint`, open a direct channel
    /// to that zero-GIL Rust endpoint; otherwise reuse the main gateway channel.
    pub(crate) async fn low_level_channel(&self) -> Result<ClientTransport> {
        let Some(raw) = self
            .info
            .low_level_endpoint
            .as_deref()
            .map(str::trim)
            .filter(|value| !value.is_empty())
        else {
            return Ok(self.channel.clone());
        };
        let tls_ca = if EndpointSpec::raw_uses_tls(raw) {
            self.tls_ca_certificate.as_deref()
        } else {
            None
        };
        let prefix_override = if self.zenoh_prefix.is_some() {
            self.zenoh_prefix.as_deref()
        } else if doso_zenoh::ZenohEndpoint::is_zenoh_uri(raw)
            && !doso_zenoh::ZenohEndpoint::has_explicit_prefix(raw)
        {
            self.channel.zenoh_prefix()
        } else {
            None
        };
        let endpoint = EndpointSpec::parse(raw, self.timeout, tls_ca, prefix_override)?;
        if self.endpoint.matches_target(&endpoint) {
            return Ok(self.channel.clone());
        }
        endpoint.connect(self.timeout).await
    }

    pub fn system(&self) -> System<'_> {
        System(self)
    }
    pub fn motion(&self) -> Motion<'_> {
        Motion(self)
    }
    /// Alias of [`RobotClient::motion`] for sport-level posture, locomotion, and control claims.
    pub fn sport(&self) -> Motion<'_> {
        Motion(self)
    }
    /// Open the gated 50-200 Hz 16-axis MIT low-level controller session for custom RL policies.
    pub async fn low_level(&self, request_id: Option<&str>) -> Result<crate::ExternalControl<'_>> {
        self.motion().external_control(request_id).await
    }
    pub fn localization(&self) -> Localization<'_> {
        Localization(self)
    }
    pub fn maps(&self) -> Maps<'_> {
        Maps(self)
    }
    pub fn navigation(&self) -> Navigation<'_> {
        Navigation(self)
    }
    pub fn observations(&self) -> Observations<'_> {
        Observations(self)
    }
    pub fn tasks(&self) -> Tasks<'_> {
        Tasks(self)
    }
    /// Unified voice runtime & dialogue management (`doso.v1.Voice`, proxied to AskMe).
    pub fn voice(&self) -> Voice<'_> {
        Voice(self)
    }

    pub(crate) fn request<T>(&self, body: T) -> Request<T> {
        self.request_timeout(body, self.timeout)
    }
    pub(crate) fn request_timeout<T>(&self, body: T, timeout: Duration) -> Request<T> {
        let mut request = self.stream_request(body);
        request.set_timeout(timeout);
        request
    }
    pub(crate) fn stream_request<T>(&self, body: T) -> Request<T> {
        let mut request = Request::new(body);
        if let Some(key) = &self.api_key {
            request.metadata_mut().insert("x-api-key", key.clone());
        }
        request
    }
    pub(crate) fn command(&self, request_id: Option<&str>) -> Result<rpc::Command> {
        let request_id = match request_id {
            Some(id) => {
                text(id, "request_id")?;
                id.to_owned()
            }
            None => new_request_id()?,
        };
        Ok(rpc::Command {
            request_id,
            client_id: self.client_id.clone(),
        })
    }
    pub(crate) fn receipt(
        result: std::result::Result<Response<CommandReceipt>, tonic::Status>,
        request_id: &str,
    ) -> Result<CommandReceipt> {
        let receipt = result
            .map_err(|e| Error::rpc(e, Some(request_id)))?
            .into_inner();
        if receipt.request_id != request_id {
            return Err(Error::protocol("receipt request_id mismatch").request(request_id));
        }
        if receipt.ok && receipt.accepted == Some(false) {
            return Err(
                Error::protocol("receipt success contradicts rejected admission")
                    .request(request_id),
            );
        }
        Ok(receipt)
    }
    pub(crate) fn read<T>(result: std::result::Result<Response<T>, tonic::Status>) -> Result<T> {
        result
            .map(Response::into_inner)
            .map_err(|e| Error::rpc(e, None))
    }
}
