use std::collections::HashSet;
use std::time::Duration;

use anyhow::Result;
use clap::{ArgAction, Parser};
use tokio::net::TcpListener;

use brainstem_dds_bridge::{
    spawn_base_gateway_on_listener, spawn_zenoh_base_gateway, AskMeVoiceConfig, BaseGatewayConfig,
    BaseGatewayService,
};
#[cfg(has_cyclonedds)]
use brainstem_dds_bridge::{BridgeConfig, BridgeRuntime};
use doso_zenoh::ZenohServerConfig;

#[derive(Debug, Parser)]
#[command(name = "brainstem-dds-bridge")]
#[command(
    about = "Board-A Brainstem sidecar: CycloneDDS IPC bridge + standalone doso.v1 Base Gateway (:7447 Zenoh / :5052 gRPC)"
)]
struct Args {
    #[arg(
        long,
        env = "BRAINSTEM_ENDPOINT",
        default_value = "http://127.0.0.1:13145"
    )]
    brainstem_endpoint: String,

    #[arg(
        long,
        env = "BRAINSTEM_BASE_GATEWAY_LISTEN",
        default_value = "0.0.0.0:5052"
    )]
    gateway_listen: String,

    /// Native pure-Rust Zenoh listen endpoint(s) (comma-separated, e.g. `tcp/0.0.0.0:7447`, or `off`).
    #[arg(long, env = "DOSO_ZENOH_LISTEN", default_value = "tcp/0.0.0.0:7447")]
    zenoh_listen: String,

    /// Canonical Zenoh keyspace prefix (default `doso/default`).
    #[arg(long, env = "DOSO_ZENOH_PREFIX", default_value = "doso/default")]
    zenoh_prefix: String,

    /// Enable Zenoh LAN multicast scouting (default `false` so sibling robots never cross-mesh).
    #[arg(
        long,
        env = "DOSO_ZENOH_SCOUTING",
        action = ArgAction::Set,
        default_value_t = false
    )]
    zenoh_scouting: bool,

    /// Enable Zenoh transparent shared-memory transport for >=3 KiB local payloads (default `false`).
    #[arg(
        long,
        env = "DOSO_ZENOH_SHM",
        action = ArgAction::Set,
        default_value_t = false
    )]
    zenoh_shm: bool,

    #[arg(
        long,
        env = "BRAINSTEM_DDS_ENABLED",
        action = ArgAction::Set,
        default_value_t = cfg!(has_cyclonedds)
    )]
    enable_dds: bool,

    #[arg(long, env = "DOSO_DEVICE_ID")]
    robot_id: Option<String>,

    #[arg(long, env = "DOSO_ROBOT_MODEL", default_value = "thunder")]
    robot_model: String,

    #[arg(long, env = "DOSO_FIRMWARE_VERSION", default_value = "0.1.0")]
    firmware_version: String,

    #[arg(long, env = "DOSO_API_KEY")]
    api_key: Option<String>,

    #[arg(long, env = "LINGTU_DDS_DOMAIN", default_value_t = 0)]
    domain_id: i32,

    #[arg(long, env = "LINGTU_HOST_BOOT_ID", default_value = "*")]
    expected_host_boot_id: String,

    #[arg(
        long,
        env = "BRAINSTEM_DDS_CROSS_BOARD_CLOCK",
        action = ArgAction::Set,
        default_value_t = true
    )]
    cross_board_clock: bool,

    #[arg(
        long,
        env = "BRAINSTEM_DDS_CLIENT_ID",
        default_value = "local-grpc@bsrl1"
    )]
    client_id: String,

    #[arg(long, env = "BRAINSTEM_DDS_POLL_HZ", default_value_t = 100.0)]
    poll_hz: f64,

    #[arg(long, env = "BRAINSTEM_DDS_WATCHDOG_MS", default_value_t = 200)]
    watchdog_ms: u64,

    #[arg(
        long,
        env = "DOSO_SHM_IPC_ENABLED",
        action = ArgAction::Set,
        default_value_t = false
    )]
    shm_enabled: bool,

    #[arg(
        long,
        env = "DOSO_SHM_PROPRIO_NAME",
        default_value = "/doso_proprio_v1"
    )]
    shm_proprio_name: String,

    #[arg(long, env = "DOSO_SHM_CMD_NAME", default_value = "/doso_ext_cmd_v1")]
    shm_cmd_name: String,

    #[arg(long, env = "DOSO_SHM_POLL_HZ", default_value_t = 200.0)]
    shm_poll_hz: f64,

    /// Optional onboard AskMe HTTP endpoint (e.g. http://127.0.0.1:8765) for doso.v1.Voice.
    #[arg(long, env = "ASKME_ENDPOINT")]
    askme_endpoint: Option<String>,

    /// Operator identity header forwarded to AskMe control endpoints.
    #[arg(long, env = "ASKME_OPERATOR_ID", default_value = "supervisor-1")]
    askme_operator_id: String,

    /// Optional bearer token forwarded to AskMe if AskMe auth is enabled.
    #[arg(long, env = "ASKME_API_TOKEN")]
    askme_api_token: Option<String>,

    /// Target robot/device id sent to AskMe /api/voice/speak (defaults to robot_id or xiaosuan-1).
    #[arg(long, env = "ASKME_ROBOT_ID")]
    askme_robot_id: Option<String>,
}

fn gateway_enabled(raw: &str) -> bool {
    let trimmed = raw.trim();
    !trimmed.is_empty()
        && !trimmed.eq_ignore_ascii_case("off")
        && !trimmed.eq_ignore_ascii_case("none")
}

async fn shutdown_signal() {
    #[cfg(unix)]
    {
        use tokio::signal::unix::{signal, SignalKind};
        match signal(SignalKind::terminate()) {
            Ok(mut term) => {
                tokio::select! {
                    _ = tokio::signal::ctrl_c() => {}
                    _ = term.recv() => {}
                }
            }
            Err(_) => {
                let _ = tokio::signal::ctrl_c().await;
            }
        }
    }
    #[cfg(not(unix))]
    {
        let _ = tokio::signal::ctrl_c().await;
    }
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_max_level(tracing::Level::INFO)
        .init();

    let args = Args::parse();
    let gw_enabled = gateway_enabled(&args.gateway_listen);
    let zenoh_enabled = gateway_enabled(&args.zenoh_listen);
    if !gw_enabled && !zenoh_enabled && !args.enable_dds {
        anyhow::bail!(
            "at least one of --zenoh-listen, --gateway-listen, or --enable-dds must be active"
        );
    }

    let zenoh_listen = if zenoh_enabled {
        let parsed: Vec<String> = args
            .zenoh_listen
            .split(',')
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned)
            .collect();
        if parsed.is_empty() {
            anyhow::bail!(
                "--zenoh-listen must contain at least one non-empty Zenoh locator or 'off'"
            );
        }
        parsed
    } else {
        Vec::new()
    };

    let (gw_stop_tx, gw_stop_rx) = tokio::sync::oneshot::channel();
    let (zenoh_stop_tx, zenoh_stop_rx) = tokio::sync::oneshot::channel();
    let (dds_stop_tx, dds_stop_rx) = tokio::sync::oneshot::channel();
    tokio::spawn(async move {
        shutdown_signal().await;
        let _ = gw_stop_tx.send(());
        let _ = zenoh_stop_tx.send(());
        let _ = dds_stop_tx.send(());
    });

    let mut handles: Vec<tokio::task::JoinHandle<Result<()>>> = Vec::new();

    let shm_poll_period = Duration::from_secs_f64(1.0 / args.shm_poll_hz.clamp(20.0, 1000.0));

    // Share ONE `BaseGatewayService` across both `:7447` Zenoh and `:5052` gRPC listeners so
    // concurrent `ExternalControl` sessions never open duplicate SPSC writers on `/doso_ext_cmd_v1`.
    let shared_service = if gw_enabled || zenoh_enabled {
        let askme_voice = args
            .askme_endpoint
            .as_deref()
            .map(str::trim)
            .filter(|s| {
                !s.is_empty() && !s.eq_ignore_ascii_case("off") && !s.eq_ignore_ascii_case("none")
            })
            .map(|ep| AskMeVoiceConfig {
                endpoint: ep.to_owned(),
                operator_id: args.askme_operator_id.clone(),
                api_token: args.askme_api_token.clone(),
                robot_id: args
                    .askme_robot_id
                    .clone()
                    .or_else(|| args.robot_id.clone())
                    .unwrap_or_else(|| "xiaosuan-1".to_owned()),
                timeout: Duration::from_secs(30),
            });
        let gw_cfg = BaseGatewayConfig {
            brainstem_endpoint: args.brainstem_endpoint.clone(),
            brainstem_client_id: args.client_id.clone(),
            listen_addr: args.gateway_listen.clone(),
            robot_id: args.robot_id.clone(),
            robot_model: args.robot_model.clone(),
            firmware_version: args.firmware_version.clone(),
            api_key: args.api_key.clone(),
            low_level_endpoint_override: None,
            teleop_watchdog: Duration::from_millis(args.watchdog_ms.max(100)),
            shm_enabled: args.shm_enabled,
            shm_proprio_name: args.shm_proprio_name.clone(),
            shm_cmd_name: args.shm_cmd_name.clone(),
            shm_poll_period,
            askme_voice,
        };
        Some(BaseGatewayService::new(gw_cfg))
    } else {
        None
    };

    if zenoh_enabled {
        let service = shared_service.clone().expect("gateway service initialized");
        let zenoh_cfg = ZenohServerConfig {
            listen: zenoh_listen.clone(),
            prefix: args.zenoh_prefix.clone(),
            scouting_multicast: args.zenoh_scouting,
            shm_enabled: args.zenoh_shm,
            api_key: args.api_key.clone(),
            ..ZenohServerConfig::default()
        };
        tracing::info!(
            listen = ?zenoh_listen,
            prefix = %zenoh_cfg.prefix,
            scouting_multicast = zenoh_cfg.scouting_multicast,
            zenoh_shm = zenoh_cfg.shm_enabled,
            "starting Board-A doso.v1 native Zenoh Gateway"
        );
        let zh =
            spawn_zenoh_base_gateway(service, zenoh_cfg, HashSet::new(), zenoh_stop_rx).await?;
        handles.push(zh.task);
    }

    if gw_enabled {
        let service = shared_service.expect("gateway service initialized");
        let listener = TcpListener::bind(&args.gateway_listen).await?;
        let (addr, gw_handle) =
            spawn_base_gateway_on_listener(service, listener, gw_stop_rx).await?;
        tracing::info!(
            %addr,
            brainstem = %args.brainstem_endpoint,
            shm_enabled = args.shm_enabled,
            "starting Board-A doso.v1 legacy gRPC Base Gateway"
        );
        handles.push(gw_handle);
    }

    if args.enable_dds {
        #[cfg(not(has_cyclonedds))]
        {
            drop(dds_stop_rx);
            anyhow::bail!(
                "CycloneDDS support was not compiled in; pass --enable-dds false (or BRAINSTEM_DDS_ENABLED=false) to run standalone Board-A mode without Board B"
            );
        }

        #[cfg(has_cyclonedds)]
        {
            let bus = std::sync::Arc::new(
                brainstem_dds_bridge::dds_bus::cyclone::CycloneDdsBus::new(args.domain_id)?,
            );
            let cfg = BridgeConfig {
                brainstem_endpoint: args.brainstem_endpoint,
                client_id: args.client_id,
                expected_host_boot_id: args.expected_host_boot_id,
                cross_board_clock: args.cross_board_clock,
                command_timeout: Duration::from_millis(args.watchdog_ms),
                poll_period: Duration::from_secs_f64(1.0 / args.poll_hz.max(10.0)),
                shm_enabled: args.shm_enabled,
                shm_proprio_name: args.shm_proprio_name,
                shm_poll_period,
                ..BridgeConfig::default()
            };
            tracing::info!(
                endpoint = %cfg.brainstem_endpoint,
                domain_id = args.domain_id,
                shm_enabled = cfg.shm_enabled,
                "starting Board-A CycloneDDS bridge"
            );
            handles.push(tokio::spawn(
                BridgeRuntime::new(cfg, bus).run_until(dds_stop_rx),
            ));
        }
    } else {
        tracing::info!("CycloneDDS disabled (--enable-dds false); running standalone Board-A Base Gateway mode (no Board B required)");
    }

    for h in handles {
        h.await??;
    }
    Ok(())
}
