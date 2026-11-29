use super::*;
use std::collections::HashSet;

#[derive(Clone, Default)]
struct MockVoice;

#[tonic::async_trait]
impl rpc::voice_server::Voice for MockVoice {
    async fn status(
        &self,
        request: Request<rpc::Empty>,
    ) -> Result<Response<rpc::VoiceSystemStatus>, Status> {
        assert_eq!(
            request.metadata().get("x-api-key").unwrap(),
            "test-only-key"
        );
        Ok(Response::new(rpc::VoiceSystemStatus {
            status: "ready".into(),
            service: "askme".into(),
            active_profile: "default".into(),
            ..Default::default()
        }))
    }

    async fn list_profiles(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::VoiceProfileList>, Status> {
        Ok(Response::new(rpc::VoiceProfileList::default()))
    }

    async fn switch_profile(
        &self,
        req: Request<rpc::VoiceSwitchProfileRequest>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Ok(Response::new(rpc::Receipt {
            ok: true,
            accepted: Some(true),
            request_id: req.into_inner().command.unwrap().request_id,
            ..Default::default()
        }))
    }

    async fn speak(
        &self,
        _: Request<rpc::VoiceSpeakRequest>,
    ) -> Result<Response<rpc::VoicePlayback>, Status> {
        Ok(Response::new(rpc::VoicePlayback {
            playback_id: "pb-1".into(),
            state: "playing".into(),
            ..Default::default()
        }))
    }

    async fn playback_status(
        &self,
        _: Request<rpc::VoicePlaybackQuery>,
    ) -> Result<Response<rpc::VoicePlayback>, Status> {
        Ok(Response::new(rpc::VoicePlayback::default()))
    }

    async fn cancel_playback(
        &self,
        _: Request<rpc::VoicePlaybackCancelRequest>,
    ) -> Result<Response<rpc::VoicePlayback>, Status> {
        Ok(Response::new(rpc::VoicePlayback::default()))
    }

    async fn switch_component(
        &self,
        req: Request<rpc::VoiceSwitchComponentRequest>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Ok(Response::new(rpc::Receipt {
            ok: true,
            accepted: Some(true),
            request_id: req.into_inner().command.unwrap().request_id,
            ..Default::default()
        }))
    }

    async fn update_prompt(
        &self,
        req: Request<rpc::VoiceUpdatePromptRequest>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Ok(Response::new(rpc::Receipt {
            ok: true,
            accepted: Some(true),
            request_id: req.into_inner().command.unwrap().request_id,
            ..Default::default()
        }))
    }

    async fn chat(
        &self,
        req: Request<rpc::VoiceChatRequest>,
    ) -> Result<Response<rpc::VoiceChatReply>, Status> {
        let text = req.into_inner().text;
        Ok(Response::new(rpc::VoiceChatReply {
            reply_text: format!("zenoh-echo:{text}"),
            thread_id: "thread-z".into(),
            ..Default::default()
        }))
    }
}

fn free_loopback_port() -> u16 {
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    listener.local_addr().unwrap().port()
}

struct ZenohFixture {
    endpoint: String,
    client: DosoClient,
    service: Service,
    server: doso_zenoh::ZenohServerHandle,
    shutdown: Option<oneshot::Sender<()>>,
}

impl ZenohFixture {
    async fn new(namespace: Option<&str>, broadcast: HashSet<&'static str>) -> Self {
        let port = free_loopback_port();
        let prefix = match namespace {
            Some(ns) => format!("doso/{ns}"),
            None => doso_zenoh::DEFAULT_PREFIX.to_owned(),
        };
        let service = Service::default();
        let mut builder = tonic::service::Routes::builder();
        builder
            .add_service(rpc::system_server::SystemServer::new(service.clone()))
            .add_service(rpc::localization_server::LocalizationServer::new(
                service.clone(),
            ))
            .add_service(rpc::navigation_server::NavigationServer::new(
                service.clone(),
            ))
            .add_service(rpc::motion_server::MotionServer::new(service.clone()))
            .add_service(rpc::observations_server::ObservationsServer::new(
                service.clone(),
            ))
            .add_service(rpc::maps_server::MapsServer::new(service.clone()))
            .add_service(rpc::tasks_server::TasksServer::new(service.clone()))
            .add_service(rpc::voice_server::VoiceServer::new(MockVoice));
        let (send, recv) = oneshot::channel();
        let server = doso_zenoh::spawn_zenoh_server(
            doso_zenoh::ZenohServerConfig {
                listen: vec![format!("tcp/127.0.0.1:{port}")],
                prefix,
                scouting_multicast: false,
                shm_enabled: true,
                api_key: Some("test-only-key".into()),
            },
            builder.routes(),
            broadcast,
            recv,
        )
        .await
        .unwrap();

        let endpoint = match namespace {
            Some(ns) => format!("zenoh://127.0.0.1:{port}/{ns}"),
            None => format!("zenoh://127.0.0.1:{port}"),
        };
        let mut config = Config::zenoh(&endpoint);
        config.api_key = Some("test-only-key".into());
        config.timeout = Duration::from_secs(5);
        let client = DosoClient::with_config(config).await.unwrap();
        Self {
            endpoint,
            client,
            service,
            server,
            shutdown: Some(send),
        }
    }

    fn mode(&self, value: u8) {
        self.service.mode.store(value, Ordering::Relaxed);
    }
}

impl Drop for ZenohFixture {
    fn drop(&mut self) {
        if let Some(send) = self.shutdown.take() {
            let _ = send.send(());
        }
    }
}

#[tokio::test]
async fn zenoh_full_8_domains_unary_and_error_detail_parity() {
    let fixture = ZenohFixture::new(None, HashSet::new()).await;
    assert!(fixture.client.is_zenoh());
    assert_eq!(fixture.client.zenoh_prefix(), Some("doso/default"));

    // 1. System
    assert_eq!(fixture.client.system().ping().await.unwrap().status, "ok");
    assert_eq!(
        fixture.client.system().info().firmware_version.as_deref(),
        Some("test-firmware")
    );
    assert_eq!(
        fixture.client.system().robot_status().await.unwrap().mode,
        "manual"
    );
    assert!(!fixture
        .client
        .system()
        .faults()
        .await
        .unwrap()
        .faults
        .is_empty());

    // 2. Motion (including SpeedMode & BodyHeight)
    assert_eq!(
        fixture
            .client
            .motion()
            .stand_up(Some("z-stand"))
            .await
            .unwrap()
            .stage,
        "posture_requested"
    );
    assert_eq!(
        fixture
            .client
            .motion()
            .damp(Some("z-damp"))
            .await
            .unwrap()
            .stage,
        "damping_requested"
    );
    assert_eq!(
        fixture.client.motion().speed_mode().await.unwrap(),
        rpc::SpeedMode::Normal
    );
    assert_eq!(
        fixture
            .client
            .motion()
            .set_speed_mode(rpc::SpeedMode::High, Some("z-speed"))
            .await
            .unwrap(),
        rpc::SpeedMode::High
    );
    let bh = fixture.client.motion().body_height_status().await.unwrap();
    assert!(bh.supported);
    let bh2 = fixture
        .client
        .motion()
        .set_body_height(0.32, Some("z-bh"))
        .await
        .unwrap();
    assert!((bh2.target_height_m - 0.32).abs() < 1e-6);
    assert_eq!(
        fixture
            .client
            .motion()
            .list_gestures()
            .await
            .unwrap()
            .gestures[0]
            .name,
        "bow"
    );
    assert_eq!(
        fixture
            .client
            .motion()
            .play_gesture("bow", Some("z-bow"))
            .await
            .unwrap()
            .stage,
        "gesture:bow"
    );
    assert_eq!(
        fixture.client.motion().profile().await.unwrap().current,
        "walk"
    );
    assert_eq!(
        fixture
            .client
            .motion()
            .switch_profile("stairs_up", Some("z-prof"))
            .await
            .unwrap()
            .stage,
        "profile_switch_acknowledged"
    );

    // 3. Observations
    assert_eq!(
        fixture
            .client
            .observations()
            .motors()
            .await
            .unwrap()
            .motors
            .len(),
        2
    );
    assert_eq!(
        fixture
            .client
            .observations()
            .motor_voltages()
            .await
            .unwrap()
            .volts[0],
        48.25
    );

    // 4. Localization
    assert_eq!(
        fixture.client.localization().pose().await.unwrap().frame_id,
        "map"
    );
    assert_eq!(
        fixture
            .client
            .localization()
            .location()
            .await
            .unwrap()
            .state,
        rpc::GeographicState::Ready as i32
    );
    assert!(
        fixture
            .client
            .localization()
            .relocalize("map-1", Some(pose()), Some("z-reloc"))
            .await
            .unwrap()
            .ok
    );

    // 5. Navigation
    assert_eq!(
        fixture.client.navigation().route().await.unwrap().frame_id,
        "map"
    );
    assert!(
        fixture
            .client
            .navigation()
            .preview_plan(pose(), Some(0.25))
            .await
            .unwrap()
            .feasible
    );
    assert!(
        fixture
            .client
            .navigation()
            .go_to(pose(), Some("z-go"))
            .await
            .unwrap()
            .ok
    );

    // 6. Tasks
    assert_eq!(
        fixture
            .client
            .tasks()
            .get_run_state("run-1")
            .await
            .unwrap()
            .unwrap()
            .run_id,
        "run-1"
    );
    assert_eq!(
        fixture
            .client
            .tasks()
            .cancel_run("run-1", Some("z-cancel"))
            .await
            .unwrap()
            .run_id
            .as_deref(),
        Some("run-1")
    );

    // 7. Voice
    assert_eq!(
        fixture.client.voice().status().await.unwrap().status,
        "ready"
    );
    assert_eq!(
        fixture
            .client
            .voice()
            .chat("hello", None, false, Some("z-chat"))
            .await
            .unwrap()
            .reply_text,
        "zenoh-echo:hello"
    );

    // 8. Structured `doso-error-bin` error detail parity over Zenoh
    fixture.mode(6);
    let err = fixture
        .client
        .motion()
        .stand_up(Some("z-err-detail"))
        .await
        .unwrap_err();
    assert_eq!(err.code(), Code::FailedPrecondition);
    assert_eq!(err.reason_code(), Some("safety_stop"));
    assert!(err.details().is_some());
}

#[tokio::test]
async fn zenoh_maps_point_cloud_multi_reply_stream() {
    let fixture = ZenohFixture::new(None, HashSet::new()).await;
    let mut stream = fixture
        .client
        .maps()
        .point_cloud("warehouse")
        .await
        .unwrap();
    let Some(rpc::map_content::Value::Info(info)) = stream.message().await.unwrap().unwrap().value
    else {
        panic!("first map message must contain metadata");
    };
    assert_eq!(info.map_id, "warehouse");
    assert_eq!(info.content_epoch, Some(7));
    let mut received = 0u64;
    for index in 0..5u8 {
        let Some(rpc::map_content::Value::Chunk(bytes)) =
            stream.message().await.unwrap().unwrap().value
        else {
            panic!("subsequent map messages must contain bytes");
        };
        assert_eq!(bytes.len(), 1024 * 1024);
        assert!(bytes.iter().all(|b| *b == index));
        received += bytes.len() as u64;
    }
    assert_eq!(received, info.size_bytes);
    assert!(stream.message().await.unwrap().is_none());
}

#[tokio::test]
async fn zenoh_server_streams_and_direct_200hz_broadcast_raw_protobuf() {
    let mut broadcast = HashSet::new();
    broadcast.insert("obs/imu");
    broadcast.insert("obs/joints");
    let fixture = ZenohFixture::new(Some("thunder-04"), broadcast).await;
    assert_eq!(fixture.client.zenoh_prefix(), Some("doso/thunder-04"));

    // Per-session server streams (non-broadcast) work seamlessly
    let mut path_stream = fixture.client.navigation().watch_path().await.unwrap();
    assert_eq!(
        path_stream.message().await.unwrap().unwrap().frame_id,
        "map"
    );
    assert!(path_stream
        .message()
        .await
        .unwrap()
        .unwrap()
        .points
        .is_empty());

    let mut pose_stream = fixture.client.localization().watch_pose().await.unwrap();
    assert_eq!(
        pose_stream
            .message()
            .await
            .unwrap()
            .unwrap()
            .pose
            .unwrap()
            .z,
        3.0
    );
    assert_eq!(
        pose_stream.message().await.unwrap_err().code(),
        Code::Unavailable
    );

    // Direct 200Hz broadcast topic: publish raw Protobuf ImuSample onto `doso/thunder-04/obs/imu`
    let telemetry_pub = doso_zenoh::ZenohTelemetryPublisher::declare(
        &fixture.server.session,
        &fixture.server.prefix,
    )
    .await
    .unwrap();

    // Open both an SDK `watch_imu()` stream AND a raw external Zenoh subscriber on the canonical key
    let mut imu_stream = fixture.client.observations().watch_imu().await.unwrap();
    let raw_sub = fixture
        .client
        .zenoh_session()
        .unwrap()
        .declare_subscriber("doso/thunder-04/obs/imu")
        .await
        .unwrap();

    // Allow subscriber routing propagation on the direct broadcast topic
    tokio::time::sleep(Duration::from_millis(50)).await;

    let sample = rpc::ImuSample {
        angular_velocity_rad_s: Some(rpc::Vector3 {
            x: 0.25,
            y: -0.5,
            z: 1.75,
        }),
        linear_acceleration_m_s2: Some(rpc::Vector3 {
            x: 0.0,
            y: 0.0,
            z: 9.81,
        }),
        orientation_world_to_body: Some(rpc::Quaternion {
            w: 1.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }),
        source_elapsed: None,
    };
    telemetry_pub.publish_imu(&sample).await.unwrap();

    let sdk_imu = tokio::time::timeout(Duration::from_secs(2), imu_stream.message())
        .await
        .expect("SDK watch_imu timed out")
        .unwrap()
        .unwrap();
    assert!((sdk_imu.linear_acceleration_m_s2.unwrap().z - 9.81).abs() < 1e-6);

    let raw_sample = tokio::time::timeout(Duration::from_secs(2), raw_sub.recv_async())
        .await
        .expect("raw zenoh subscriber timed out")
        .unwrap();
    raw_sub.undeclare().await.unwrap();
    let decoded = rpc::ImuSample::decode(raw_sample.payload().to_bytes().as_ref())
        .expect("payload on canonical Zenoh key must be pure unframed Protobuf");
    assert!((decoded.angular_velocity_rad_s.unwrap().z - 1.75).abs() < 1e-6);

    // Wrong API key on direct broadcast topic is rejected cleanly
    let mut bad_cfg = Config::zenoh(&fixture.endpoint);
    bad_cfg.api_key = Some("wrong-key".into());
    bad_cfg.timeout = Duration::from_secs(2);
    assert!(DosoClient::with_config(bad_cfg).await.is_err());
}

#[tokio::test]
async fn zenoh_bidi_teleop_and_external_control_realtime() {
    let fixture = ZenohFixture::new(None, HashSet::new()).await;

    // 1. Teleop bidi stream (claim, velocity, hold, release)
    let mut teleop = fixture
        .client
        .motion()
        .claim_control(Some("z-claim"))
        .await
        .unwrap();
    let reply = teleop
        .send_velocity(
            rpc::TeleopVelocity {
                vx_m_s: 0.8,
                vy_m_s: 0.1,
                yaw_rad_s: -0.2,
                deadman: true,
                manual_mode: false,
            },
            Some("z-vel-1"),
        )
        .await
        .unwrap();
    assert!(reply.accepted);
    assert!(reply.ingress_accepted);
    assert!(teleop.hold(Some("z-hold")).await.unwrap().accepted);
    assert!(
        teleop
            .release_control(Some("z-rel"))
            .await
            .unwrap()
            .accepted
    );

    // 2. ExternalControl 50-200Hz MIT bidi stream
    let mut ll = fixture.client.low_level(Some("z-ll-enter")).await.unwrap();
    let mut cmds = vec![rpc::JointCommand::leg_pd(0.1, 10.0, 1.0); 12];
    cmds.extend(std::iter::repeat_n(
        rpc::JointCommand::wheel_vel(2.0, 1.5),
        4,
    ));
    ll.publish_joints(cmds, Some("z-ll-frame")).unwrap();
    for _ in 0..100 {
        if ll.state().unwrap().unwrap().last_sequence == 2 {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(ll.state().unwrap().unwrap().last_sequence, 2);
    assert!(ll.close(Some("z-ll-close")).await.unwrap().accepted);
}

#[tokio::test]
async fn zenoh_reconnect_namespace_and_tls_validation() {
    let mut fixture = ZenohFixture::new(Some("dog7"), HashSet::new()).await;
    assert_eq!(fixture.client.zenoh_prefix(), Some("doso/dog7"));
    fixture.mode(120);
    fixture.client.reconnect().await.unwrap();
    assert_eq!(
        fixture.client.system().info().firmware_version.as_deref(),
        Some("updated-firmware")
    );
    assert_eq!(fixture.client.system().ping().await.unwrap().status, "ok");

    // TLS CA validation on Zenoh endpoints
    let mut bad_plain = Config::zenoh("zenoh://127.0.0.1:7447");
    bad_plain.tls_ca_certificate = Some(b"---CERT---".to_vec());
    assert_eq!(
        DosoClient::with_config(bad_plain).await.err().unwrap().kind,
        ErrorKind::InvalidInput
    );

    let mut bad_empty = Config::zenoh("zenoh+tls://127.0.0.1:7447");
    bad_empty.tls_ca_certificate = Some(Vec::new());
    assert_eq!(
        DosoClient::with_config(bad_empty).await.err().unwrap().kind,
        ErrorKind::InvalidInput
    );
}
