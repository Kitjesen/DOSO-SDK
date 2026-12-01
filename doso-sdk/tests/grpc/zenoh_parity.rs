use super::*;
use std::collections::HashSet;
use tokio::sync::mpsc;
use tokio_stream::wrappers::ReceiverStream;

#[derive(Clone, Default)]
struct MockVoice;

#[tonic::async_trait]
impl rpc::voice_server::Voice for MockVoice {
    type WatchStateStream = ReceiverStream<Result<rpc::VoiceRuntimeState, Status>>;
    type WatchEventsStream = ReceiverStream<Result<rpc::VoiceEvent, Status>>;
    type GetPlaybackAudioStream = ReceiverStream<Result<rpc::VoiceAudioChunk, Status>>;
    type ChatStreamStream = ReceiverStream<Result<rpc::VoiceChatChunk, Status>>;
    type AudioStreamStream = ReceiverStream<Result<rpc::VoiceAudioFrame, Status>>;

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
            agent_state: rpc::VoiceAgentState::Idle as i32,
            ..Default::default()
        }))
    }

    async fn watch_state(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<Self::WatchStateStream>, Status> {
        let (tx, rx) = mpsc::channel(4);
        let _ = tx.try_send(Ok(rpc::VoiceRuntimeState {
            agent_state: rpc::VoiceAgentState::Listening as i32,
            active_thread_id: "thread-z".into(),
            timestamp_ns: 123_456,
            ..Default::default()
        }));
        Ok(Response::new(ReceiverStream::new(rx)))
    }

    async fn watch_events(
        &self,
        _: Request<rpc::VoiceEventFilter>,
    ) -> Result<Response<Self::WatchEventsStream>, Status> {
        let (tx, rx) = mpsc::channel(8);
        let _ = tx.try_send(Ok(rpc::VoiceEvent {
            seq: 1,
            timestamp_ns: 1_000,
            voice_turn_id: "vt-z-1".into(),
            thread_id: "thread-z".into(),
            payload: Some(rpc::voice_event::Payload::Transcript(
                rpc::VoiceTranscriptEvent {
                    text: "你好小算".into(),
                    is_final: true,
                    confidence: 0.99,
                    language: "zh".into(),
                    provider: "sherpa".into(),
                },
            )),
        }));
        Ok(Response::new(ReceiverStream::new(rx)))
    }

    async fn get_audio_control(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::VoiceAudioControl>, Status> {
        Ok(Response::new(rpc::VoiceAudioControl {
            speaker_volume: 0.75,
            listening_mode: rpc::VoiceListeningMode::WakeWord as i32,
            sound_cues_enabled: true,
            full_duplex_active: true,
            default_speed: 1.0,
            active_profile: "default".into(),
            ..Default::default()
        }))
    }

    async fn set_audio_control(
        &self,
        req: Request<rpc::VoiceSetAudioControlRequest>,
    ) -> Result<Response<rpc::VoiceAudioControl>, Status> {
        let body = req.into_inner();
        Ok(Response::new(rpc::VoiceAudioControl {
            speaker_volume: body.speaker_volume.unwrap_or(0.75),
            speaker_muted: body.speaker_muted.unwrap_or(false),
            mic_muted: body.mic_muted.unwrap_or(false),
            listening_mode: body
                .listening_mode
                .unwrap_or(rpc::VoiceListeningMode::WakeWord as i32),
            sound_cues_enabled: body.sound_cues_enabled.unwrap_or(true),
            full_duplex_active: true,
            default_speed: body.default_speed.unwrap_or(1.0),
            default_pitch: body.default_pitch.unwrap_or(0.0),
            active_profile: "default".into(),
        }))
    }

    async fn interrupt(
        &self,
        req: Request<rpc::VoiceInterruptRequest>,
    ) -> Result<Response<rpc::VoiceInterruptReply>, Status> {
        let body = req.into_inner();
        Ok(Response::new(rpc::VoiceInterruptReply {
            accepted: true,
            stopped_playback: body.stop_playback.unwrap_or(true),
            cancelled_generation: body.cancel_generation.unwrap_or(true),
            reason: body.reason,
            interrupted_playback_id: "pb-1".into(),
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
            playback_state: rpc::VoicePlaybackState::Playing as i32,
            ..Default::default()
        }))
    }

    async fn synthesize(
        &self,
        _: Request<rpc::VoiceSpeakRequest>,
    ) -> Result<Response<rpc::VoicePlayback>, Status> {
        Ok(Response::new(rpc::VoicePlayback {
            playback_id: "syn-1".into(),
            state: "ready".into(),
            playback_state: rpc::VoicePlaybackState::Ready as i32,
            artifact_sha256: "abc123".into(),
            audio_bytes: 10,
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

    async fn get_playback_audio(
        &self,
        _: Request<rpc::VoicePlaybackQuery>,
    ) -> Result<Response<Self::GetPlaybackAudioStream>, Status> {
        let (tx, rx) = mpsc::channel(4);
        let _ = tx.try_send(Ok(rpc::VoiceAudioChunk {
            seq: 0,
            codec: rpc::VoiceAudioCodec::Wav as i32,
            sample_rate_hz: 16_000,
            channels: 1,
            data: b"RIFF01".to_vec(),
            is_last: false,
            sha256: String::new(),
        }));
        let _ = tx.try_send(Ok(rpc::VoiceAudioChunk {
            seq: 1,
            codec: rpc::VoiceAudioCodec::Wav as i32,
            sample_rate_hz: 16_000,
            channels: 1,
            data: b"DATA".to_vec(),
            is_last: true,
            sha256: "abc123".into(),
        }));
        Ok(Response::new(ReceiverStream::new(rx)))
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
        let body = req.into_inner();
        let text = body.text;
        if text == "__sleep_slow__" {
            tokio::time::sleep(Duration::from_millis(2500)).await;
        }
        Ok(Response::new(rpc::VoiceChatReply {
            reply_text: format!("zenoh-echo:{text}"),
            thread_id: "thread-z".into(),
            spoken: body.speak_reply,
            ..Default::default()
        }))
    }

    async fn chat_stream(
        &self,
        req: Request<rpc::VoiceChatRequest>,
    ) -> Result<Response<Self::ChatStreamStream>, Status> {
        let body = req.into_inner();
        let (tx, rx) = mpsc::channel(4);
        let _ = tx.try_send(Ok(rpc::VoiceChatChunk {
            seq: 0,
            delta_text: "hello ".into(),
            is_final: false,
            thread_id: "thread-z".into(),
            turn_id: "t-s-1".into(),
            playback_id: String::new(),
            latency_ms: 5.0,
        }));
        let _ = tx.try_send(Ok(rpc::VoiceChatChunk {
            seq: 1,
            delta_text: body.text,
            is_final: true,
            thread_id: "thread-z".into(),
            turn_id: "t-s-1".into(),
            playback_id: String::new(),
            latency_ms: 12.0,
        }));
        Ok(Response::new(ReceiverStream::new(rx)))
    }

    async fn submit_voice_turn(
        &self,
        req: Request<rpc::VoiceTurnRequest>,
    ) -> Result<Response<rpc::VoiceTurnReply>, Status> {
        let body = req.into_inner();
        Ok(Response::new(rpc::VoiceTurnReply {
            handled: true,
            reason: "dispatched".into(),
            reply_text: format!("turn:{}", body.text),
            thread_id: body.thread_id,
            raw_json: "{}".into(),
        }))
    }

    async fn list_history(
        &self,
        _: Request<rpc::VoiceHistoryRequest>,
    ) -> Result<Response<rpc::VoiceHistoryReply>, Status> {
        Ok(Response::new(rpc::VoiceHistoryReply {
            thread_id: "thread-z".into(),
            messages: vec![rpc::VoiceHistoryMessage {
                role: "assistant".into(),
                text: "你好".into(),
                thread_id: "thread-z".into(),
                turn_id: "t-1".into(),
                channel: "voice".into(),
                timestamp_ms: 1_700_000_000_000,
            }],
            total_count: 1,
        }))
    }

    async fn clear_thread(
        &self,
        req: Request<rpc::VoiceClearThreadRequest>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Ok(Response::new(rpc::Receipt {
            ok: true,
            accepted: Some(true),
            request_id: req.into_inner().command.unwrap().request_id,
            ..Default::default()
        }))
    }

    async fn audio_stream(
        &self,
        request: Request<tonic::Streaming<rpc::VoiceAudioFrame>>,
    ) -> Result<Response<Self::AudioStreamStream>, Status> {
        let mut inbound = request.into_inner();
        let (tx, rx) = mpsc::channel(16);
        tokio::spawn(async move {
            while let Ok(Some(frame)) = inbound.message().await {
                if !frame.data.is_empty() && tx.send(Ok(frame)).await.is_err() {
                    break;
                }
            }
        });
        Ok(Response::new(ReceiverStream::new(rx)))
    }

    async fn list_audio_devices(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::VoiceAudioDeviceList>, Status> {
        Ok(Response::new(rpc::VoiceAudioDeviceList {
            devices: vec![rpc::VoiceAudioDevice {
                device_id: "mic0".into(),
                name: "RDK Array Mic".into(),
                direction: "duplex".into(),
                sample_rate_hz: 16_000,
                channels: 1,
                is_default: true,
                active: true,
            }],
            active_input: "mic0".into(),
            active_output: "mic0".into(),
            aec_active: true,
            full_duplex_supported: true,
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
                shm_enabled: false,
                api_key: Some("test-only-key".into()),
                ..Default::default()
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

    // Mixed plaintext + TLS comma-separated endpoints must be rejected when CA is configured
    let mut bad_mixed = Config::zenoh("tcp/127.0.0.1:7447,tls/127.0.0.1:7448");
    bad_mixed.tls_ca_certificate = Some(b"---CERT---".to_vec());
    assert_eq!(
        DosoClient::with_config(bad_mixed).await.err().unwrap().kind,
        ErrorKind::InvalidInput
    );

    // Direct TLS locator overriding verify_name_on_connect=false must be rejected with CA
    let mut bad_override = Config::zenoh("tls/127.0.0.1:7447#verify_name_on_connect=false");
    bad_override.tls_ca_certificate = Some(b"---CERT---".to_vec());
    assert_eq!(
        DosoClient::with_config(bad_override)
            .await
            .err()
            .unwrap()
            .kind,
        ErrorKind::InvalidInput
    );

    // TLS/QUIC peer scouting downgrade must be rejected
    for bad_peer in ["zenoh+tls://peer", "zenoh+quic://peer"] {
        assert_eq!(
            DosoClient::connect(bad_peer).await.err().unwrap().kind,
            ErrorKind::InvalidInput
        );
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zenoh_timeout_returns_deadline_exceeded_not_corrupted_unknown() {
    let fixture = ZenohFixture::new(None, HashSet::new()).await;
    let mut fast_cfg = Config::zenoh(&fixture.endpoint);
    fast_cfg.api_key = Some("test-only-key".into());
    fast_cfg.timeout = Duration::from_secs(1);
    let fast_client = DosoClient::with_config(fast_cfg).await.unwrap();

    let err = fast_client
        .voice()
        .chat("__sleep_slow__", None, false, Some("z-timeout"))
        .await
        .unwrap_err();
    assert_eq!(err.kind, ErrorKind::Rpc(Code::DeadlineExceeded));
    assert_eq!(err.code(), Code::DeadlineExceeded);
    assert!(
        !err.message.contains("imeout"),
        "timeout error message must not be corrupted: {}",
        err.message
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zenoh_forwards_authorization_header_for_camera_rpcs() {
    let fixture = ZenohFixture::new(None, HashSet::new()).await;

    let cal = fixture
        .client
        .observations()
        .camera_calibration(Some("viewer"))
        .await
        .unwrap();
    assert_eq!(cal.width_px, 640);
    assert_eq!(cal.height_px, 480);

    let frame = fixture
        .client
        .observations()
        .camera_frame(Some("viewer"))
        .await
        .unwrap();
    assert_eq!(frame.jpeg, [1, 2, 3]);

    let sample = fixture
        .client
        .observations()
        .camera_sample(Some("viewer"))
        .await
        .unwrap();
    assert_eq!(sample.frame.unwrap().jpeg, [1, 2, 3]);

    let mut cam_stream = fixture
        .client
        .observations()
        .watch_camera(Some("viewer"))
        .await
        .unwrap();
    let streamed_frame = tokio::time::timeout(Duration::from_secs(2), cam_stream.message())
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    assert_eq!(streamed_frame.jpeg, [1, 2, 3]);

    let mut sample_stream = fixture
        .client
        .observations()
        .watch_camera_samples(Some("viewer"))
        .await
        .unwrap();
    let streamed_sample = tokio::time::timeout(Duration::from_secs(2), sample_stream.message())
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    assert_eq!(streamed_sample.frame.unwrap().jpeg, [1, 2, 3]);
}

#[tokio::test]
async fn zenoh_slow_subscriber_does_not_block_rx_or_other_rpcs() {
    let mut broadcast = HashSet::new();
    broadcast.insert("obs/imu");
    let fixture = ZenohFixture::new(Some("slowsub"), broadcast).await;
    let telemetry_pub = doso_zenoh::ZenohTelemetryPublisher::declare(
        fixture.server.session.session(),
        "doso/slowsub",
    )
    .await
    .unwrap();

    // Open a 200Hz IMU stream and intentionally DO NOT consume it.
    let _stalled_imu = fixture.client.observations().watch_imu().await.unwrap();
    tokio::time::sleep(Duration::from_millis(50)).await;

    let sample = rpc::ImuSample {
        angular_velocity_rad_s: Some(rpc::Vector3 {
            x: 0.1,
            y: 0.2,
            z: 0.3,
        }),
        ..Default::default()
    };
    // Publish 400 samples (> default FifoChannel 256 + mpsc 64 = 320).
    for _ in 0..400 {
        telemetry_pub.publish_imu(&sample).await.unwrap();
    }

    // An unrelated unary RPC on the same shared RobotClient must still respond immediately.
    let ping = tokio::time::timeout(Duration::from_secs(2), fixture.client.system().ping())
        .await
        .expect("slow subscriber must not deadlock Zenoh RX thread")
        .unwrap();
    assert_eq!(ping.status, "ok");
}

#[derive(Clone, Default)]
struct TrackingTeleopMotion {
    active_sessions: Arc<AtomicUsize>,
    valid_velocities: Arc<AtomicUsize>,
}

#[tonic::async_trait]
impl rpc::motion_server::Motion for TrackingTeleopMotion {
    async fn controller(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::ControllerState>, Status> {
        Err(Status::unimplemented("unused"))
    }
    type ExternalControlStream =
        Pin<Box<dyn Stream<Item = Result<rpc::ExternalControlReply, Status>> + Send>>;
    async fn external_control(
        &self,
        _: Request<tonic::Streaming<rpc::ExternalControlRequest>>,
    ) -> Result<Response<Self::ExternalControlStream>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn stand_up(&self, _: Request<rpc::Command>) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn sit_down(&self, _: Request<rpc::Command>) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn damp(&self, _: Request<rpc::Command>) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn enable_motors(
        &self,
        _: Request<rpc::Command>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn disable_motors(
        &self,
        _: Request<rpc::Command>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn clear_motor_fault(
        &self,
        _: Request<rpc::ClearMotorFaultRequest>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn list_gestures(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::GestureList>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn play_gesture(
        &self,
        _: Request<rpc::PlayGestureRequest>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn profile(&self, _: Request<rpc::Empty>) -> Result<Response<rpc::ProfileInfo>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn switch_profile(
        &self,
        _: Request<rpc::SwitchProfileRequest>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn speed_mode(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::SpeedModeStatus>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn set_speed_mode(
        &self,
        _: Request<rpc::SetSpeedModeRequest>,
    ) -> Result<Response<rpc::SpeedModeStatus>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn body_height_status(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::BodyHeightStatus>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn set_body_height(
        &self,
        _: Request<rpc::SetBodyHeightRequest>,
    ) -> Result<Response<rpc::BodyHeightStatus>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn recovery_status(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::RecoveryStatus>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn recovery_enter(
        &self,
        _: Request<rpc::RecoveryStartRequest>,
    ) -> Result<Response<rpc::RecoveryStatus>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn recovery_enable(
        &self,
        _: Request<rpc::RecoverySessionRequest>,
    ) -> Result<Response<rpc::RecoveryStatus>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn recovery_heartbeat(
        &self,
        _: Request<rpc::RecoverySessionRequest>,
    ) -> Result<Response<rpc::RecoveryStatus>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn recovery_start(
        &self,
        _: Request<rpc::RecoveryStartRequest>,
    ) -> Result<Response<rpc::RecoveryActionReply>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn recovery_cancel(
        &self,
        _: Request<rpc::RecoveryCancelRequest>,
    ) -> Result<Response<rpc::RecoveryActionReply>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn recovery_exit(
        &self,
        _: Request<rpc::RecoverySessionRequest>,
    ) -> Result<Response<rpc::RecoveryStatus>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn stop(&self, _: Request<rpc::Command>) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn stop_motion(
        &self,
        _: Request<rpc::Command>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn clear_emergency_stop(
        &self,
        _: Request<rpc::Command>,
    ) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn resume(&self, _: Request<rpc::Command>) -> Result<Response<rpc::Receipt>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn control_status(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::BodyControlStatus>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn control_state(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::ControlState>, Status> {
        Err(Status::unimplemented("unused"))
    }
    type WatchControlStateStream =
        Pin<Box<dyn Stream<Item = Result<rpc::ControlState, Status>> + Send>>;
    async fn watch_control_state(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<Self::WatchControlStateStream>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn velocity(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::VelocitySample>, Status> {
        Err(Status::unimplemented("unused"))
    }
    type WatchVelocityStream =
        Pin<Box<dyn Stream<Item = Result<rpc::VelocitySample, Status>> + Send>>;
    async fn watch_velocity(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<Self::WatchVelocityStream>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn odometry(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<rpc::OdometrySample>, Status> {
        Err(Status::unimplemented("unused"))
    }
    type WatchOdometryStream =
        Pin<Box<dyn Stream<Item = Result<rpc::OdometrySample, Status>> + Send>>;
    async fn watch_odometry(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<Self::WatchOdometryStream>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn status(&self, _: Request<rpc::Empty>) -> Result<Response<rpc::Snapshot>, Status> {
        Err(Status::unimplemented("unused"))
    }
    type WatchStateStream = Pin<Box<dyn Stream<Item = Result<rpc::Snapshot, Status>> + Send>>;
    async fn watch_state(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<Self::WatchStateStream>, Status> {
        Err(Status::unimplemented("unused"))
    }
    type WatchStateAtStream = Pin<Box<dyn Stream<Item = Result<rpc::Snapshot, Status>> + Send>>;
    async fn watch_state_at(
        &self,
        _: Request<rpc::WatchStateRequest>,
    ) -> Result<Response<Self::WatchStateAtStream>, Status> {
        Err(Status::unimplemented("unused"))
    }
    async fn body_state(&self, _: Request<rpc::Empty>) -> Result<Response<rpc::BodyState>, Status> {
        Err(Status::unimplemented("unused"))
    }
    type WatchBodyStateStream = Pin<Box<dyn Stream<Item = Result<rpc::BodyState, Status>> + Send>>;
    async fn watch_body_state(
        &self,
        _: Request<rpc::Empty>,
    ) -> Result<Response<Self::WatchBodyStateStream>, Status> {
        Err(Status::unimplemented("unused"))
    }
    type TeleopStream = Pin<Box<dyn Stream<Item = Result<rpc::TeleopReply, Status>> + Send>>;
    async fn teleop(
        &self,
        request: Request<tonic::Streaming<rpc::TeleopRequest>>,
    ) -> Result<Response<Self::TeleopStream>, Status> {
        let active = Arc::clone(&self.active_sessions);
        let velocities = Arc::clone(&self.valid_velocities);
        active.fetch_add(1, Ordering::SeqCst);
        let mut reqs = request.into_inner();
        let (tx, rx) = tokio::sync::mpsc::channel(4);
        tokio::spawn(async move {
            struct Guard(Arc<AtomicUsize>);
            impl Drop for Guard {
                fn drop(&mut self) {
                    self.0.fetch_sub(1, Ordering::SeqCst);
                }
            }
            let _guard = Guard(active);
            while let Ok(Some(req)) = reqs.message().await {
                if matches!(req.action, Some(rpc::teleop_request::Action::Velocity(_))) {
                    velocities.fetch_add(1, Ordering::SeqCst);
                }
                let cmd = req.command.unwrap_or_default();
                let reply = rpc::TeleopReply {
                    request_id: cmd.request_id,
                    sequence: req.sequence,
                    accepted: true,
                    ingress_accepted: true,
                    final_output_confirmed: true,
                    input_window: 1,
                    ..Default::default()
                };
                if tx.send(Ok(reply)).await.is_err() {
                    break;
                }
            }
        });
        Ok(Response::new(Box::pin(
            tokio_stream::wrappers::ReceiverStream::new(rx),
        )))
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zenoh_abrupt_client_disconnect_releases_bidi_lease_and_rejects_forged_packets() {
    let port = free_loopback_port();
    let tracker = TrackingTeleopMotion::default();
    let service = Service::default();
    let mut builder = tonic::service::Routes::builder();
    builder
        .add_service(rpc::system_server::SystemServer::new(service))
        .add_service(rpc::motion_server::MotionServer::new(tracker.clone()));
    let (stop_tx, stop_rx) = oneshot::channel();
    let _server = doso_zenoh::spawn_zenoh_server(
        doso_zenoh::ZenohServerConfig {
            listen: vec![format!("tcp/127.0.0.1:{port}")],
            prefix: "doso/crash".into(),
            scouting_multicast: false,
            shm_enabled: false,
            api_key: Some("test-only-key".into()),
            ..Default::default()
        },
        builder.routes(),
        HashSet::new(),
        stop_rx,
    )
    .await
    .unwrap();

    // Sniffer peer attempts unauthenticated close/command injection on the active session.
    let mut ep_cfg =
        doso_zenoh::ZenohEndpoint::parse(&format!("zenoh://127.0.0.1:{port}/crash"), None).unwrap();
    ep_cfg.explicit_only = true;
    let rogue_session = doso_zenoh::zenoh::open(doso_zenoh::build_client_config(&ep_cfg).unwrap())
        .await
        .unwrap();
    let sniffer = rogue_session
        .declare_subscriber("doso/crash/motion/teleop/*/reply")
        .await
        .unwrap();

    let mut cfg = Config::zenoh(format!("zenoh://127.0.0.1:{port}/crash"));
    cfg.api_key = Some("test-only-key".into());
    cfg.timeout = Duration::from_secs(4);
    let client = DosoClient::with_config(cfg).await.unwrap();
    let mut teleop = client.motion().teleop().await.unwrap();
    assert_eq!(tracker.active_sessions.load(Ordering::SeqCst), 1);

    // Trigger one legitimate reply so sniffer discovers the active `sid`.
    let first_reply = tokio::time::timeout(Duration::from_secs(2), sniffer.recv_async())
        .await
        .ok()
        .and_then(Result::ok);
    if let Some(sample) = first_reply {
        let key = sample.key_expr().as_str();
        if let Some(base) = key.strip_suffix("/reply") {
            // Forged close without per-session token must be ignored by server!
            rogue_session
                .put(
                    format!("{base}/close"),
                    doso_zenoh::zenoh::bytes::ZBytes::new(),
                )
                .await
                .unwrap();
            // Forged cmd without per-session token must be ignored by server!
            rogue_session
                .put(
                    format!("{base}/cmd"),
                    doso_zenoh::zenoh::bytes::ZBytes::from(vec![0x22, 0x00]),
                )
                .await
                .unwrap();
            tokio::time::sleep(Duration::from_millis(120)).await;
        }
    }

    // Legitimate teleop session must still be alive and unaffected by forged packets.
    assert_eq!(tracker.active_sessions.load(Ordering::SeqCst), 1);
    assert_eq!(tracker.valid_velocities.load(Ordering::SeqCst), 0);
    let vel_reply = teleop
        .send_velocity(
            rpc::TeleopVelocity {
                vx_m_s: 0.3,
                deadman: true,
                ..Default::default()
            },
            Some("legit-vel"),
        )
        .await
        .unwrap();
    assert!(vel_reply.accepted);
    assert_eq!(tracker.valid_velocities.load(Ordering::SeqCst), 1);

    // Remove the rogue sniffer before testing subscriber-departure detection so the
    // real client is the sole subscriber on `reply_topic`.
    drop(sniffer);
    let _ = rogue_session.close().await;

    // Simulate abrupt client crash: close Zenoh session directly without sending `close_topic`.
    client.zenoh_session().unwrap().close().await.unwrap();
    // Wait for `matching_listener` departure grace (600ms) -> server must drop req_tx & release lease.
    for _ in 0..40 {
        if tracker.active_sessions.load(Ordering::SeqCst) == 0 {
            break;
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    assert_eq!(
        tracker.active_sessions.load(Ordering::SeqCst),
        0,
        "abrupt client disconnect must release server-side Teleop stream"
    );

    drop(teleop);
    drop(client);
    let _ = stop_tx.send(());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zenoh_udp_reliable_roundtrip() {
    let udp_port = {
        let sock = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        sock.local_addr().unwrap().port()
    };
    let service = Service::default();
    let mut builder = tonic::service::Routes::builder();
    builder
        .add_service(rpc::system_server::SystemServer::new(service.clone()))
        .add_service(rpc::motion_server::MotionServer::new(service));
    let (stop_tx, stop_rx) = oneshot::channel();
    let _server = doso_zenoh::spawn_zenoh_server(
        doso_zenoh::ZenohServerConfig {
            listen: vec![format!("udp/127.0.0.1:{udp_port}?rel=1")],
            prefix: "doso/udptest".into(),
            scouting_multicast: false,
            shm_enabled: false,
            api_key: Some("test-only-key".into()),
            ..Default::default()
        },
        builder.routes(),
        HashSet::new(),
        stop_rx,
    )
    .await
    .unwrap();

    let mut cfg = Config::zenoh(format!("zenoh+udp://127.0.0.1:{udp_port}/udptest"));
    cfg.api_key = Some("test-only-key".into());
    cfg.timeout = Duration::from_secs(4);
    let client = DosoClient::with_config(cfg).await.unwrap();
    assert_eq!(client.system().ping().await.unwrap().status, "ok");
    assert_eq!(
        client
            .motion()
            .stand_up(Some("udp-stand"))
            .await
            .unwrap()
            .stage,
        "posture_requested"
    );
    let _ = stop_tx.send(());
}

#[tokio::test]
async fn zenoh_drop_stream_and_client_outside_tokio_thread_never_panics() {
    let fixture = ZenohFixture::new(None, HashSet::new()).await;
    let mut cfg = Config::zenoh(&fixture.endpoint);
    cfg.api_key = Some("test-only-key".into());
    cfg.timeout = Duration::from_secs(4);
    let client = DosoClient::with_config(cfg).await.unwrap();
    let stream = client.motion().watch_velocity().await.unwrap();

    // Drop CancelGuard-backed `tonic::Streaming` and `RobotClient` on a plain OS thread
    // with NO Tokio runtime context: must NEVER panic.
    let join = std::thread::spawn(move || {
        drop(stream);
        drop(client);
    });
    join.join()
        .expect("dropping Zenoh stream and client outside Tokio runtime must not panic");
}

#[tokio::test]
async fn zenoh_connect_timeout_bounds_unreachable_endpoint() {
    // Pick a closed loopback port (TCP RST / refuse or short connect timeout) and verify
    // `ZenohChannel::connect` completes well below Zenoh's default 10s open_timeout.
    let closed_port = free_loopback_port();
    let mut cfg = Config::zenoh(format!("zenoh://127.0.0.1:{closed_port}"));
    cfg.timeout = Duration::from_millis(300);
    let start = std::time::Instant::now();
    let res = DosoClient::with_config(cfg).await;
    assert!(res.is_err());
    assert!(
        start.elapsed() < Duration::from_secs(3),
        "connect took {:?}, exceeding configured timeout budget",
        start.elapsed()
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zenoh_low_level_redirect_inherits_uri_path_prefix() {
    let fast_port = free_loopback_port();
    let fast_service = Service::default();
    let mut fast_builder = tonic::service::Routes::builder();
    fast_builder.add_service(rpc::motion_server::MotionServer::new(fast_service.clone()));
    let (fast_tx, fast_rx) = oneshot::channel();
    let _fast_server = doso_zenoh::spawn_zenoh_server(
        doso_zenoh::ZenohServerConfig {
            listen: vec![format!("tcp/127.0.0.1:{fast_port}")],
            prefix: "doso/fleet09".into(),
            scouting_multicast: false,
            shm_enabled: false,
            api_key: Some("test-only-key".into()),
            ..Default::default()
        },
        fast_builder.routes(),
        HashSet::new(),
        fast_rx,
    )
    .await
    .unwrap();

    // Main server advertises `low_level_endpoint` WITHOUT a `/fleet09` path;
    // client connected via `zenoh://.../<ns>` must inherit `doso/fleet09` on redirect.
    let main_port = free_loopback_port();
    let mut main_builder = tonic::service::Routes::builder();
    main_builder.add_service(rpc::system_server::SystemServer::new(RedirectingSystem {
        low_level_endpoint: format!("zenoh://127.0.0.1:{fast_port}"),
    }));
    let (main_tx, main_rx) = oneshot::channel();
    let _main_server = doso_zenoh::spawn_zenoh_server(
        doso_zenoh::ZenohServerConfig {
            listen: vec![format!("tcp/127.0.0.1:{main_port}")],
            prefix: "doso/fleet09".into(),
            scouting_multicast: false,
            shm_enabled: false,
            api_key: Some("test-only-key".into()),
            ..Default::default()
        },
        main_builder.routes(),
        HashSet::new(),
        main_rx,
    )
    .await
    .unwrap();

    let mut cfg = Config::zenoh(format!("zenoh://127.0.0.1:{main_port}/fleet09"));
    cfg.api_key = Some("test-only-key".into());
    cfg.timeout = Duration::from_secs(5);
    let robot = DosoClient::with_config(cfg).await.unwrap();
    assert_eq!(robot.zenoh_prefix(), Some("doso/fleet09"));

    let mut ll = robot.low_level(Some("z-ll-redir")).await.unwrap();
    let mut cmds = vec![rpc::JointCommand::leg_pd(0.1, 10.0, 1.0); 12];
    cmds.extend(std::iter::repeat_n(
        rpc::JointCommand::wheel_vel(2.0, 1.5),
        4,
    ));
    ll.publish_joints(cmds, Some("z-ll-redir-frame")).unwrap();
    for _ in 0..100 {
        if ll.state().unwrap().unwrap().last_sequence == 2 {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(fast_service.writes.load(Ordering::Relaxed), 1);
    assert!(ll.close(Some("z-ll-redir-close")).await.unwrap().accepted);

    let _ = fast_tx.send(());
    let _ = main_tx.send(());
}

#[test]
fn zenoh_runtime_shutdown_with_active_bidi_and_streams_never_aborts() {
    // Regression test for Tokio runtime shutdown double-panic (`RefCell already borrowed` /
    // `SIGABRT`): dropping a multi-thread Tokio `Runtime` while spawned tasks still hold
    // active Zenoh `ExternalControl` / `Teleop` / server-stream handles must cleanly offload
    // `CancelGuard` and `ManagedSession::drop` onto the static fallback runtime without panic.
    for iter in 0..5 {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async move {
            let (ready_tx, ready_rx) = oneshot::channel();
            tokio::spawn(async move {
                let fixture = ZenohFixture::new(None, HashSet::new()).await;
                let mut cfg = Config::zenoh(&fixture.endpoint);
                cfg.api_key = Some("test-only-key".into());
                cfg.timeout = Duration::from_secs(4);
                let client = DosoClient::with_config(cfg).await.unwrap();
                let _ll = client
                    .low_level(Some(&format!("rt-drop-ll-{iter}")))
                    .await
                    .unwrap();
                let _teleop = client
                    .motion()
                    .claim_control(Some(&format!("rt-drop-tp-{iter}")))
                    .await
                    .unwrap();
                let _stream = client.motion().watch_velocity().await.unwrap();
                let _ = ready_tx.send(());
                futures_pending().await;
            });
            ready_rx.await.unwrap();
        });
        // Dropping `rt` cancels the spawned task and runs `CancelGuard` + `ManagedSession::drop`
        // during runtime shutdown.
        drop(rt);
    }
}

async fn futures_pending() {
    std::future::pending::<()>().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn zenoh_router_federates_independent_voice_service_and_all_v2_rpcs() {
    use doso_sdk::{
        VoiceAudioCodec, VoiceAudioControlPatch, VoiceAudioStreamMode, VoiceEventFilter,
        VoiceListeningMode, VoiceSpeakOptions, VoiceTurnOptions,
    };

    let port = free_loopback_port();
    let prefix = "doso/fed_voice";

    // 1. Primary robot Zenoh router owning ONLY non-voice domains (just like `doso-brainstem`).
    let main_svc = Service::default();
    let mut main_builder = tonic::service::Routes::builder();
    main_builder
        .add_service(rpc::system_server::SystemServer::new(main_svc.clone()))
        .add_service(rpc::motion_server::MotionServer::new(main_svc.clone()))
        .add_service(rpc::observations_server::ObservationsServer::new(
            main_svc.clone(),
        ));
    let (main_tx, main_rx) = oneshot::channel();
    let mut main_server = doso_zenoh::spawn_zenoh_server(
        doso_zenoh::ZenohServerConfig {
            listen: vec![format!("tcp/127.0.0.1:{port}")],
            prefix: prefix.to_owned(),
            router_mode: true,
            owned_domains: Some(
                doso_zenoh::NON_VOICE_DOMAINS
                    .iter()
                    .map(|d| (*d).to_owned())
                    .collect(),
            ),
            api_key: Some("test-only-key".into()),
            ..Default::default()
        },
        main_builder.routes(),
        HashSet::new(),
        main_rx,
    )
    .await
    .unwrap();

    // Watch `{prefix}/liveliness/voice` on the main router.
    let voice_alive = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let watcher = doso_zenoh::LivelinessFlag::watch(
        main_server.session.session(),
        doso_zenoh::topic_liveliness_voice(prefix),
        Arc::clone(&voice_alive),
    )
    .await
    .unwrap();
    main_server.attach_liveliness(watcher);
    assert!(!voice_alive.load(Ordering::Acquire));

    // 2. Independent Voice process connects to the SAME Zenoh router (`tcp/127.0.0.1:{port}`)
    //    owning ONLY `"voice"` + declaring `{prefix}/liveliness/voice`.
    let mut voice_builder = tonic::service::Routes::builder();
    voice_builder.add_service(rpc::voice_server::VoiceServer::new(MockVoice));
    let (voice_tx, voice_rx) = oneshot::channel();
    let voice_server = doso_zenoh::spawn_zenoh_server(
        doso_zenoh::ZenohServerConfig {
            listen: Vec::new(),
            connect: vec![format!("tcp/127.0.0.1:{port}")],
            prefix: prefix.to_owned(),
            router_mode: false,
            owned_domains: Some(vec!["voice".to_owned()]),
            liveliness_tokens: vec![doso_zenoh::topic_liveliness_voice(prefix)],
            api_key: Some("test-only-key".into()),
            ..Default::default()
        },
        voice_builder.routes(),
        HashSet::new(),
        voice_rx,
    )
    .await
    .unwrap();

    // Wait briefly for liveliness token propagation.
    for _ in 0..160 {
        if voice_alive.load(Ordering::Acquire) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(25)).await;
    }
    assert!(
        voice_alive.load(Ordering::Acquire),
        "Zenoh liveliness must mark voice alive when AskMe attaches"
    );

    // 3. SDK client connects ONLY to the single robot router endpoint.
    let mut cfg = Config::zenoh(format!("zenoh://127.0.0.1:{port}/fed_voice"));
    cfg.api_key = Some("test-only-key".into());
    cfg.timeout = Duration::from_secs(5);
    let client = DosoClient::with_config(cfg).await.unwrap();

    // Motion RPC -> routed to main router.
    assert_eq!(client.system().ping().await.unwrap().status, "ok");

    // Voice Unary RPCs -> routed through Zenoh router directly to independent Voice session!
    assert_eq!(client.voice().status().await.unwrap().service, "askme");
    let ctrl = client
        .voice()
        .set_audio_control(
            VoiceAudioControlPatch::new()
                .speaker_volume(0.6)
                .mic_muted(true)
                .listening_mode(VoiceListeningMode::FullDuplex),
            None,
        )
        .await
        .unwrap();
    assert!((ctrl.speaker_volume - 0.6).abs() < 1e-6);
    assert!(ctrl.mic_muted);
    assert_eq!(ctrl.listening_mode, VoiceListeningMode::FullDuplex as i32);

    let intr = client
        .voice()
        .interrupt(Some("barge_in"), None)
        .await
        .unwrap();
    assert!(intr.accepted && intr.stopped_playback && intr.cancelled_generation);

    // Synthesize + MultiReplyQuery audio download over Zenoh
    let syn = client
        .voice()
        .synthesize("合成测试", VoiceSpeakOptions::new().speed(1.1), None)
        .await
        .unwrap();
    assert_eq!(syn.playback_id, "syn-1");
    let wav = client
        .voice()
        .download_playback_audio("syn-1")
        .await
        .unwrap();
    assert_eq!(wav, b"RIFF01DATA");

    // Server streams: WatchState, WatchEvents, ChatStream
    let mut state_stream = client.voice().watch_state().await.unwrap();
    let st = state_stream.message().await.unwrap().unwrap();
    assert_eq!(st.agent_state, rpc::VoiceAgentState::Listening as i32);

    let mut ev_stream = client
        .voice()
        .watch_events(VoiceEventFilter {
            include_partials: true,
            include_audio_levels: false,
            thread_id: String::new(),
        })
        .await
        .unwrap();
    let ev = ev_stream.message().await.unwrap().unwrap();
    assert_eq!(ev.seq, 1);

    let mut chat_stream = client
        .voice()
        .chat_stream("world", Some("thread-z"), false, None)
        .await
        .unwrap();
    let mut joined = String::new();
    while let Some(chunk) = chat_stream.message().await.unwrap() {
        joined.push_str(&chunk.delta_text);
        if chunk.is_final {
            break;
        }
    }
    assert_eq!(joined, "hello world");

    // SubmitVoiceTurn, ListHistory, ClearThread, ListAudioDevices
    let turn = client
        .voice()
        .submit_voice_turn(VoiceTurnOptions::new("暂停巡检"), None)
        .await
        .unwrap();
    assert!(turn.handled);
    let hist = client
        .voice()
        .list_history(Some("thread-z"), 10)
        .await
        .unwrap();
    assert_eq!(hist.total_count, 1);
    client
        .voice()
        .clear_thread(Some("thread-z"), None)
        .await
        .unwrap();
    let devs = client.voice().list_audio_devices().await.unwrap();
    assert!(devs.full_duplex_supported && devs.devices.len() == 1);

    // Bidirectional real-time AudioStream over Zenoh Express+Drop!
    let mut audio = client
        .voice()
        .open_audio_stream(
            VoiceAudioStreamMode::IntercomPlay,
            VoiceAudioCodec::PcmS16le,
            16_000,
            1,
            None,
        )
        .await
        .unwrap();
    audio.send_audio(vec![1, 2, 3, 4, 5, 6]).await.unwrap();
    let echoed = tokio::time::timeout(Duration::from_secs(2), audio.next_frame())
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    assert_eq!(echoed.data, vec![1, 2, 3, 4, 5, 6]);
    drop(audio);

    // 4. Shut down Voice service -> liveliness must flip back to false!
    let _ = voice_tx.send(());
    let _ = voice_server.task.await;
    for _ in 0..160 {
        if !voice_alive.load(Ordering::Acquire) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(25)).await;
    }
    assert!(
        !voice_alive.load(Ordering::Acquire),
        "Zenoh liveliness must clear when AskMe disconnects"
    );

    let _ = main_tx.send(());
    let _ = main_server.task.await;
}
