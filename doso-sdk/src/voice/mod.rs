use std::time::{SystemTime, UNIX_EPOCH};

use tokio::sync::mpsc;
use tonic::codegen::tokio_stream::wrappers::ReceiverStream;

use crate::{common::text, rpc, CommandReceipt, DosoClient, Error, ErrorKind, Result};

/// Options for verbatim robot speech playback (`doso.v1.Voice/Speak`) or synthesis (`Synthesize`).
#[derive(Debug, Clone)]
pub struct VoiceSpeakOptions {
    /// `"normal"` (default) or `"safety"` (override priority).
    pub priority: String,
    /// `"enqueue"` (default) or `"replace_noncritical"`.
    pub queue_policy: String,
    /// Optional voice profile id override; empty uses the active profile.
    pub voice_profile_id: String,
    pub speed: Option<f64>,
    pub pitch: Option<f64>,
    pub volume: Option<f64>,
    /// Interrupt currently playing speech before playing this utterance.
    pub interrupt_current: bool,
    /// Wait until playback completes before returning.
    pub wait: bool,
    /// Optional playback TTL in seconds (0 uses server default, typically 60s).
    pub ttl_s: u32,
}

impl Default for VoiceSpeakOptions {
    fn default() -> Self {
        Self {
            priority: "normal".to_owned(),
            queue_policy: "enqueue".to_owned(),
            voice_profile_id: String::new(),
            speed: None,
            pitch: None,
            volume: None,
            interrupt_current: false,
            wait: false,
            ttl_s: 0,
        }
    }
}

impl VoiceSpeakOptions {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn priority(mut self, priority: impl Into<String>) -> Self {
        self.priority = priority.into();
        self
    }

    pub fn queue_policy(mut self, policy: impl Into<String>) -> Self {
        self.queue_policy = policy.into();
        self
    }

    pub fn profile(mut self, profile_id: impl Into<String>) -> Self {
        self.voice_profile_id = profile_id.into();
        self
    }

    pub fn speed(mut self, speed: f64) -> Self {
        self.speed = Some(speed);
        self
    }

    pub fn pitch(mut self, pitch: f64) -> Self {
        self.pitch = Some(pitch);
        self
    }

    pub fn volume(mut self, volume: f64) -> Self {
        self.volume = Some(volume);
        self
    }

    pub fn interrupt(mut self) -> Self {
        self.interrupt_current = true;
        self
    }

    pub fn wait(mut self) -> Self {
        self.wait = true;
        self
    }

    pub fn ttl_s(mut self, ttl_s: u32) -> Self {
        self.ttl_s = ttl_s;
        self
    }
}

/// Partial update patch for onboard hardware audio & listening controls (`SetAudioControl`).
#[derive(Debug, Clone, Default)]
pub struct VoiceAudioControlPatch {
    pub speaker_volume: Option<f64>,
    pub speaker_muted: Option<bool>,
    pub mic_muted: Option<bool>,
    pub listening_mode: Option<rpc::VoiceListeningMode>,
    pub sound_cues_enabled: Option<bool>,
    pub default_speed: Option<f64>,
    pub default_pitch: Option<f64>,
}

impl VoiceAudioControlPatch {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn speaker_volume(mut self, volume: f64) -> Self {
        self.speaker_volume = Some(volume);
        self
    }

    pub fn speaker_muted(mut self, muted: bool) -> Self {
        self.speaker_muted = Some(muted);
        self
    }

    pub fn mic_muted(mut self, muted: bool) -> Self {
        self.mic_muted = Some(muted);
        self
    }

    pub fn listening_mode(mut self, mode: rpc::VoiceListeningMode) -> Self {
        self.listening_mode = Some(mode);
        self
    }

    pub fn sound_cues_enabled(mut self, enabled: bool) -> Self {
        self.sound_cues_enabled = Some(enabled);
        self
    }

    pub fn default_speed(mut self, speed: f64) -> Self {
        self.default_speed = Some(speed);
        self
    }

    pub fn default_pitch(mut self, pitch: f64) -> Self {
        self.default_pitch = Some(pitch);
        self
    }
}

/// Options for submitting a final voice transcript directly to runtime task control.
#[derive(Debug, Clone)]
pub struct VoiceTurnOptions {
    pub text: String,
    pub thread_id: Option<String>,
    pub speak_reply: bool,
    pub asr_confidence: f64,
    pub risk_acknowledged: bool,
    pub reason: String,
}

impl VoiceTurnOptions {
    pub fn new(text: impl Into<String>) -> Self {
        Self {
            text: text.into(),
            thread_id: None,
            speak_reply: false,
            asr_confidence: 1.0,
            risk_acknowledged: false,
            reason: String::new(),
        }
    }
}

/// Bidirectional real-time voice audio stream (`doso.v1.Voice/AudioStream`).
///
/// Supports remote intercom playback, robot microphone monitoring, remote voice input to ASR,
/// and full-duplex voice calls over native Zenoh Express+Drop or gRPC streaming.
pub struct VoiceAudioSession {
    sender: mpsc::Sender<rpc::VoiceAudioFrame>,
    inbound: tonic::Streaming<rpc::VoiceAudioFrame>,
    codec: rpc::VoiceAudioCodec,
    sample_rate_hz: u32,
    channels: u32,
    seq: u32,
}

impl VoiceAudioSession {
    fn now_us() -> u64 {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_micros() as u64)
            .unwrap_or(0)
    }

    /// Push one raw encoded audio frame (PCM S16LE or Opus) to the robot.
    pub async fn send_audio(&mut self, data: Vec<u8>) -> Result<()> {
        self.seq = self.seq.wrapping_add(1);
        let frame = rpc::VoiceAudioFrame {
            seq: self.seq,
            timestamp_us: Self::now_us(),
            codec: self.codec as i32,
            sample_rate_hz: self.sample_rate_hz,
            channels: self.channels,
            data,
            ..Default::default()
        };
        self.send_frame(frame).await
    }

    /// Push a custom [`rpc::VoiceAudioFrame`].
    pub async fn send_frame(&mut self, frame: rpc::VoiceAudioFrame) -> Result<()> {
        self.sender
            .send(frame)
            .await
            .map_err(|_| Error::new(ErrorKind::Transport, "voice audio stream closed"))
    }

    /// Signal push-to-talk release / end-of-utterance without tearing down the session.
    pub async fn finish_utterance(&mut self) -> Result<()> {
        self.seq = self.seq.wrapping_add(1);
        let frame = rpc::VoiceAudioFrame {
            seq: self.seq,
            timestamp_us: Self::now_us(),
            codec: self.codec as i32,
            sample_rate_hz: self.sample_rate_hz,
            channels: self.channels,
            end_of_utterance: true,
            ..Default::default()
        };
        self.send_frame(frame).await
    }

    /// Receive the next downlink audio frame from the robot (returns `Ok(None)` on stream EOF).
    pub async fn next_frame(&mut self) -> Result<Option<rpc::VoiceAudioFrame>> {
        self.inbound
            .message()
            .await
            .map_err(|status| Error::rpc(status, None))
    }

    /// Split into raw outbound channel sender and inbound frame stream for concurrent full-duplex I/O.
    pub fn into_parts(
        self,
    ) -> (
        mpsc::Sender<rpc::VoiceAudioFrame>,
        tonic::Streaming<rpc::VoiceAudioFrame>,
    ) {
        (self.sender, self.inbound)
    }
}

/// Unified voice runtime & dialogue management client (`doso.v1.Voice`).
///
/// Over Zenoh, routes directly to the onboard AskMe voice service (`{prefix}/rpc/voice/**`,
/// `{prefix}/voice/{state,events,chat,audio}`). On standalone motion chassis without a voice
/// runtime, `capabilities().voice == false`.
pub struct Voice<'a>(pub(crate) &'a DosoClient);

impl Voice<'_> {
    fn build_speak_request(
        &self,
        literal_text: &str,
        options: VoiceSpeakOptions,
        request_id: Option<&str>,
    ) -> Result<rpc::VoiceSpeakRequest> {
        text(literal_text, "text")?;
        let command = self.0.command(request_id)?;
        let priority = if options.priority.trim().is_empty() {
            "normal".to_owned()
        } else {
            options.priority
        };
        let queue_policy = if options.interrupt_current {
            "replace_noncritical".to_owned()
        } else if options.queue_policy.trim().is_empty() {
            "enqueue".to_owned()
        } else {
            options.queue_policy
        };
        Ok(rpc::VoiceSpeakRequest {
            command: Some(command),
            text: literal_text.to_owned(),
            priority,
            queue_policy,
            voice_profile_id: options.voice_profile_id,
            speed: options.speed,
            pitch: options.pitch,
            volume: options.volume,
            interrupt_current: options.interrupt_current,
            wait: options.wait,
            ttl_s: options.ttl_s,
        })
    }

    /// Read the active voice runtime state (status, LLM/ASR/TTS backends, active profile, audio).
    pub async fn status(&self) -> Result<rpc::VoiceSystemStatus> {
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .status(self.0.request(rpc::Empty {}))
                .await,
        )
    }

    /// Subscribe to real-time voice agent state transitions (`IDLE`/`LISTENING`/`PROCESSING`/`SPEAKING`/`MUTED`/`INTERCOM`).
    pub async fn watch_state(&self) -> Result<tonic::Streaming<rpc::VoiceRuntimeState>> {
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .watch_state(self.0.stream_request(rpc::Empty {}))
                .await,
        )
    }

    /// Subscribe to real-time voice events (wake-word, VAD, ASR transcripts, LLM deltas, TTS playback lifecycle, barge-in).
    pub async fn watch_events(
        &self,
        filter: rpc::VoiceEventFilter,
    ) -> Result<tonic::Streaming<rpc::VoiceEvent>> {
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .watch_events(self.0.stream_request(filter))
                .await,
        )
    }

    /// Read current hardware audio & listening controls (speaker volume/mute, mic mute, listening mode, sound cues).
    pub async fn audio_control(&self) -> Result<rpc::VoiceAudioControl> {
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .get_audio_control(self.0.request(rpc::Empty {}))
                .await,
        )
    }

    /// Partially or fully update hardware audio & listening controls; returns the applied state.
    pub async fn set_audio_control(
        &self,
        patch: VoiceAudioControlPatch,
        request_id: Option<&str>,
    ) -> Result<rpc::VoiceAudioControl> {
        let command = self.0.command(request_id)?;
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .set_audio_control(self.0.request(rpc::VoiceSetAudioControlRequest {
                    command: Some(command),
                    speaker_volume: patch.speaker_volume,
                    speaker_muted: patch.speaker_muted,
                    mic_muted: patch.mic_muted,
                    listening_mode: patch.listening_mode.map(|m| m as i32),
                    sound_cues_enabled: patch.sound_cues_enabled,
                    default_speed: patch.default_speed,
                    default_pitch: patch.default_pitch,
                }))
                .await,
        )
    }

    /// Immediately stop active speech playback and cancel any in-flight generation.
    pub async fn interrupt(
        &self,
        reason: Option<&str>,
        request_id: Option<&str>,
    ) -> Result<rpc::VoiceInterruptReply> {
        self.interrupt_with(reason, Some(true), Some(true), request_id)
            .await
    }

    /// Interrupt active playback and/or generation with explicit control flags.
    pub async fn interrupt_with(
        &self,
        reason: Option<&str>,
        stop_playback: Option<bool>,
        cancel_generation: Option<bool>,
        request_id: Option<&str>,
    ) -> Result<rpc::VoiceInterruptReply> {
        let command = self.0.command(request_id)?;
        let reason = reason
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or("operator_interrupt")
            .to_owned();
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .interrupt(self.0.request(rpc::VoiceInterruptRequest {
                    command: Some(command),
                    reason,
                    stop_playback,
                    cancel_generation,
                }))
                .await,
        )
    }

    /// List available TTS voice profiles and the currently selected profile.
    pub async fn list_profiles(&self) -> Result<rpc::VoiceProfileList> {
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .list_profiles(self.0.request(rpc::Empty {}))
                .await,
        )
    }

    /// Switch the active TTS voice profile by `profile_id`.
    pub async fn switch_profile(
        &self,
        profile_id: &str,
        request_id: Option<&str>,
    ) -> Result<CommandReceipt> {
        text(profile_id, "profile_id")?;
        let command = self.0.command(request_id)?;
        let id = command.request_id.clone();
        DosoClient::receipt(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .switch_profile(self.0.request(rpc::VoiceSwitchProfileRequest {
                    command: Some(command),
                    profile_id: profile_id.to_owned(),
                }))
                .await,
            &id,
        )
    }

    /// Play literal verbatim text on the robot speaker (never invokes an LLM).
    pub async fn speak(
        &self,
        literal_text: &str,
        options: VoiceSpeakOptions,
        request_id: Option<&str>,
    ) -> Result<rpc::VoicePlayback> {
        let req = self.build_speak_request(literal_text, options, request_id)?;
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .speak(self.0.request(req))
                .await,
        )
    }

    /// Synthesize literal verbatim text into a playable audio artifact without playing on the speaker.
    pub async fn synthesize(
        &self,
        literal_text: &str,
        options: VoiceSpeakOptions,
        request_id: Option<&str>,
    ) -> Result<rpc::VoicePlayback> {
        let req = self.build_speak_request(literal_text, options, request_id)?;
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .synthesize(self.0.request(req))
                .await,
        )
    }

    /// Query the lifecycle state of a previously created playback or synthesis job.
    pub async fn playback_status(&self, playback_id: &str) -> Result<rpc::VoicePlayback> {
        text(playback_id, "playback_id")?;
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .playback_status(self.0.request(rpc::VoicePlaybackQuery {
                    playback_id: playback_id.to_owned(),
                }))
                .await,
        )
    }

    /// Interrupt / cancel a queued or currently playing speech job (empty `playback_id` cancels the active playback).
    pub async fn cancel_playback(
        &self,
        playback_id: &str,
        reason: &str,
        request_id: Option<&str>,
    ) -> Result<rpc::VoicePlayback> {
        let command = self.0.command(request_id)?;
        let reason = if reason.trim().is_empty() {
            "operator_cancelled".to_owned()
        } else {
            reason.to_owned()
        };
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .cancel_playback(self.0.request(rpc::VoicePlaybackCancelRequest {
                    command: Some(command),
                    playback_id: playback_id.trim().to_owned(),
                    reason,
                }))
                .await,
        )
    }

    /// Stream synthesized WAV/PCM audio chunks for a playback/synthesis job (`MultiReplyQuery` over Zenoh).
    pub async fn get_playback_audio(
        &self,
        playback_id: &str,
    ) -> Result<tonic::Streaming<rpc::VoiceAudioChunk>> {
        text(playback_id, "playback_id")?;
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .get_playback_audio(self.0.request(rpc::VoicePlaybackQuery {
                    playback_id: playback_id.to_owned(),
                }))
                .await,
        )
    }

    /// Download all synthesized audio chunks into a single byte buffer.
    pub async fn download_playback_audio(&self, playback_id: &str) -> Result<Vec<u8>> {
        let mut stream = self.get_playback_audio(playback_id).await?;
        let mut out = Vec::new();
        while let Some(chunk) = stream
            .message()
            .await
            .map_err(|status| Error::rpc(status, None))?
        {
            out.extend_from_slice(&chunk.data);
            if chunk.is_last {
                break;
            }
        }
        Ok(out)
    }

    /// Hot-switch a voice runtime component (`llm`, `tts`, `asr`, `realtime`).
    pub async fn switch_component(
        &self,
        component: &str,
        provider: &str,
        model: Option<&str>,
        validate: bool,
        request_id: Option<&str>,
    ) -> Result<CommandReceipt> {
        text(component, "component")?;
        text(provider, "provider")?;
        let command = self.0.command(request_id)?;
        let id = command.request_id.clone();
        DosoClient::receipt(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .switch_component(self.0.request(rpc::VoiceSwitchComponentRequest {
                    command: Some(command),
                    component: component.to_owned(),
                    provider: provider.to_owned(),
                    model: model.unwrap_or("").to_owned(),
                    validate,
                }))
                .await,
            &id,
        )
    }

    /// Hot-update the robot assistant's system prompt / persona instructions.
    pub async fn update_prompt(
        &self,
        system_prompt: &str,
        request_id: Option<&str>,
    ) -> Result<CommandReceipt> {
        text(system_prompt, "system_prompt")?;
        let command = self.0.command(request_id)?;
        let id = command.request_id.clone();
        DosoClient::receipt(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .update_prompt(self.0.request(rpc::VoiceUpdatePromptRequest {
                    command: Some(command),
                    system_prompt: system_prompt.to_owned(),
                }))
                .await,
            &id,
        )
    }

    /// Send a conversational turn to the robot's dialogue engine.
    pub async fn chat(
        &self,
        message: &str,
        thread_id: Option<&str>,
        speak_reply: bool,
        request_id: Option<&str>,
    ) -> Result<rpc::VoiceChatReply> {
        text(message, "text")?;
        let command = self.0.command(request_id)?;
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .chat(self.0.request(rpc::VoiceChatRequest {
                    command: Some(command),
                    text: message.to_owned(),
                    thread_id: thread_id.unwrap_or("").to_owned(),
                    speak_reply,
                    include_audio: false,
                }))
                .await,
        )
    }

    /// Send a conversational turn and stream reply deltas token/clause by clause.
    pub async fn chat_stream(
        &self,
        message: &str,
        thread_id: Option<&str>,
        speak_reply: bool,
        request_id: Option<&str>,
    ) -> Result<tonic::Streaming<rpc::VoiceChatChunk>> {
        text(message, "text")?;
        let command = self.0.command(request_id)?;
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .chat_stream(self.0.stream_request(rpc::VoiceChatRequest {
                    command: Some(command),
                    text: message.to_owned(),
                    thread_id: thread_id.unwrap_or("").to_owned(),
                    speak_reply,
                    include_audio: false,
                }))
                .await,
        )
    }

    /// Route a final spoken transcript to runtime task controls (`/api/runtime/voice-turn`).
    pub async fn submit_voice_turn(
        &self,
        options: VoiceTurnOptions,
        request_id: Option<&str>,
    ) -> Result<rpc::VoiceTurnReply> {
        text(&options.text, "text")?;
        let command = self.0.command(request_id)?;
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .submit_voice_turn(self.0.request(rpc::VoiceTurnRequest {
                    command: Some(command),
                    text: options.text,
                    thread_id: options.thread_id.unwrap_or_default(),
                    speak_reply: options.speak_reply,
                    asr_confidence: options.asr_confidence,
                    risk_acknowledged: options.risk_acknowledged,
                    reason: options.reason,
                }))
                .await,
        )
    }

    /// Fetch conversation history for a thread (or the latest active conversation when `thread_id` is `None`).
    pub async fn list_history(
        &self,
        thread_id: Option<&str>,
        limit: u32,
    ) -> Result<rpc::VoiceHistoryReply> {
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .list_history(self.0.request(rpc::VoiceHistoryRequest {
                    thread_id: thread_id.unwrap_or("").to_owned(),
                    limit,
                }))
                .await,
        )
    }

    /// Clear / reset conversation context for a thread (or the active thread when `thread_id` is `None`).
    pub async fn clear_thread(
        &self,
        thread_id: Option<&str>,
        request_id: Option<&str>,
    ) -> Result<CommandReceipt> {
        let command = self.0.command(request_id)?;
        let id = command.request_id.clone();
        DosoClient::receipt(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .clear_thread(self.0.request(rpc::VoiceClearThreadRequest {
                    command: Some(command),
                    thread_id: thread_id.unwrap_or("").to_owned(),
                }))
                .await,
            &id,
        )
    }

    /// Open a real-time bidirectional audio stream (intercom speaker playback, mic monitor, remote ASR input, or full-duplex call).
    pub async fn open_audio_stream(
        &self,
        mode: rpc::VoiceAudioStreamMode,
        codec: rpc::VoiceAudioCodec,
        sample_rate_hz: u32,
        channels: u32,
        thread_id: Option<&str>,
    ) -> Result<VoiceAudioSession> {
        if mode == rpc::VoiceAudioStreamMode::Unspecified {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "audio stream mode must be specified",
            ));
        }
        let sample_rate_hz = if sample_rate_hz == 0 {
            16_000
        } else {
            sample_rate_hz
        };
        let channels = if channels == 0 { 1 } else { channels };
        let codec = if codec == rpc::VoiceAudioCodec::Unspecified {
            rpc::VoiceAudioCodec::PcmS16le
        } else {
            codec
        };
        let (sender, receiver) = mpsc::channel(64);
        sender
            .send(rpc::VoiceAudioFrame {
                seq: 0,
                timestamp_us: VoiceAudioSession::now_us(),
                codec: codec as i32,
                sample_rate_hz,
                channels,
                mode: mode as i32,
                thread_id: thread_id.unwrap_or("").to_owned(),
                ..Default::default()
            })
            .await
            .map_err(|_| {
                Error::new(
                    ErrorKind::Transport,
                    "failed initializing voice audio stream",
                )
            })?;
        let inbound = tokio::time::timeout(self.0.timeout, async {
            DosoClient::read(
                rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                    .audio_stream(self.0.stream_request(ReceiverStream::new(receiver)))
                    .await,
            )
        })
        .await
        .map_err(|_| Error::timeout())??;
        Ok(VoiceAudioSession {
            sender,
            inbound,
            codec,
            sample_rate_hz,
            channels,
            seq: 0,
        })
    }

    /// List onboard audio input/output devices and AEC / full-duplex readiness.
    pub async fn list_audio_devices(&self) -> Result<rpc::VoiceAudioDeviceList> {
        DosoClient::read(
            rpc::voice_client::VoiceClient::new(self.0.channel.clone())
                .list_audio_devices(self.0.request(rpc::Empty {}))
                .await,
        )
    }
}
