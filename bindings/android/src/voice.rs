use doso_sdk::{
    Config, DosoClient, VoiceAudioCodec, VoiceAudioControlPatch, VoiceAudioFrame,
    VoiceAudioStreamMode, VoiceEventFilter, VoiceListeningMode, VoiceSpeakOptions,
};
use jni::objects::{JByteArray, JObject, JString};
use jni::sys::{jboolean, jbyteArray, jdouble, jint, jlong, jstring, JNI_FALSE, JNI_TRUE};
use jni::JNIEnv;
use std::collections::{HashMap, VecDeque};
use std::ptr;
use std::sync::atomic::{AtomicI64, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use tokio::runtime::Runtime;
use tokio::sync::mpsc;
use tokio::task::JoinHandle;

static VOICE_SESSIONS: OnceLock<Mutex<HashMap<i64, Arc<VoiceSession>>>> = OnceLock::new();
static NEXT_VOICE_HANDLE: AtomicI64 = AtomicI64::new(1);

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

fn voice_sessions() -> &'static Mutex<HashMap<i64, Arc<VoiceSession>>> {
    VOICE_SESSIONS.get_or_init(|| Mutex::new(HashMap::new()))
}

struct AudioHandle {
    sender: mpsc::Sender<VoiceAudioFrame>,
    inbound: Arc<Mutex<VecDeque<Vec<u8>>>>,
    reader: JoinHandle<()>,
    codec: i32,
    sample_rate_hz: u32,
    channels: u32,
    seq: AtomicU32,
}

struct VoiceSession {
    runtime: Runtime,
    client: DosoClient,
    events: Arc<Mutex<VecDeque<String>>>,
    latest_state: Arc<Mutex<Option<String>>>,
    event_tasks: Mutex<Vec<JoinHandle<()>>>,
    audio: Mutex<Option<AudioHandle>>,
}

impl VoiceSession {
    fn shutdown(self) {
        for task in lock(&self.event_tasks).drain(..) {
            task.abort();
        }
        if let Some(audio) = lock(&self.audio).take() {
            audio.reader.abort();
        }
        drop(self.client);
        self.runtime.shutdown_timeout(Duration::from_millis(300));
    }
}

fn json_quote(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn opt_jstring(env: &mut JNIEnv, value: JString) -> Option<String> {
    if value.is_null() {
        return None;
    }
    env.get_string(&value)
        .ok()
        .map(String::from)
        .filter(|s| !s.is_empty())
}

fn to_jstring(env: &JNIEnv, value: &str) -> jstring {
    match env.new_string(value) {
        Ok(s) => s.into_raw(),
        Err(_) => ptr::null_mut(),
    }
}

fn format_event_json(ev: &doso_sdk::VoiceEvent) -> String {
    use doso_sdk::rpc::voice_event::Payload;
    let (kind, body) = match &ev.payload {
        Some(Payload::Wake(w)) => (
            "wake",
            format!(
                "{{\"keyword\":{},\"confidence\":{},\"source\":{}}}",
                json_quote(&w.keyword),
                w.confidence,
                json_quote(&w.source)
            ),
        ),
        Some(Payload::Vad(v)) => (
            "vad",
            format!(
                "{{\"speech_active\":{},\"rms_db\":{}}}",
                v.speech_active, v.rms_db
            ),
        ),
        Some(Payload::Transcript(t)) => (
            "transcript",
            format!(
                "{{\"text\":{},\"is_final\":{},\"confidence\":{},\"language\":{},\"provider\":{}}}",
                json_quote(&t.text),
                t.is_final,
                t.confidence,
                json_quote(&t.language),
                json_quote(&t.provider)
            ),
        ),
        Some(Payload::Assistant(a)) => (
            "assistant",
            format!(
                "{{\"text\":{},\"is_final\":{},\"provider\":{},\"model\":{}}}",
                json_quote(&a.text),
                a.is_final,
                json_quote(&a.provider),
                json_quote(&a.model)
            ),
        ),
        Some(Payload::Playback(p)) => (
            "playback",
            format!(
                "{{\"playback_id\":{},\"state\":{},\"playback_state\":{},\"message\":{}}}",
                json_quote(&p.playback_id),
                json_quote(&p.state),
                p.playback_state,
                json_quote(&p.message)
            ),
        ),
        Some(Payload::BargeIn(b)) => (
            "barge_in",
            format!(
                "{{\"stage\":{},\"reason\":{},\"playback_resumed\":{}}}",
                json_quote(&b.stage),
                json_quote(&b.reason),
                b.playback_resumed
            ),
        ),
        Some(Payload::Error(e)) => (
            "error",
            format!(
                "{{\"code\":{},\"message\":{},\"stage\":{}}}",
                json_quote(&e.code),
                json_quote(&e.message),
                json_quote(&e.stage)
            ),
        ),
        None => ("unknown", "{}".to_owned()),
    };
    format!(
        "{{\"seq\":{},\"timestamp_ns\":{},\"voice_turn_id\":{},\"thread_id\":{},\"kind\":{},\"payload\":{}}}",
        ev.seq,
        ev.timestamp_ns,
        json_quote(&ev.voice_turn_id),
        json_quote(&ev.thread_id),
        json_quote(kind),
        body
    )
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_connect(
    mut env: JNIEnv,
    _owner: JObject,
    endpoint: JString,
    api_key: JString,
) -> jlong {
    let Some(endpoint) = opt_jstring(&mut env, endpoint) else {
        let _ = env.throw_new("java/lang/IllegalArgumentException", "endpoint is required");
        return 0;
    };
    let api_key = opt_jstring(&mut env, api_key);
    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .thread_name("doso-voice-jni")
        .enable_all()
        .build()
    {
        Ok(rt) => rt,
        Err(err) => {
            let _ = env.throw_new("java/lang/IllegalStateException", err.to_string());
            return 0;
        }
    };
    let mut cfg = Config::new(endpoint);
    cfg.api_key = api_key;
    cfg.timeout = Duration::from_secs(10);
    let client = match runtime.block_on(DosoClient::with_config(cfg)) {
        Ok(c) => c,
        Err(err) => {
            runtime.shutdown_timeout(Duration::from_millis(200));
            let _ = env.throw_new("java/lang/IllegalStateException", err.to_string());
            return 0;
        }
    };
    let handle = NEXT_VOICE_HANDLE.fetch_add(1, Ordering::Relaxed);
    let session = Arc::new(VoiceSession {
        runtime,
        client,
        events: Arc::new(Mutex::new(VecDeque::with_capacity(256))),
        latest_state: Arc::new(Mutex::new(None)),
        event_tasks: Mutex::new(Vec::new()),
        audio: Mutex::new(None),
    });
    lock(voice_sessions()).insert(handle, session);
    handle
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_disconnect(
    _env: JNIEnv,
    _owner: JObject,
    handle: jlong,
) {
    if let Some(session) = lock(voice_sessions()).remove(&handle) {
        if let Ok(owned) = Arc::try_unwrap(session) {
            std::thread::spawn(move || owned.shutdown());
        }
    }
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_statusJson(
    env: JNIEnv,
    _owner: JObject,
    handle: jlong,
) -> jstring {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return ptr::null_mut();
    };
    let Ok(st) = session.runtime.block_on(session.client.voice().status()) else {
        return ptr::null_mut();
    };
    let json = format!(
        "{{\"status\":{},\"service\":{},\"active_profile\":{},\"llm_provider\":{},\"llm_model\":{},\"asr_provider\":{},\"tts_provider\":{},\"agent_state\":{}}}",
        json_quote(&st.status),
        json_quote(&st.service),
        json_quote(&st.active_profile),
        json_quote(&st.llm_provider),
        json_quote(&st.llm_model),
        json_quote(&st.asr_provider),
        json_quote(&st.tts_provider),
        st.agent_state
    );
    to_jstring(&env, &json)
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_speak(
    mut env: JNIEnv,
    _owner: JObject,
    handle: jlong,
    text: JString,
    interrupt: jboolean,
) -> jstring {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return ptr::null_mut();
    };
    let Some(text) = opt_jstring(&mut env, text) else {
        return ptr::null_mut();
    };
    let mut opts = VoiceSpeakOptions::new();
    if interrupt != JNI_FALSE {
        opts = opts.interrupt();
    }
    match session
        .runtime
        .block_on(session.client.voice().speak(&text, opts, None))
    {
        Ok(pb) => to_jstring(&env, &pb.playback_id),
        Err(_) => ptr::null_mut(),
    }
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_interrupt(
    mut env: JNIEnv,
    _owner: JObject,
    handle: jlong,
    reason: JString,
) -> jboolean {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return JNI_FALSE;
    };
    let reason = opt_jstring(&mut env, reason);
    match session
        .runtime
        .block_on(session.client.voice().interrupt(reason.as_deref(), None))
    {
        Ok(reply) if reply.accepted => JNI_TRUE,
        _ => JNI_FALSE,
    }
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_setAudioControl(
    _env: JNIEnv,
    _owner: JObject,
    handle: jlong,
    volume: jdouble,
    has_volume: jboolean,
    mic_muted: jboolean,
    has_mic_muted: jboolean,
    listening_mode: jint,
    has_listening_mode: jboolean,
) -> jboolean {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return JNI_FALSE;
    };
    let mut patch = VoiceAudioControlPatch::new();
    if has_volume != JNI_FALSE {
        patch.speaker_volume = Some(volume);
    }
    if has_mic_muted != JNI_FALSE {
        patch.mic_muted = Some(mic_muted != JNI_FALSE);
    }
    if has_listening_mode != JNI_FALSE {
        let Ok(mode) = VoiceListeningMode::try_from(listening_mode) else {
            return JNI_FALSE;
        };
        patch.listening_mode = Some(mode);
    }
    match session
        .runtime
        .block_on(session.client.voice().set_audio_control(patch, None))
    {
        Ok(_) => JNI_TRUE,
        Err(_) => JNI_FALSE,
    }
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_chatJson(
    mut env: JNIEnv,
    _owner: JObject,
    handle: jlong,
    text: JString,
    thread_id: JString,
    speak_reply: jboolean,
) -> jstring {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return ptr::null_mut();
    };
    let Some(text) = opt_jstring(&mut env, text) else {
        return ptr::null_mut();
    };
    let thread_id = opt_jstring(&mut env, thread_id);
    let Ok(reply) = session.runtime.block_on(session.client.voice().chat(
        &text,
        thread_id.as_deref(),
        speak_reply != JNI_FALSE,
        None,
    )) else {
        return ptr::null_mut();
    };
    let json = format!(
        "{{\"reply_text\":{},\"thread_id\":{},\"turn_id\":{},\"latency_ms\":{},\"spoken\":{},\"playback_id\":{}}}",
        json_quote(&reply.reply_text),
        json_quote(&reply.thread_id),
        json_quote(&reply.turn_id),
        reply.latency_ms,
        reply.spoken,
        json_quote(&reply.playback_id),
    );
    to_jstring(&env, &json)
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_startEvents(
    _env: JNIEnv,
    _owner: JObject,
    handle: jlong,
    include_partials: jboolean,
) -> jboolean {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return JNI_FALSE;
    };
    let filter = VoiceEventFilter {
        include_partials: include_partials != JNI_FALSE,
        include_audio_levels: false,
        thread_id: String::new(),
    };
    let Ok(mut ev_stream) = session
        .runtime
        .block_on(session.client.voice().watch_events(filter))
    else {
        return JNI_FALSE;
    };
    let state_stream = session
        .runtime
        .block_on(session.client.voice().watch_state())
        .ok();
    let mut tasks = lock(&session.event_tasks);
    for t in tasks.drain(..) {
        t.abort();
    }
    let ev_q = Arc::clone(&session.events);
    tasks.push(session.runtime.spawn(async move {
        while let Ok(Some(ev)) = ev_stream.message().await {
            let json = format_event_json(&ev);
            let mut q = lock(&ev_q);
            if q.len() >= 256 {
                q.pop_front();
            }
            q.push_back(json);
        }
    }));
    if let Some(mut st_stream) = state_stream {
        let st_slot = Arc::clone(&session.latest_state);
        tasks.push(session.runtime.spawn(async move {
            while let Ok(Some(st)) = st_stream.message().await {
                let json = format!(
                    "{{\"agent_state\":{},\"active_playback_id\":{},\"active_thread_id\":{},\"timestamp_ns\":{}}}",
                    st.agent_state,
                    json_quote(&st.active_playback_id),
                    json_quote(&st.active_thread_id),
                    st.timestamp_ns,
                );
                *lock(&st_slot) = Some(json);
            }
        }));
    }
    JNI_TRUE
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_pollEventJson(
    env: JNIEnv,
    _owner: JObject,
    handle: jlong,
) -> jstring {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return ptr::null_mut();
    };
    let item = lock(&session.events).pop_front();
    match item {
        Some(json) => to_jstring(&env, &json),
        None => ptr::null_mut(),
    }
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_latestStateJson(
    env: JNIEnv,
    _owner: JObject,
    handle: jlong,
) -> jstring {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return ptr::null_mut();
    };
    let item = lock(&session.latest_state).clone();
    match item {
        Some(json) => to_jstring(&env, &json),
        None => ptr::null_mut(),
    }
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_openAudio(
    _env: JNIEnv,
    _owner: JObject,
    handle: jlong,
    mode: jint,
    codec: jint,
    sample_rate_hz: jint,
    channels: jint,
) -> jboolean {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return JNI_FALSE;
    };
    let Ok(mode_enum) = VoiceAudioStreamMode::try_from(mode) else {
        return JNI_FALSE;
    };
    let Ok(codec_enum) = VoiceAudioCodec::try_from(codec) else {
        return JNI_FALSE;
    };
    let sr = if sample_rate_hz <= 0 {
        16_000
    } else {
        sample_rate_hz as u32
    };
    let ch = if channels <= 0 { 1 } else { channels as u32 };
    let Ok(stream_session) = session.runtime.block_on(
        session
            .client
            .voice()
            .open_audio_stream(mode_enum, codec_enum, sr, ch, None),
    ) else {
        return JNI_FALSE;
    };
    let (sender, mut inbound_stream) = stream_session.into_parts();
    let inbound = Arc::new(Mutex::new(VecDeque::with_capacity(64)));
    let in_q = Arc::clone(&inbound);
    let reader = session.runtime.spawn(async move {
        while let Ok(Some(frame)) = inbound_stream.message().await {
            if !frame.data.is_empty() {
                let mut q = lock(&in_q);
                if q.len() >= 64 {
                    q.pop_front();
                }
                q.push_back(frame.data);
            }
        }
    });
    let mut slot = lock(&session.audio);
    if let Some(prev) = slot.take() {
        prev.reader.abort();
    }
    *slot = Some(AudioHandle {
        sender,
        inbound,
        reader,
        codec: codec_enum as i32,
        sample_rate_hz: sr,
        channels: ch,
        seq: AtomicU32::new(0),
    });
    JNI_TRUE
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_pushAudio(
    env: JNIEnv,
    _owner: JObject,
    handle: jlong,
    pcm: JByteArray,
) -> jboolean {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return JNI_FALSE;
    };
    let Ok(bytes) = env.convert_byte_array(pcm) else {
        return JNI_FALSE;
    };
    if bytes.is_empty() {
        return JNI_FALSE;
    }
    let slot = lock(&session.audio);
    let Some(audio) = slot.as_ref() else {
        return JNI_FALSE;
    };
    let seq = audio.seq.fetch_add(1, Ordering::Relaxed).wrapping_add(1);
    let ts_us = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_micros() as u64)
        .unwrap_or(0);
    let frame = VoiceAudioFrame {
        seq,
        timestamp_us: ts_us,
        codec: audio.codec,
        sample_rate_hz: audio.sample_rate_hz,
        channels: audio.channels,
        data: bytes,
        ..Default::default()
    };
    if audio.sender.try_send(frame).is_ok() {
        JNI_TRUE
    } else {
        JNI_FALSE
    }
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_pollAudio(
    env: JNIEnv,
    _owner: JObject,
    handle: jlong,
) -> jbyteArray {
    let Some(session) = lock(voice_sessions()).get(&handle).cloned() else {
        return ptr::null_mut();
    };
    let frame = lock(&session.audio)
        .as_ref()
        .and_then(|a| lock(&a.inbound).pop_front());
    let Some(bytes) = frame else {
        return ptr::null_mut();
    };
    match env.byte_array_from_slice(&bytes) {
        Ok(arr) => arr.into_raw(),
        Err(_) => ptr::null_mut(),
    }
}

#[no_mangle]
pub extern "system" fn Java_expo_modules_dosovoice_NativeVoice_closeAudio(
    _env: JNIEnv,
    _owner: JObject,
    handle: jlong,
) {
    if let Some(session) = lock(voice_sessions()).get(&handle).cloned() {
        if let Some(prev) = lock(&session.audio).take() {
            prev.reader.abort();
        }
    }
}
