#ifndef DOSO_SDK_FFI_H
#define DOSO_SDK_FFI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct DosoRobot DosoRobot;
typedef struct DosoTeleop DosoTeleop;
typedef struct DosoLowLevel DosoLowLevel;
typedef struct DosoTelemetry DosoTelemetry;
typedef struct DosoVoiceEvents DosoVoiceEvents;
typedef struct DosoVoiceAudio DosoVoiceAudio;
typedef struct DosoMockServer DosoMockServer;

typedef struct DosoConnectOptions {
  const char* api_key;      /* optional, NULL or empty for none */
  const char* tls_ca_pem;   /* optional PEM CA bundle, NULL or empty for none */
  const char* zenoh_prefix; /* optional Zenoh keyspace prefix, NULL or empty for URI/default */
  uint32_t timeout_ms;      /* 0 for default (10000 ms) */
  uint32_t _pad;
} DosoConnectOptions;

typedef struct DosoCapabilities {
  uint8_t motion;
  uint8_t low_level;
  uint8_t observations;
  uint8_t navigation;
  uint8_t maps;
  uint8_t localization;
  uint8_t tasks;
  uint8_t board_b_autonomy;
  uint8_t voice;
} DosoCapabilities;

typedef struct DosoBodyControlStatus {
  int32_t body_kind;
  int32_t body_transition;
  int32_t source_owner;
  uint8_t motor_output_enabled;
  uint8_t critical_motor_fault;
  uint8_t grpc_lease_active;
  uint8_t source_ready_for_walk;
  uint32_t lease_remaining_ms;
  uint32_t _pad;
  uint64_t last_accepted_sequence;
  uint64_t accepted_count;
  uint64_t rejected_count;
} DosoBodyControlStatus;

typedef struct DosoBodyHeightStatus {
  uint8_t supported;
  uint8_t _pad[7];
  double current_height_m;
  double target_height_m;
  double min_height_m;
  double max_height_m;
  double rate_mps;
} DosoBodyHeightStatus;

typedef struct DosoImuSnapshot {
  uint8_t available;
  uint8_t fresh;
  uint8_t stream_active;
  uint8_t _pad[5];
  double age_ms;
  double gyro_rad_s[3];
  double accel_m_s2[3];
  double quat_wxyz[4];
  int64_t source_elapsed_ns;
} DosoImuSnapshot;

typedef struct DosoJointsSnapshot {
  uint8_t available;
  uint8_t complete;
  uint8_t fresh;
  uint8_t stream_active;
  uint16_t valid_mask;
  uint16_t _pad;
  double age_ms;
  double q[16];
  double dq[16];
  double tau[16];
  uint32_t status_code[16];
  int64_t source_elapsed_ns;
} DosoJointsSnapshot;

typedef struct DosoMotorInfo {
  uint32_t id;
  uint8_t online;
  uint8_t _pad[3];
  uint32_t status_code;
  uint32_t error_count;
  double temperature_c;
} DosoMotorInfo;

typedef struct DosoMotorsSnapshot {
  uint32_t count;
  uint32_t _pad;
  DosoMotorInfo motors[16];
} DosoMotorsSnapshot;

typedef struct DosoJointCmd {
  double q;
  double dq;
  double kp;
  double kd;
  double tau;
} DosoJointCmd;

typedef struct DosoControllerSnapshot {
  int32_t mode;
  uint8_t active;
  uint8_t motor_output_enabled;
  uint8_t fresh;
  uint8_t remote_active;
  uint64_t last_sequence;
  uint32_t joint_count;
  uint32_t remote_buttons;
  double remote_lx;
  double remote_ly;
  double remote_rx;
  double remote_ry;
} DosoControllerSnapshot;

#define DOSO_VOICE_LISTENING_DISABLED 1
#define DOSO_VOICE_LISTENING_WAKE_WORD 2
#define DOSO_VOICE_LISTENING_CONTINUOUS 3
#define DOSO_VOICE_LISTENING_FULL_DUPLEX 4
#define DOSO_VOICE_LISTENING_PUSH_TO_TALK 5

#define DOSO_VOICE_CODEC_PCM_S16LE 1
#define DOSO_VOICE_CODEC_OPUS 2
#define DOSO_VOICE_CODEC_WAV 3

#define DOSO_VOICE_STREAM_INTERCOM_PLAY 1
#define DOSO_VOICE_STREAM_MONITOR_MIC 2
#define DOSO_VOICE_STREAM_REMOTE_INPUT 3
#define DOSO_VOICE_STREAM_FULL_DUPLEX 4

typedef struct DosoVoiceSpeakOptions {
  const char* priority;         /* optional: "normal" or "safety" */
  const char* queue_policy;     /* optional: "enqueue" or "replace_noncritical" */
  const char* voice_profile_id; /* optional: empty/NULL uses active profile */
  double speed;
  double pitch;
  double volume;
  uint8_t has_speed;
  uint8_t has_pitch;
  uint8_t has_volume;
  uint8_t interrupt_current;
  uint8_t wait;
  uint8_t _pad[3];
  uint32_t ttl_s;
  uint32_t _pad2;
} DosoVoiceSpeakOptions;

typedef struct DosoVoiceAudioControl {
  double speaker_volume;
  double default_speed;
  double default_pitch;
  int32_t listening_mode;
  uint8_t speaker_muted;
  uint8_t mic_muted;
  uint8_t sound_cues_enabled;
  uint8_t full_duplex_active;
} DosoVoiceAudioControl;

typedef struct DosoVoiceAudioControlPatch {
  double speaker_volume;
  double default_speed;
  double default_pitch;
  int32_t listening_mode;
  uint8_t has_speaker_volume;
  uint8_t has_speaker_muted;
  uint8_t speaker_muted;
  uint8_t has_mic_muted;
  uint8_t mic_muted;
  uint8_t has_listening_mode;
  uint8_t has_sound_cues_enabled;
  uint8_t sound_cues_enabled;
  uint8_t has_default_speed;
  uint8_t has_default_pitch;
  uint8_t _pad[2];
} DosoVoiceAudioControlPatch;

/* Thread-local error message from the last failed call on the current thread. */
size_t doso_last_error(char* buf, size_t cap);

/* Connection & Identity */
DosoRobot* doso_robot_connect(const char* endpoint, const char* api_key, uint32_t timeout_ms);
DosoRobot* doso_robot_connect_with_tls(const char* endpoint, const char* api_key,
                                       uint32_t timeout_ms, const char* tls_ca_pem);
DosoRobot* doso_robot_connect_ex(const char* endpoint, const DosoConnectOptions* options);
int32_t doso_robot_reconnect(DosoRobot* robot);
void doso_robot_free(DosoRobot* robot);
int32_t doso_robot_ping(const DosoRobot* robot);
int32_t doso_robot_is_zenoh(const DosoRobot* robot);
size_t doso_robot_zenoh_prefix(const DosoRobot* robot, char* buf, size_t cap);
size_t doso_robot_id(const DosoRobot* robot, char* buf, size_t cap);
size_t doso_firmware_version(const DosoRobot* robot, char* buf, size_t cap);
size_t doso_robot_version(const DosoRobot* robot, char* buf, size_t cap);
size_t doso_low_level_endpoint(const DosoRobot* robot, char* buf, size_t cap);
int32_t doso_robot_capabilities(const DosoRobot* robot, DosoCapabilities* out_caps);

/* Sport / Posture / Fault / Profile */
int32_t doso_sport_enable_motors(const DosoRobot* robot);
int32_t doso_sport_disable_motors(const DosoRobot* robot);
int32_t doso_sport_stand_up(const DosoRobot* robot);
int32_t doso_sport_stand_down(const DosoRobot* robot);
int32_t doso_sport_damp(const DosoRobot* robot);
int32_t doso_sport_stop(const DosoRobot* robot);
int32_t doso_sport_switch_profile(const DosoRobot* robot, const char* name);
int32_t doso_sport_play_gesture(const DosoRobot* robot, const char* name);
int32_t doso_sport_clear_motor_fault(const DosoRobot* robot);
int32_t doso_sport_clear_joint_fault(const DosoRobot* robot, uint32_t joint_id);
int32_t doso_sport_control_status(const DosoRobot* robot, DosoBodyControlStatus* out_status);
int32_t doso_sport_current_profile(const DosoRobot* robot, char* buf, size_t cap);
int32_t doso_sport_list_profiles(const DosoRobot* robot, char* buf, size_t cap);
int32_t doso_sport_list_gestures(const DosoRobot* robot, char* buf, size_t cap);
#define DOSO_SPEED_MODE_NORMAL 0
#define DOSO_SPEED_MODE_HIGH 1

int32_t doso_sport_speed_mode(const DosoRobot* robot, int32_t* out_mode);
int32_t doso_sport_set_speed_mode(const DosoRobot* robot, int32_t mode, int32_t* out_mode);
int32_t doso_sport_body_height_status(const DosoRobot* robot, DosoBodyHeightStatus* out_status);
int32_t doso_sport_set_body_height(const DosoRobot* robot, double height_m,
                                   DosoBodyHeightStatus* out_status);
int32_t doso_sport_recovery_status_json(const DosoRobot* robot, char* buf, size_t cap);
int32_t doso_sport_recovery_enter_json(const DosoRobot* robot, const char* operation_id,
                                       char* buf, size_t cap);
int32_t doso_sport_recovery_enable_json(const DosoRobot* robot, const char* session_token,
                                        char* buf, size_t cap);
int32_t doso_sport_recovery_heartbeat_json(const DosoRobot* robot, const char* session_token,
                                           char* buf, size_t cap);
int32_t doso_sport_recovery_start_json(const DosoRobot* robot, const char* operation_id,
                                       const char* session_token, char* buf, size_t cap);
int32_t doso_sport_recovery_cancel_json(const DosoRobot* robot, const char* operation_id,
                                        const char* session_token, char* buf, size_t cap);
int32_t doso_sport_recovery_exit_json(const DosoRobot* robot, const char* session_token,
                                      char* buf, size_t cap);

/* Observations: Managed Telemetry Streams + One-Shot Diagnostics */
DosoTelemetry* doso_observations_start_telemetry(const DosoRobot* robot, uint8_t imu,
                                                 uint8_t joints, uint32_t stale_after_ms);
int32_t doso_observations_latest_imu(const DosoTelemetry* telemetry, DosoImuSnapshot* out_imu);
int32_t doso_observations_latest_joints(const DosoTelemetry* telemetry,
                                        DosoJointsSnapshot* out_joints);
void doso_observations_stop_telemetry(DosoTelemetry* telemetry);
int32_t doso_observations_motors(const DosoRobot* robot, DosoMotorsSnapshot* out_motors);
int32_t doso_observations_motor_voltages(const DosoRobot* robot, double* out_volts16,
                                         uint32_t* out_count);

/* Teleop / Control Lease Session */
DosoTeleop* doso_teleop_take_control(const DosoRobot* robot);
int32_t doso_teleop_send_velocity(DosoTeleop* teleop, double vx_mps, double vy_mps, double yaw_rps,
                                    uint8_t deadman);
int32_t doso_teleop_publish_velocity(DosoTeleop* teleop, double vx_mps, double vy_mps, double yaw_rps,
                                       uint8_t deadman);
int32_t doso_teleop_release(DosoTeleop* teleop);
void doso_teleop_free(DosoTeleop* teleop);

/* Low-Level 16-axis MIT RL Control */
DosoLowLevel* doso_low_level_enter(const DosoRobot* robot);
int32_t doso_low_level_enable(DosoLowLevel* session);
int32_t doso_low_level_disable(DosoLowLevel* session);
int32_t doso_low_level_publish_joints16(DosoLowLevel* session, const DosoJointCmd* joints16);
int32_t doso_low_level_get_state(const DosoLowLevel* session, DosoControllerSnapshot* out_state);
int32_t doso_low_level_close(DosoLowLevel* session);
void doso_low_level_free(DosoLowLevel* session);

/* Navigation */
int32_t doso_nav_go_to(const DosoRobot* robot, double x, double y, double z, double yaw,
                       char* task_id_buf, size_t task_id_cap);
int32_t doso_nav_cancel(const DosoRobot* robot, const char* task_id, const char* reason);

/* Voice & Dialogue Management (doso.v1.Voice -> native Zenoh AskMe) */
int32_t doso_voice_status_json(const DosoRobot* robot, char* buf, size_t cap);
int32_t doso_voice_profiles_json(const DosoRobot* robot, char* buf, size_t cap);
int32_t doso_voice_switch_profile(const DosoRobot* robot, const char* profile_id);
int32_t doso_voice_speak(const DosoRobot* robot, const char* text, const char* priority,
                         const char* queue_policy, const char* voice_profile_id,
                         char* playback_id_buf, size_t playback_id_cap);
int32_t doso_voice_speak_ex(const DosoRobot* robot, const char* text,
                            const DosoVoiceSpeakOptions* opts, char* playback_id_buf,
                            size_t playback_id_cap);
int32_t doso_voice_synthesize(const DosoRobot* robot, const char* text,
                              const DosoVoiceSpeakOptions* opts, char* playback_id_buf,
                              size_t playback_id_cap);
int32_t doso_voice_download_audio(const DosoRobot* robot, const char* playback_id, uint8_t* out_buf,
                                  size_t cap, size_t* out_len);
int32_t doso_voice_playback_status_json(const DosoRobot* robot, const char* playback_id,
                                        char* buf, size_t cap);
int32_t doso_voice_cancel_playback(const DosoRobot* robot, const char* playback_id,
                                   const char* reason);
int32_t doso_voice_get_audio_control(const DosoRobot* robot, DosoVoiceAudioControl* out_ctrl);
int32_t doso_voice_set_audio_control(const DosoRobot* robot,
                                     const DosoVoiceAudioControlPatch* patch,
                                     DosoVoiceAudioControl* out_ctrl);
int32_t doso_voice_interrupt(const DosoRobot* robot, const char* reason, uint8_t stop_playback,
                             uint8_t cancel_generation);
int32_t doso_voice_switch_component(const DosoRobot* robot, const char* component,
                                    const char* provider, const char* model, uint8_t validate);
int32_t doso_voice_update_prompt(const DosoRobot* robot, const char* system_prompt);
int32_t doso_voice_chat_json(const DosoRobot* robot, const char* text, const char* thread_id,
                             uint8_t speak_reply, char* buf, size_t cap);
int32_t doso_voice_submit_turn_json(const DosoRobot* robot, const char* text, const char* thread_id,
                                    uint8_t speak_reply, uint8_t risk_acknowledged, char* buf,
                                    size_t cap);
int32_t doso_voice_history_json(const DosoRobot* robot, const char* thread_id, uint32_t limit,
                                char* buf, size_t cap);
int32_t doso_voice_clear_thread(const DosoRobot* robot, const char* thread_id);
int32_t doso_voice_devices_json(const DosoRobot* robot, char* buf, size_t cap);

/* Real-Time Voice Events & State Subscription */
DosoVoiceEvents* doso_voice_events_start(const DosoRobot* robot, uint8_t include_partials,
                                         uint8_t include_audio_levels, const char* thread_id);
int32_t doso_voice_events_poll_json(DosoVoiceEvents* events, char* buf, size_t cap);
int32_t doso_voice_events_latest_state_json(const DosoVoiceEvents* events, char* buf, size_t cap);
void doso_voice_events_stop(DosoVoiceEvents* events);

/* Real-Time Bidirectional Audio / Intercom Stream */
DosoVoiceAudio* doso_voice_audio_open(const DosoRobot* robot, int32_t mode, int32_t codec,
                                      uint32_t sample_rate_hz, uint32_t channels,
                                      const char* thread_id);
int32_t doso_voice_audio_push(DosoVoiceAudio* audio, const uint8_t* data, size_t len);
int32_t doso_voice_audio_finish_utterance(DosoVoiceAudio* audio);
int32_t doso_voice_audio_poll(DosoVoiceAudio* audio, uint8_t* out_buf, size_t cap, size_t* out_len);
void doso_voice_audio_close(DosoVoiceAudio* audio);

/* Optional test mock servers (available when built with `test-mock` feature). */
DosoMockServer* doso_test_mock_server_start(char* endpoint_buf, size_t endpoint_cap);
DosoMockServer* doso_test_mock_zenoh_server_start(char* endpoint_buf, size_t endpoint_cap);
DosoMockServer* doso_test_mock_zenoh_server_start_with_prefix(const char* prefix,
                                                              char* endpoint_buf,
                                                              size_t endpoint_cap);
uint64_t doso_test_mock_server_writes(const DosoMockServer* server);
void doso_test_mock_server_stop(DosoMockServer* server);

#ifdef __cplusplus
}
#endif

#endif /* DOSO_SDK_FFI_H */
