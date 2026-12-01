#include "doso/robot_client.hpp"

#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <thread>

int main() {
  const auto& api = doso::detail::FfiApi::instance();
  auto start_fn = api.optional_symbol<decltype(&doso_test_mock_server_start)>(
      "doso_test_mock_server_start");
  auto writes_fn = api.optional_symbol<decltype(&doso_test_mock_server_writes)>(
      "doso_test_mock_server_writes");
  auto stop_fn = api.optional_symbol<decltype(&doso_test_mock_server_stop)>(
      "doso_test_mock_server_stop");
  assert(start_fn && writes_fn && stop_fn);

  char endpoint[128]{};
  DosoMockServer* mock = start_fn(endpoint, sizeof(endpoint));
  assert(mock != nullptr);

  auto robot = doso::RobotClient::connect(endpoint, "", 3000);
  assert(!robot.is_zenoh());
  assert(robot.zenoh_prefix().empty());
  robot.ping();
  robot.reconnect();
  robot.ping();
  assert(robot.firmware_version() == "doso-ffi-test");
  assert(robot.robot_id() == "8f7e1c62-0a4d-4b89-96e2-6c47b03db1a5");

  const auto caps = robot.capabilities();
  assert(caps.motion);
  assert(caps.low_level);
  assert(caps.observations);
  assert(caps.board_b_autonomy);
  assert(caps.voice);

  const std::string voice_status = robot.voice().status_json();
  assert(voice_status.find("\"service\":\"askme\"") != std::string::npos);
  const std::string voice_profiles = robot.voice().profiles_json();
  assert(voice_profiles.find("\"active_profile\":\"patrol_default\"") != std::string::npos);
  robot.voice().switch_profile("patrol_default");
  const std::string pb_id = robot.voice().speak("系统自检通过");
  assert(pb_id == "pb-mock-1");
  const std::string pb_state = robot.voice().playback_status_json(pb_id);
  assert(pb_state.find("\"state\":\"completed\"") != std::string::npos);
  robot.voice().cancel_playback(pb_id, "test");
  robot.voice().switch_component("llm", "deepseek", "deepseek-v4-flash", false);
  robot.voice().update_prompt("你是小算机器狗。");
  const std::string chat_resp = robot.voice().chat_json("你好");
  assert(chat_resp.find("收到: 你好") != std::string::npos);

  const auto ctrl_status = robot.sport().control_status();
  assert(ctrl_status.body_kind == 1);  // Grounded
  assert(!ctrl_status.motor_output_enabled);
  assert(ctrl_status.accepted_count == 11);

  assert(robot.sport().current_profile() == "flat");
  const auto profiles = robot.sport().list_profiles();
  assert(profiles.size() == 2 && profiles[0] == "flat" && profiles[1] == "stairs");
  const auto gestures = robot.sport().list_gestures();
  assert(gestures.size() == 1 && gestures[0] == "bow");

  {
    auto obs = robot.observations().start_telemetry(true, true, 500);
    doso::ImuSnapshot imu{};
    doso::JointsSnapshot joints{};
    for (int i = 0; i < 50; ++i) {
      imu = obs.latest_imu();
      joints = obs.latest_joints();
      if (imu.available && joints.complete) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    assert(imu.available && imu.fresh);
    assert(std::abs(imu.accel_m_s2[2] - 9.81) < 1e-6);
    assert(std::abs(imu.quat_wxyz[0] - 1.0) < 1e-6);
    assert(joints.available && joints.complete && joints.valid_mask == 0xFFFF);
    assert(std::abs(joints.q[10] - 0.5) < 1e-6);
  }

  const auto motors = robot.observations().motors();
  assert(motors.size() == 16 && motors[0].online);
  assert(std::abs(motors[0].temperature_c - 28.5) < 1e-6);
  const auto volts = robot.observations().motor_voltages();
  assert(volts.size() == 16 && std::abs(volts[0] - 50.2) < 1e-6);

  robot.sport().stand_up();
  robot.sport().damp();
  robot.sport().play_gesture("bow");
  robot.sport().clear_motor_fault();

  assert(robot.sport().speed_mode() == doso::SpeedMode::Normal);
  assert(robot.sport().set_speed_mode(doso::SpeedMode::High) == doso::SpeedMode::High);
  assert(robot.sport().speed_mode() == doso::SpeedMode::High);
  assert(robot.sport().set_speed_mode(doso::SpeedMode::Normal) == doso::SpeedMode::Normal);

  const auto bh0 = robot.sport().body_height_status();
  assert(bh0.supported);
  assert(std::abs(bh0.current_height_m - 0.44057) < 1e-6);
  const auto bh1 = robot.sport().set_body_height(0.42);
  assert(bh1.supported && std::abs(bh1.target_height_m - 0.42) < 1e-6);
  const std::string rec_st = robot.sport().recovery_status_json();
  assert(rec_st.find("\"availability\":2") != std::string::npos);
  const std::string rec_enter = robot.sport().recovery_enter_json("rec-op-1");
  assert(rec_enter.find("\"session_token\":\"rec-mock-tok\"") != std::string::npos);
  robot.sport().recovery_heartbeat_json("rec-mock-tok");
  robot.sport().recovery_exit_json("rec-mock-tok");

  {
    auto teleop = robot.sport().take_control();
    teleop.send_velocity(0.4, 0.0, 0.2, true);
    teleop.release();
  }

  {
    auto ll = robot.low_level();
    std::array<doso::JointCmd, 16> cmds{};
    for (size_t i = 0; i < 12; ++i) {
      cmds[i] = doso::JointCmd::LegPd(0.15, 45.0, 2.5);
    }
    for (size_t i = 12; i < 16; ++i) {
      cmds[i] = doso::JointCmd::WheelVel(2.5, 1.5);
    }
    ll.publish_joints(cmds);
    ll.enable();
    auto state = ll.state();
    assert(state.active);
    assert(state.motor_output_enabled);
    assert(state.remote_active);
    assert(state.remote_buttons == 3);
    ll.close();
  }

  const std::string task_id = robot.navigation().go_to(1.0, 2.0, 0.0, 0.5);
  assert(task_id == "mock-task-1");
  robot.navigation().cancel(task_id, "done");

  assert(writes_fn(mock) >= 8);
  stop_fn(mock);
  std::cout << "C++17 RobotClient gRPC smoke test passed: " << endpoint << '\n';

  // Also verify native pure-Rust Zenoh transport (`zenoh://127.0.0.1:<port>`) end-to-end.
  auto start_zenoh_fn = api.optional_symbol<decltype(&doso_test_mock_zenoh_server_start)>(
      "doso_test_mock_zenoh_server_start");
  assert(start_zenoh_fn != nullptr);
  char z_endpoint[128]{};
  DosoMockServer* z_mock = start_zenoh_fn(z_endpoint, sizeof(z_endpoint));
  assert(z_mock != nullptr);
  assert(std::strncmp(z_endpoint, "zenoh://", 8) == 0);

  auto z_robot = doso::RobotClient::connect(z_endpoint, "", 5000);
  assert(z_robot.is_zenoh());
  assert(z_robot.zenoh_prefix() == "doso/default");
  z_robot.ping();
  z_robot.reconnect();
  z_robot.ping();
  assert(z_robot.sport().set_speed_mode(doso::SpeedMode::High) == doso::SpeedMode::High);
  const auto z_bh = z_robot.sport().set_body_height(0.36);
  assert(z_bh.supported && std::abs(z_bh.target_height_m - 0.36) < 1e-6);
  {
    auto obs = z_robot.observations().start_telemetry(true, true, 500);
    doso::ImuSnapshot imu{};
    doso::JointsSnapshot joints{};
    for (int i = 0; i < 80; ++i) {
      imu = obs.latest_imu();
      joints = obs.latest_joints();
      if (imu.available && joints.complete) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    assert(imu.available && joints.complete);
  }
  {
    auto teleop = z_robot.sport().take_control();
    teleop.send_velocity(0.4, 0.0, 0.2, true);
    teleop.release();
  }
  {
    auto ll = z_robot.low_level();
    std::array<doso::JointCmd, 16> cmds{};
    for (size_t i = 0; i < 16; ++i) {
      cmds[i] = doso::JointCmd::Damping(1.5);
    }
    ll.publish_joints(cmds);
    ll.enable();
    auto state = ll.state();
    assert(state.active);
    assert(state.motor_output_enabled);
    assert(state.remote_active);
    assert(state.remote_buttons == 3);
    ll.close();
  }
  {
    const auto vctrl0 = z_robot.voice().audio_control();
    assert(std::abs(vctrl0.speaker_volume - 0.8) < 1e-6);
    DosoVoiceAudioControlPatch vpatch{};
    vpatch.speaker_volume = 0.55;
    vpatch.has_speaker_volume = 1;
    vpatch.mic_muted = 1;
    vpatch.has_mic_muted = 1;
    const auto vctrl1 = z_robot.voice().set_audio_control(vpatch);
    assert(std::abs(vctrl1.speaker_volume - 0.55) < 1e-6);
    assert(vctrl1.mic_muted);
    z_robot.voice().interrupt("cpp_smoke");
    const std::string syn_id = z_robot.voice().synthesize("合成音频测试");
    assert(syn_id == "syn-mock-1");
    const auto wav = z_robot.voice().download_audio(syn_id);
    assert(wav.size() == 12 && std::memcmp(wav.data(), "RIFF_MOCKWAV", 12) == 0);
    auto ev_stream = z_robot.voice().start_events(true, false);
    std::string ev_json;
    bool got_ev = false;
    for (int i = 0; i < 50; ++i) {
      if (ev_stream.poll_json(ev_json)) {
        got_ev = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    assert(got_ev && ev_json.find("transcript") != std::string::npos);
    auto aud = z_robot.voice().open_audio_stream(DOSO_VOICE_STREAM_INTERCOM_PLAY);
    const std::array<uint8_t, 4> pcm{7, 8, 9, 10};
    aud.push(pcm.data(), pcm.size());
    std::vector<uint8_t> echoed;
    bool got_pcm = false;
    for (int i = 0; i < 50; ++i) {
      if (aud.poll(echoed)) {
        got_pcm = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    assert(got_pcm && echoed.size() == 4 && echoed[0] == 7 && echoed[3] == 10);
    aud.finish_utterance();
  }
  stop_fn(z_mock);

  // Verify custom zenoh_prefix via raw tcp/ locator (`doso_robot_connect_ex`).
  auto start_zenoh_prefix_fn =
      api.optional_symbol<decltype(&doso_test_mock_zenoh_server_start_with_prefix)>(
          "doso_test_mock_zenoh_server_start_with_prefix");
  assert(start_zenoh_prefix_fn != nullptr);
  char zp_endpoint[128]{};
  DosoMockServer* zp_mock =
      start_zenoh_prefix_fn("doso/cpp-custom", zp_endpoint, sizeof(zp_endpoint));
  assert(zp_mock != nullptr);
  std::string raw_locator(zp_endpoint);
  assert(raw_locator.rfind("zenoh://", 0) == 0);
  raw_locator.replace(0, 8, "tcp/");
  {
    auto zp_robot = doso::RobotClient::connect(raw_locator, "", 5000, "", "doso/cpp-custom");
    assert(zp_robot.is_zenoh());
    assert(zp_robot.zenoh_prefix() == "doso/cpp-custom");
    zp_robot.ping();
    zp_robot.reconnect();
    zp_robot.ping();
  }
  stop_fn(zp_mock);
  std::cout << "C++17 RobotClient Zenoh smoke test passed: " << z_endpoint << '\n';
  return 0;
}
