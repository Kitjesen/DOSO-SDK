#!/usr/bin/env python3
"""Example: Inspect and manage the robot's onboard voice & dialogue runtime via DOSO SDK.

Works over DOSO's unified Zenoh (`zenoh://<robot-ip>:7447`) or legacy gRPC (`http://...:5052`)
endpoint (`doso.v1.Voice` -> native AskMe Zenoh Voice service):
  - Default runs strictly READ-ONLY (capabilities, status, audio controls, profiles, devices).
  - Pass `--speak "..."` / `--interrupt-speak` / `--synthesize "..."` for verbatim TTS.
  - Pass `--volume 0.7`, `--mute-mic`, `--unmute-mic`, or `--interrupt` for hardware audio control.
  - Pass `--chat "..."` to converse, or `--watch-events 10` to stream live ASR/LLM/TTS events.
"""

from __future__ import annotations

import argparse
import time

from doso_sdk import RobotClient


def main() -> int:
    parser = argparse.ArgumentParser(description="Manage robot voice & dialogue via DOSO SDK.")
    parser.add_argument("--endpoint", default="zenoh://192.168.66.64:7447")
    parser.add_argument("--api-key", default=None)
    parser.add_argument("--speak", default=None, help="Play verbatim literal text on the speaker.")
    parser.add_argument("--interrupt-speak", action="store_true", help="Interrupt active speech before speaking.")
    parser.add_argument("--synthesize", default=None, help="Synthesize text and download WAV bytes.")
    parser.add_argument("--priority", default="normal", choices=("normal", "safety"))
    parser.add_argument("--speed", type=float, default=None, help="Optional speech speed (0.75..1.5).")
    parser.add_argument("--volume", type=float, default=None, help="Set global speaker volume (0.0..1.0).")
    parser.add_argument("--mute-mic", action="store_true", help="Mute robot microphone.")
    parser.add_argument("--unmute-mic", action="store_true", help="Unmute robot microphone.")
    parser.add_argument("--interrupt", action="store_true", help="Immediately stop speech and cancel generation.")
    parser.add_argument("--switch-profile", default=None, help="Switch active TTS voice profile id.")
    parser.add_argument("--update-prompt", default=None, help="Hot-update assistant system prompt.")
    parser.add_argument("--chat", default=None, help="Send a text turn to the dialogue engine.")
    parser.add_argument("--thread-id", default=None, help="Optional conversation thread id.")
    parser.add_argument("--speak-reply", action="store_true", help="Speak the chat reply aloud.")
    parser.add_argument("--watch-events", type=float, default=0.0, help="Stream live voice events for N seconds.")
    args = parser.parse_args()

    with RobotClient.connect(args.endpoint, api_key=args.api_key) as robot:
        caps = robot.capabilities()
        print(
            f"Connected: robot_id={robot.robot_id} fw={robot.firmware_version} "
            f"zenoh={robot.is_zenoh} voice={caps.voice} motion={caps.motion}"
        )
        if not caps.voice:
            print("Voice runtime (AskMe) is not online (capabilities.voice=False).")
            return 0

        voice = robot.voice()
        status = voice.status()
        profiles = voice.list_profiles()
        print(
            f"Voice status={status.status} service={status.service} "
            f"active_profile={status.active_profile} llm={status.llm_provider}/{status.llm_model} "
            f"asr={status.asr_provider} tts={status.tts_provider}"
        )
        print(
            f"Available profiles ({len(profiles.profiles)}): "
            f"{[p.profile_id for p in profiles.profiles]}"
        )

        if args.volume is not None or args.mute_mic or args.unmute_mic:
            mic_muted = True if args.mute_mic else (False if args.unmute_mic else None)
            ctrl = voice.set_audio_control(speaker_volume=args.volume, mic_muted=mic_muted)
            print(
                f"AudioControl updated: volume={ctrl.speaker_volume:.2f} "
                f"mic_muted={ctrl.mic_muted} mode={ctrl.listening_mode}"
            )

        if args.interrupt:
            voice.interrupt("cli_interrupt")
            print("Interrupted active playback / generation.")

        if args.switch_profile:
            voice.switch_profile(args.switch_profile)
            print(f"Switched voice profile -> {args.switch_profile}")

        if args.update_prompt:
            voice.update_prompt(args.update_prompt)
            print("Updated assistant system prompt.")

        if args.speak:
            pb_id = voice.speak(
                args.speak,
                priority=args.priority,
                speed=args.speed,
                interrupt_current=args.interrupt_speak,
            )
            pb = voice.playback_status(pb_id)
            print(f"Queued speech: playback_id={pb.playback_id} state={pb.state}")

        if args.synthesize:
            syn_id = voice.synthesize(args.synthesize, speed=args.speed)
            wav = voice.download_audio(syn_id)
            print(f"Synthesized {syn_id}: {len(wav)} bytes")

        if args.chat:
            reply = voice.chat(
                args.chat,
                thread_id=args.thread_id,
                speak_reply=args.speak_reply,
            )
            print(
                f"Chat reply (thread={reply.thread_id}, spoken={reply.spoken}, {reply.latency_ms:.1f}ms): "
                f"{reply.reply_text}"
            )

        if args.watch_events > 0:
            print(f"Watching live voice events for {args.watch_events:.1f}s...")
            with voice.start_events(include_partials=True) as stream:
                deadline = time.monotonic() + args.watch_events
                while time.monotonic() < deadline:
                    ev = stream.poll()
                    if ev is not None:
                        print("EVENT:", ev)
                    else:
                        time.sleep(0.05)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
