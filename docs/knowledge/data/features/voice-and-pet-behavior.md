---
type: feature
stage: proposed
status: draft
description: Wake-word voice, an LLM agent that uses the MCP tools, and a local behavior engine with safety reflexes (RM-07).
sources:
- id: guide
  resource: docs/source/Dev/roadmap/07-interaction.md
- id: state
  resource: packages/runtime/drqp_brain/drqp_brain/robot_state/robot_state_machine.py
---

# RM-07: Voice, agent brain, and pet behavior

## Purpose

The robot hears, speaks, and behaves like a pet. The three tracks land
independently.

## Behaviour

### Track A: audio (`drqp_audio`)

- `audio_capture` detects a wake word (openWakeWord) and publishes the utterance
  on `/audio/utterance` only after it.
- `speech_recognition` wraps whisper.cpp, locally or on a remote host, and
  publishes `/speech/text`.
- `speech_synthesis` serves `robot/say` with Piper. `robot/play_sound` plays
  non-verbal sounds.
- A launch test injects a WAV file and checks the chain from wake word to spoken
  output. Wake-word errors are measured with servo noise.

### Track B: agent (`drqp_agent`)

- A service consumes `/speech/text`, calls the Claude API with a configurable
  model, uses MCP tools, and replies through `robot/say`.
- Each turn is grounded in `/robot_state`, `/battery_state`, the RM-05 pose,
  recent events, and location names.
- New MCP tools: `robot.say`, `robot.emote`, `robot.snapshot_describe`, and
  `robot.status`.
- The agent publishes only through validated topics and actions. It cannot
  bypass the state machine, the mux, or the watchdogs, and its tool calls are
  rate limited.
- A scripted conversation with a mocked model checks the tool calls and the
  reply.

### Track C: behavior engine (`drqp_behavior`)

- A state machine above the robot lifecycle has the states `idle`, `observing`,
  `interacting`, `resting`, and `alarmed`.
- Idle behaviors use body-pose commands only and never walk.
- Low battery leads to rest or docking. A person detector on the camera, at 2 Hz
  or less, triggers a greeting.
- `robot.emote(name)` maps an emotion to a body pose sequence, a sound, and a
  gait flourish, then returns to neutral.
- A pick-up reflex reacts to the IMU lift signature and de-energizes the robot.
  It works without tracks A and B.
- Simulation launch tests check that idle behaviors emit only body-pose
  commands, that the pick-up reflex fires on an injected IMU profile and does
  nothing when the robot is already de-energized, and that an emote returns to
  neutral.

### Latency

The first audible acknowledgment comes within 1 s of the wake word, and the full
reply within 4 s.

## Edge cases

- The pick-up reflex uses a new, idempotent `picked_up` event that can only
  de-energize. It must not reuse `kill_switch_pressed`, which is a toggle and
  would start initialization from `torque_off`.
- Offline: the robot falls back to the behavior engine alone.
- Continuous raw audio or video never leaves the robot. Only utterances after
  the wake word and explicit snapshots do.

## Open questions

- Which microphone array and speaker to use.
- Whether to turn toward sounds, which needs a direction-finding microphone
  array.

## Depends on

- Track A: nothing.
- Track B: [RM-04](camera.md), [RM-05](home-localization.md), and
  [RM-06](autonomous-navigation.md).
- Track C: [RM-01](../backlog/baseline-and-hardening.md) for battery state, and
  [RM-06](autonomous-navigation.md) only for seeking the dock.
