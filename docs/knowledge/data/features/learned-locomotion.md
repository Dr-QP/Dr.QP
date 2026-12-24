---
type: feature
stage: proposed
status: draft
description: A reinforcement-learned gait behind the same /cmd_vel interface, guarded by an independent safety supervisor (RM-09).
sources:
- id: guide
  resource: docs/source/Dev/roadmap/09-rl-locomotion.md
- id: hardware
  resource: packages/runtime/drqp_control/src/a1_16_hardware_interface.cpp
---

# RM-09: Learned locomotion

## Purpose

A learned gait that uses more of the hardware than the parametric gaits do. It
is a runtime mode (`parametric` or `learned`) behind `/cmd_vel`.

## Behaviour

### Fixed design inputs

- The A1-16 servos accept position targets only. The policy outputs 18 joint
  positions, and the servos track them.
- The policy runs at 25–50 Hz, limited by the RM-01 servo-bus measurement. The
  learned runtime drives the controllers directly and bypasses the brain.
- Observations are joint positions and filtered velocities, IMU orientation and
  angular velocity, the previous action, and the commanded twist. RM-08 adds
  foot contacts later.

### Stages

1. **System identification:** measure step and chirp responses on one leg, and
   fit an actuator model.
2. **Training (`drqp_rl`, outside colcon):** convert the URDF for MuJoCo MJX or
   Isaac Lab, and train velocity tracking with PPO. Randomize mass (±20 %),
   friction (0.4–1.25), latency (10–40 ms), servo gains (±20 %), IMU noise and
   bias, and pushes. Reward command tracking, an upright body at the right
   height, and regular steps; penalize action rate, energy, and foot slip. The
   curriculum goes from standing to flat walking, pushes, and rough terrain,
   with a separate fall-recovery policy.
3. **Gazebo gate:** export to ONNX and pass the same movement launch tests as
   the parametric gaits. Gazebo is for validation only, never for training.
4. **Runtime (`drqp_rl_runtime`):** a node loads the policy and publishes joint
   targets. Mode changes pass through a neutral stance. This stage also exposes
   servo temperature on `/servo_temps`, which ros2_control does not provide
   today.
5. **Safety supervisor:** a deterministic node in its own process, so that a
   policy crash cannot stop it.
6. **Hardware rollout:** tethered first, then a hard floor, then other surfaces,
   compared with the parametric gaits.

### Acceptance criteria

- The simulated step response matches the bench within a stated tolerance.
- Tracking error in training evaluation is below 15 % across the command range.
- Existing movement and balance-board launch tests pass in `learned` mode.
- Switching modes in `torque_on` does not cause a fall.
- Each supervisor trip condition is tested, including a killed policy process.
- CI covers the model conversion and the runtime.
- A hardware comparison table is committed.

## Edge cases

- The supervisor trips on excessive tilt, a joint target jump, stale
  observations, servo temperature, or a missed policy heartbeat. Depending on
  severity, it freezes in a neutral stance, hands over to the parametric gaits,
  or turns torque off.
- The policy has no path to the actuators that the supervisor does not monitor.

## Open questions

- Whether to use a direct position controller or trajectory points at the policy
  rate. The bus measurement decides.
- Whether to train in MuJoCo MJX or Isaac Lab.

## Depends on

- [RM-01: Baseline and hardening](../backlog/baseline-and-hardening.md)
- [RM-02: Metric velocity interface](velocity-interface.md)
