---
type: task
description: Test the frame and topic contract, measure the servo bus and Pi load, and finish battery telemetry in simulation (RM-01).
stage: pending
priority: high
rank: 200
created: 2026-12-24
sources:
- id: guide
  resource: docs/source/Dev/roadmap/01-baseline.md
- id: battery
  resource: packages/runtime/drqp_control/launch/ros2_controller.launch.py
---

# RM-01: Baseline and hardening

Later roadmap phases budget against these numbers and rely on this contract. No
gait, state machine, or teleop behavior changes.

## Work

- **Contract test.** Document the public frames and topics with their types and
  QoS. Add a launch test that checks, after simulation bringup, the transforms
  from `drqp/base_link` to `drqp/imu_link` and `drqp/camera`, and the presence
  and types of `/robot_state`, `/imu/data`, `/joint_states`, and
  `/joint_trajectory_controller/joint_trajectory`.
- **Servo bus measurement (hardware).** A script measures the achievable rate
  for position writes plus reads across all 18 servos, for position only and for
  position with temperature and voltage. The result limits the
  [RM-09](../someday/learned-locomotion.md) policy rate and the
  [RM-03](../someday/state-estimation.md) odometry quality.
- **Battery telemetry.** The hardware path already publishes through
  `battery_state_broadcaster`. Publish a plausible battery state in simulation
  too, and add a launch test for `/battery_state`.
- **Resource baseline.** Record CPU and memory of a full bringup on the Pi.

## Done when

- The contract launch test passes in CI.
- `/battery_state` is published in simulation and on hardware.
- The bus and resource numbers are committed to the docs.
