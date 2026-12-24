---
type: feature
stage: proposed
status: draft
description: Robot-generated odometry that fuses leg odometry with the IMU and publishes odom to base_link (RM-03).
sources:
- id: guide
  resource: docs/source/Dev/roadmap/03-state-estimation.md
- id: bridge
  resource: packages/simulation/drqp_gazebo/config/drqp_gazebo_bridge.yml
---

# RM-03: Leg odometry and IMU fusion

## Purpose

The robot produces its own odometry in simulation and on hardware. Today `/odom`
exists only as Gazebo ground truth.

## Behaviour

- **`drqp_interfaces/GaitPhase` (new message)** on `/gait/phase`, published by
  the walk controller on each tick: `float32 phase`, `string gait_type`,
  `bool[6] leg_in_stance` in `HexapodModel.legs` order, and
  `geometry_msgs/Transform body_transform`.
- **`leg_odometry` (new node, `drqp_brain`)** reads `/joint_states` and
  `/gait/phase`, and publishes `nav_msgs/Odometry` on `/odom_legs`. Covariance
  is moderate for x, y, and yaw, and large for z, roll, and pitch.
- **`robot_localization` EKF** fuses vx, vy, and yaw rate from `/odom_legs` with
  roll, pitch, differential yaw, and yaw rate from `/imu/data`. It publishes
  `/odometry/filtered` and is the only owner of `odom → drqp/base_link`.
- The simulation ground-truth topic is renamed from `/odom` to
  `/odom_ground_truth`. It is for evaluation only; no runtime consumer may
  subscribe to it.

### Leg odometry algorithm

For each `/joint_states` sample, compute the stance feet with forward
kinematics. Undo `body_transform` to express them in the neutral body frame, so
that body sway does not count as motion. A rigid 2D least-squares fit (x, y,
yaw) of the foot displacement since the last sample gives the body twist, which
is integrated into the pose.

### Stance sources

Stance is one concept with several sources. Gait phase is the default source,
and sensed contact from [RM-08](foot-contact-and-terrain.md) overrides it when
available. Consumers never hardcode a source.

### Acceptance criteria

- Unit tests on synthetic straight, rotating, and lateral walks recover the
  twist within 5 %.
- A launch test walks 2 m out and back and spins 360°. Translation drift is
  below 10 % of the distance, and heading error is below 15°.
- `odom → drqp/base_link` is published at 8 Hz or more.
- A test checks that body-pose commands without stepping produce almost no
  displacement.
- Existing balance and movement tests stay green with the EKF running.

## Edge cases

- Feet that enter or leave stance are excluded for that tick.
- Body-pose commands without stepping produce almost no odometry displacement.
- The indoor magnetometer is not trusted, so BNO055 yaw is fused only as a
  difference.

## Open questions

- None recorded.

## Depends on

- [RM-02: Metric velocity interface](velocity-interface.md)
