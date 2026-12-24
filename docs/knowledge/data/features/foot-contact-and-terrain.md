---
type: feature
stage: proposed
status: draft
description: A source-independent foot contact interface used by odometry, touchdown adaptation, and a stability reflex (RM-08).
sources:
- id: guide
  resource: docs/source/Dev/roadmap/08-feet-terrain.md
---

# RM-08: Foot contact and terrain adaptation

## Purpose

The robot senses which feet touch the ground and adapts to uneven terrain.
Torque-feedback servos can later replace the sensors without changing any
consumer.

## Behaviour

- **`drqp_interfaces/FootContacts` (new message)** on `/feet/contacts`, at the
  gait tick rate or faster. For each leg in `HexapodModel.legs` order it carries
  `in_contact`, `force_estimate` in newtons (NaN if unknown), and `confidence`.
- **Simulation source:** gz-sim contact sensors on the tibia tips.
- **Hardware source:** a switch or force sensor on each foot, read by a
  microcontroller and published by a new `feet_sensor_node`, with debounce and
  per-foot calibration.

Consumers use only this message, never a raw sensor topic:

- **Leg odometry** gets a `stance_source` parameter: `gait_phase` or `contacts`.
  Contacts mode excludes feet that slip or do not touch.
- **Touchdown adaptation** in the walk controller ends the swing early on
  contact, and probes down to `max_probe_depth` when contact is missing. It is
  off by default until the simulation criteria pass.
- **A stability supervisor** in `drqp_brain` compares the stance polygon and the
  IMU tilt with a margin. Below the margin it freezes the stride, lowers the
  body, and publishes a diagnostic.

### Acceptance criteria

- On flat ground, the contact pattern matches the gait stance phases.
- The RM-03 drift benchmark with `contacts` is no worse than with `gait_phase`,
  and both results are recorded.
- In a new terrain world, the robot crosses a 1 cm threshold and a soft patch
  without tipping when touchdown adaptation is on. The result with it off is
  recorded for comparison.
- Induced tilt on the balance board triggers the supervisor.
- A test checks the fallback when contact data goes stale.
- On hardware, a one-leg prototype is validated before all six legs. A rug drift
  test is recorded.

## Edge cases

- Stale `/feet/contacts`: consumers fall back to `gait_phase` automatically.
- Touchdown adaptation disabled: existing behavior and tests do not change.

## Open questions

- Which package holds `feet_sensor_node`: `drqp_control` or a new one.

## Depends on

- [RM-02: Metric velocity interface](velocity-interface.md)
- [RM-03: Leg odometry and IMU fusion](state-estimation.md), for the odometry
  consumer and the drift benchmark only.
