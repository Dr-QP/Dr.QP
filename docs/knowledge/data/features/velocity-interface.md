---
type: feature
stage: proposed
status: draft
description: Accept geometry_msgs/Twist on /cmd_vel at metric velocity, with the joystick always winning over autonomy (RM-02).
sources:
- id: guide
  resource: docs/source/Dev/roadmap/02-velocity-interface.md
- id: walk
  resource: packages/runtime/drqp_brain/drqp_brain/walk_controller.py
---

# RM-02: Metric velocity interface

## Purpose

The robot executes `geometry_msgs/Twist` on `/cmd_vel` at true metric velocity,
so that Nav2 and standard teleop tools can drive it. Joystick teleop does not
change.

## Behaviour

The walk controller already converts normalized input to a metric body twist.
This feature adds a direct `Twist` input to that path, so it needs no fitted
velocity model.

- The brain subscribes to `/cmd_vel` and uses `linear.x`, `linear.y`, and
  `angular.z`. It ignores the other fields.
- `/robot/movement_command` stays the semantic path for gait selection and body
  pose.
- One arbiter in the brain enforces joystick over autonomy. The joystick is
  active while a non-neutral `MovementCommand` arrived in the last 0.5 s. While
  it is active, `/cmd_vel` motion is ignored.
- `twist_mux` runs in bringup with inputs `/cmd_vel_teleop` (future) and
  `/cmd_vel_nav`, and output `/cmd_vel`. It arbitrates only between `Twist`
  sources, because the joystick does not pass through it.

### Acceptance criteria

- Unit tests cover saturation, watchdog timing, and zero input.
- With `/cmd_vel` streaming, joystick activity wins within one control cycle.
  After the joystick is released, `/cmd_vel` resumes when the freshness window
  ends.
- A launch test publishes 0.1 m/s forward for 10 s and measures 1.0 m ± 20 % of
  ground-truth displacement. Lateral, yaw, and combined motion have the same
  tolerance.
- `teleop_twist_keyboard` drives the simulated robot with no custom code.
- Existing movement and balance launch tests stay green.
- Hardware tape-measure results at three speeds are recorded in the docs.

## Edge cases

- No `/cmd_vel` message for 0.5 s: ramp to a stop.
- Zero or stale input: the same idle behavior as a neutral joystick.
- Any state other than `torque_on`: `/cmd_vel` is ignored.

## Open questions

- Whether the input is a subscriber in the brain or a separate adapter node.

## Depends on

- [RM-01: Baseline and hardening](../backlog/baseline-and-hardening.md)
