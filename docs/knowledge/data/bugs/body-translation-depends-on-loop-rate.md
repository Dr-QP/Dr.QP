---
type: bug
stage: pending
severity: medium
description: The brain divides the body translation, which is a position, by the control rate, so the rise of the loop from 8 Hz to 25 Hz cut the reach of the body to about a third.
sources:
- id: brain
  resource: packages/runtime/drqp_brain/drqp_brain/brain_node.py
- id: msg
  resource: packages/runtime/drqp_interfaces/msg/MovementCommand.msg
- id: scale-replaced
  resource: git 60dfda1 "Make gait targets pure and phase advancement time-based (locomotion spec 02) (#434)", 2026-07-11
- id: rate-raised
  resource: git 17953af "Raise locomotion rate and harden stationary balance mode (#443)", 2026-09-11
---

# Bug: body translation depends on the loop rate

## Symptom

A full `body_translation` command moves the body 0.04 m at the default
`control_rate_hz` of 25. It moved the body 0.125 m when the loop ran at 8 Hz. A
different `control_rate_hz` changes the distance again: 0.02 m at 50 Hz.

`MovementCommand` defines the field as a normalized offset from the neutral
stance. It is a position, so the loop rate must not affect it.

## Reproduction

Send the same `body_translation` to a brain at `control_rate_hz` 25 and to one
at 50, with no stride. Compare the translation of `hexapod.body_transform` after
one tick: the second is half of the first. This is read from the code; it was
not run.

## Root cause

`HexapodBrain._run_loop` divides the translation by `control_rate_hz` and uses
the result as metres. The offset is set again on each tick and never
accumulates, so the division is not a time step.

The divisor was a fixed scale of 8.0 at first, while the loop ran at 30 Hz. The
loop later ran at 8 Hz, and #434 replaced the scale with the loop rate, which
had the same value. #443 then raised the rate to 25 Hz, and the reach shrank
with it.

## Potential solution

Scale the normalized command by a fixed maximum offset in metres. The value
0.125 m restores the original reach; check first that the legs can reach it in
all directions. A unit test runs the brain at two control rates and expects the
same body transform.

## Key references

- `packages/runtime/drqp_brain/drqp_brain/brain_node.py@HexapodBrain._run_loop`
- `packages/runtime/drqp_brain/drqp_brain/walk_controller.py@WalkController.body_transform`
- `packages/runtime/drqp_interfaces/msg/MovementCommand.msg › "geometry_msgs/Vector3 body_translation"`
