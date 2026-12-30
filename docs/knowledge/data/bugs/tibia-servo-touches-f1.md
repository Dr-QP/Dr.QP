---
type: bug
stage: done
description: The robot model let the tibia turn to 110°, but the mounting tabs of its servo touch the slanted wall of F1 beyond 104°, so the limit is now 98° and the default stance is higher.
sources:
- id: leg
  resource: packages/runtime/drqp_control/urdf/leg.urdf.xacro
- id: f1
  resource: cad/f1.py
- id: servo
  resource: cad/a1_16.py
---

# Bug: the tibia servo touches F1 before the end of its travel

## Symptom

The CAD models show this, and the parts also touch on the robot. Between 104°
and 110°, the tibia servo and F1 take up the same space. At 110° the overlap is
about 1.5 mm deep.

Normal walking reached these angles. In the old default stance, the tibia was at
97°. A simulation of `WalkController` at full stride bent it up to 110°, in all
three gaits.

## Reproduction

1. Join the `horn` connectors of `cad/f1.py` and `cad/a1_16.py`.
2. Turn the servo by 104° around its axis: the parts do not overlap.
3. Turn it by 105° and more: the first mounting tabs of the servo, on both
   flanges, are inside the top edge of the slanted wall of F1.

## Root cause

The tibia joint in the URDF had an upper limit of 110°. The slanted wall of F1
is in the way before that. F1 has the shape of the Fusion design. With the hole
sizes of Fusion, its volume is within 0.1 %.

## Fix

- **The limit** of the tibia is 98°, in the URDF and in the `ros2_control`
  parameters. That leaves a gap of 1.1 mm in the CAD models, because the angles
  of the servos are not exact.
- **The default stance** is 20 mm higher, with the feet 9 mm further out. The
  lower limit needs this: in the old stance, lifting a foot by the 10 mm of a
  step took about 105°, so `WalkController` would scale every command to zero.
  Now the tibia stands at 77° and bends up to 92° at full stride. No direction
  is slowed, while the old stance slowed some to 58 % of the command.

## Key references

Verified anchor points (line numbers as of 2026-12-29):

- `packages/runtime/drqp_control/urdf/leg.urdf.xacro` — the `limit` of the
  `_tibia` joint
- `cad/f1.py:75` — the length of the slanted wall
- `cad/a1_16.py:62` — the mounting tabs of the servo
- `packages/runtime/drqp_brain/drqp_brain/walk_controller.py` —
  `DEFAULT_STANCE_DEG`
- `cad/tests/test_parts.py` — `test_servo_turns_in_its_bracket_without_overlap`,
  which turns the servo over the travel in the URDF
- `packages/runtime/drqp_brain/test/test_locomotion_kinematics.py` —
  `test_joint_limits_do_not_slow_walking`
