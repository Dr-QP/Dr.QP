---
type: bug
stage: pending
severity: medium
description: The robot model lets the tibia turn to 110°, but the mounting tabs of its servo touch the slanted wall of F1 beyond 104°.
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

Normal walking reaches these angles. In the default stance, the tibia is at 97°.
A simulation of `WalkController` at full stride bends it up to 110°, in all
three gaits.

## Reproduction

1. Join the `horn` connectors of `cad/f1.py` and `cad/a1_16.py`.
2. Turn the servo by 104° around its axis: the parts do not overlap.
3. Turn it by 105° and more: the first mounting tabs of the servo, on both
   flanges, are inside the top edge of the slanted wall of F1.

## Root cause

The tibia joint in the URDF has an upper limit of 110°. The slanted wall of F1
is in the way before that. F1 has the shape of the Fusion design. With the hole
sizes of Fusion, its volume is within 0.1 %.

## Potential solution

Not decided. A lower limit alone is not enough: with a limit of 103° or 104°,
the robot cannot walk from its default stance. Lifting a foot by the 10 mm of a
step needs about 105°, so `WalkController` scales every command to zero. The
options:

- **Raise the default stance**, and lower the limit to 103°, which leaves a gap
  of 0.2 mm in the CAD models. The limit is in the URDF, the `ros2_control`
  parameters, and the comment in the MoveIt configuration.
- **Cut the top edge of the wall** in F1, and print six brackets again.

In the simulation, with a limit of 103° and a step of 100 mm, these stances
give:

| Body higher | Feet further out | Tibia, standing | Tibia, walking | Slowest direction | Tilt, standing |
| ----------- | ---------------- | --------------- | -------------- | ----------------- | -------------- |
| 0, at 110°  | 0                | 97°             | 110°           | 58 % of command   | 0.09 rad       |
| 10 mm       | 0                | 89°             | 103°           | 92 %              | 0.10 rad       |
| 10 mm       | 10 mm            | 85°             | 102°           | 100 %             | 0.14 rad       |
| 20 mm       | 10 mm            | 78°             | 93°            | 100 %             | 0.20 rad       |

The first row is the present stance and limit.

## Key references

- `packages/runtime/drqp_control/urdf/leg.urdf.xacro › "${radians(110)}"` — the
  upper limit of the tibia
- `cad/f1.py@WALL_LENGTHS` — the length of the slanted wall
- `cad/a1_16.py@TAB_HALF_WIDTH` — the mounting tabs of the servo
- `cad/tests/test_parts.py@F1_FREE_ANGLE` — the angle that the test uses instead
