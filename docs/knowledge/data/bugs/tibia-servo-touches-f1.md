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

This comes from the CAD models. It has not been observed on the robot. Between
104° and 110°, the tibia servo and F1 take up the same space. At 110° the
overlap is about 1.5 mm deep.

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

Not decided. The options:

- **Lower the limit** of the joint to 104° in the URDF, and in what copies it:
  the `ros2_control` parameters and the MoveIt configuration.
- **Cut the top edge of the wall** in F1, and print the brackets again.

First measure on the robot at which angle the parts touch.

## Key references

- `packages/runtime/drqp_control/urdf/leg.urdf.xacro › "${radians(110)}"` — the
  upper limit of the tibia
- `cad/f1.py@WALL_LENGTHS` — the length of the slanted wall
- `cad/a1_16.py@TAB_HALF_WIDTH` — the mounting tabs of the servo
- `cad/tests/test_parts.py@F1_FREE_ANGLE` — the angle that the test uses instead
