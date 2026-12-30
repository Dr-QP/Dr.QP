---
type: bug
stage: pending
severity: medium
description: The robot model lets the tibia turn to 110°, but the mounting tabs of its servo touch the slanted wall of F1 beyond 104°, and walking in the default stance reaches that.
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

Normal walking reached these angles. In the default stance, the tibia is at 97°.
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

A lower limit on its own does not work. Lifting a foot straight up by the 10 mm
of a step takes about 105° in the default stance, so with any limit up to 104°,
`WalkController` scales every command to zero.

A higher and wider stance (femur −15°, tibia 110°, limit 98°) avoids the
contact, but it was worse on the robot: the stance was too wide and the steps
were wrong. In a quasi-static simulation, it raises the peak torque on the femur
horn from 0.57 to 0.68 N·m, and on the tibia horn from 0.53 to 0.76 N·m. The
horns are the parts that break, so the default stance has to keep their load
low.

Instead, move the foot outwards while it is in the air. Then the femur does the
lift, and the tibia does not have to bend further. Lower the limit of the joint
below 104° together with that change.

## Key references

- `packages/runtime/drqp_control/urdf/leg.urdf.xacro › "${radians(110)}"` — the
  upper limit of the tibia
- `cad/f1.py@WALL_LENGTHS` — the length of the slanted wall
- `cad/a1_16.py@TAB_HALF_WIDTH` — the mounting tabs of the servo
- `packages/runtime/drqp_brain/drqp_brain/walk_controller.py@DEFAULT_STANCE_DEG`
  — the default stance
- `cad/tests/test_parts.py@test_servo_turns_in_its_bracket_without_overlap` —
  turns the servo over the travel in the URDF
- `packages/runtime/drqp_brain/test/test_locomotion_kinematics.py@test_coxa_limits_do_not_slow_walking`
