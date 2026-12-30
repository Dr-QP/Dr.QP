---
type: bug
stage: done
severity: low
description: The robot model let the coxa turn to ±90°, but its F2 bracket touches the servo seat in the body plates at 88°. The limits are now ±85°.
sources:
- id: leg
  resource: packages/runtime/drqp_control/urdf/leg.urdf.xacro
- id: plates
  resource: cad/body_plates.py
- id: f2
  resource: cad/f2.py
---

# Bug: the coxa bracket touches the servo seat at the end of its travel

## Symptom

The CAD models show this, and the robot confirms it: at 88° the parts pinch.
Between 88° and 90°, in both directions, the F2 bracket and the rims of the seat
take up the same space. At 90° the overlap is 0.1 mm³ at each plate, at an edge
2.5 mm high. Wear or a loose joint can hide it.

## Reproduction

1. Join a servo to a seat of `cad/body_plates.py`, and F2 to the servo.
2. Turn F2 by 88°: the parts do not overlap.
3. Turn it by 89° and more: the curved ends of the rims of F2 are inside the
   chamfered ends of the seat, in both plates.

## Root cause

The chamfer at the end of a seat leaves room for the straight part of the rim of
F2. The curve at the ends of that rim comes closer to the servo.

## Fix

The limits of the coxa joints are ±85°, in the URDF and in the `ros2_control`
parameters. That leaves a gap of 1.3 mm in the CAD models.

## Key references

Verified anchor points (line numbers as of 2026-12-29):

- `packages/runtime/drqp_control/urdf/leg.urdf.xacro` — `coxa_lower` and
  `coxa_upper`, the limits of the coxa
- `cad/body_plates.py` — `RIM_END_CHAMFER`, the chamfer at the end of a seat
- `cad/f2.py` — `RIM_CURVE_RADIUS`, the curve of the rim of F2
- `cad/tests/test_parts.py` — `test_servo_and_f2_fit_between_the_body_plates`,
  which turns F2 over the travel in the URDF
