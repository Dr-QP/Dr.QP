---
type: bug
stage: done
severity: medium
description: The robot model let the back legs turn to ±90° at the coxa, but beyond 80° the F2 bracket hits a post of the battery mount at the back. The limit towards the tail is now 75°.
sources:
- id: leg
  resource: packages/runtime/drqp_control/urdf/leg.urdf.xacro
- id: deck
  resource: cad/pi5_deck.py
- id: f2
  resource: cad/f2.py
---

# Bug: the coxa bracket of a back leg hits the battery mount

## Symptom

The CAD models show this, and it happens on the robot. The standoff under the
Raspberry Pi 5 deck reaches to the back, where it carries the main battery. It
stands on two posts there, next to the coxa servos of the back legs. When a back
leg turns towards the tail, its F2 bracket hits the post beyond 80°. At 90° they
share 30 mm³. The robot model allowed 90°, and its body mesh does not have the
posts.

## Reproduction

1. Join a servo to a back seat of `cad/body_plates.py`, and F2 to the servo.
2. Join the standoff of `cad/pi5_deck.py` to the top plate.
3. Turn F2 towards the tail by 80°: the parts do not overlap. From 81° on, they
   do.

## Root cause

The posts are 19.8 mm from the coxa axes, at the height of the upper arm of F2.
The plate of the bracket is 26.5 mm from the axis, so the arm sweeps over the
post.

## Fix

The limit of the back coxa joints towards the tail is 75°, in the URDF and in
the `ros2_control` parameters. That leaves a gap of 1.2 mm in the CAD models.
Walking at full stride turns the back legs up to 74° towards the tail, so it is
not slower.

## Key references

Verified anchor points (line numbers as of 2026-12-29):

- `packages/runtime/drqp_control/urdf/drqp.urdf.xacro` — `coxa_upper` and
  `coxa_lower` of the back legs
- `cad/pi5_deck.py` — `BACK_POSTS`, the positions of the posts
- `cad/tests/test_parts.py` — `test_coxa_bracket_clears_the_standoff`, which
  turns F2 over the travel in the URDF
