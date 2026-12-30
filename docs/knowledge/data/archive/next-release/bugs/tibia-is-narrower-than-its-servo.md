---
type: bug
stage: done
severity: medium
description: The tibia in Fusion and in the CAD code had its plates 30 mm apart, but the servo is 32 mm wide and the plates of the robot are 32 mm apart.
sources:
- id: tibia
  resource: cad/tibia.py
- id: servo
  resource: cad/a1_16.py
- id: fusion
  resource: Fusion project "Dr.QP", design "Tibia Assembled"
---

# Bug: the tibia is narrower than its servo

## Symptom

In the CAD models, the plates of the joined tibia were 30.02 mm apart. The servo
is 32 mm wide where they hold it, so each plate was 1 mm deep inside the servo.
On the robot, the tibia fits.

## Reproduction

1. Join both halves of the tibia from the Fusion design and the servo of
   `cad/a1_16.py`.
2. The mounting flanges of the servo are 1 mm deep inside both plates.

## Root cause

The Fusion design does not have the width of the printed parts. Measured on an
assembled leg of the robot:

| Measurement                                 | Robot   | Fusion  |
| ------------------------------------------- | ------- | ------- |
| Outside of both plates, at the servo screws | 37.1 mm | 35.0 mm |
| Outside of both plates, at the knee         | 37.4 mm | 35.0 mm |
| Width of the servo                          | 32 mm   | 32 mm   |
| Thickness of a plate                        | 2.7 mm  | 2.5 mm  |
| Gap between the halves                      | 0       | 0       |

The width is about the same at both places, so the plates do not bend. Without
two plates of 2.7 mm, 31.7 mm and 32.0 mm are left, which is the width of the
servo.

The plates are 0.2 mm thicker than designed. The likely cause is over-extrusion:
the parts were printed on a Prusa MK3S with filament settings tuned by hand. The
CAD keeps the designed 2.5 mm.

## Fix

`PLATE_INNER_Y` in `cad/tibia.py` is the mounting face of the servo. The columns
are 1 mm longer on each half. The seats of the screw heads and the nuts are
where Fusion has them. They have not been measured on the robot.

## Key references

Verified anchor points (line numbers as of 2026-12-29):

- `cad/tibia.py:51` — `PLATE_INNER_Y`, the inner face of a plate
- `cad/a1_16.py:52` — the mounting faces of the servo
- `cad/tests/test_parts.py:542` — `test_tibia_holds_the_servo`
