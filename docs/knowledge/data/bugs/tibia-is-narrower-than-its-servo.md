---
type: bug
description: The plates of the tibia are 30 mm apart, but the servo between them is 32 mm wide at its mounting holes, so they have to bend.
sources:
- id: tibia
  resource: cad/tibia.py
- id: servo
  resource: cad/a1_16.py
- id: mesh
  resource: packages/runtime/drqp_control/meshes/Tibia.stl
- id: fusion
  resource: Fusion project "Dr.QP", design "Tibia Assembled"
---

# Bug: the tibia is narrower than its servo

## Symptom

This comes from the CAD models. It has not been checked on the robot. The plates
of the joined tibia are 30.02 mm apart. The servo is 32 mm wide where they hold
it. Each plate has to bend outwards by 1 mm when the screws are tightened.

## Reproduction

1. Join both halves of `cad/tibia.py` and the servo of `cad/a1_16.py`.
2. The mounting flanges of the servo are 1 mm deep inside both plates.

The mesh of the robot model shows the same: the inner faces of the tibia are at
Y = ±15.0 mm, and the mounting faces of the servo at ±16.0 mm.

## Root cause

The Fusion design has this distance. It does not say why.

## Fix

Not decided. First measure a printed tibia without its servo. When the plates
are 30 mm apart, make the columns 1 mm longer on each half, with `PLATE_INNER_Y`
in `cad/tibia.py`. The tibia then becomes 2 mm wider. The seats of the screw
heads and the nuts do not move, so the screws keep their length.

## Key references

Verified anchor points (line numbers as of 2026-12-29):

- `cad/tibia.py:52` — the inner face of a plate
- `cad/a1_16.py:52` — the mounting faces of the servo
- `cad/tests/test_parts.py` — `TIBIA_PINCH`, how far the test bends each plate
