---
type: task
stage: pending
priority: high
created: 2027-01-01
description: Replace the plastic horns of the 18 servos with 3D-printed 316L stainless steel ones, after the width of the output shaft is measured.
sources:
- id: horn
  resource: cad/servo_horn.py
- id: dimensions
  resource: https://www.pololu.com/product/3400/resources
- id: quotes
  resource: https://www.pcbway.com/rapid-prototyping/manufacture/
---

# Replace the plastic servo horns with metal ones

The square sockets of the plastic horns fail on the metal shafts of the servos,
and then the horns spin. The robot cannot stand or walk. More than half of the
original horns cracked at a corner of the socket, with the servos at full
torque. Printed horns of annealed PC-CF fail as well.

`cad/servo_horn.py` has the metal horn, in the shape of the printed ones. The
disc and the hole circle match the manufacturer's drawing and model. Those show
a recess for the head of the center screw, which this horn does not have. They
do not show the output shaft, so the width of the shaft in the model is a
nominal 4.00 mm, not a measured one.

## Work

1. Measure the shafts of at least three servos with a caliper: the width across
   both pairs of flats, the cut corner to the opposite corner, and the length.
   The fit matters more than the metal: a gap of 0.1 mm lets the horn turn by
   about 1.5° each way, and the play hammers the corners.
2. Set `SHAFT_WIDTH` and `SHAFT_END_Z` from the measurements.
   `SHAFT_CUT_CORNER_DISTANCE` is measured from the axis: subtract `SHAFT_WIDTH`
   × √2 / 2 from the distance between the cut corner and the opposite corner. A
   rounded opposite corner makes the result too small, and then the socket is
   too tight there. Then update `HIGH_FIDELITY_VOLUME` and
   `LOW_FIDELITY_VOLUME`, and the `shaft` frame in `test_connectors_are_pinned`.
3. Check that the center screw is long enough. Its head sits on the face of this
   horn, so it reaches 1.5 mm less far into the shaft than in the original one.
   If it is too short, add the recess.
4. Export the STEP file for the order with an undersized socket: call
   `build_part` with `SHAFT_CLEARANCE` at -0.3, the full tolerance of the
   process. Filing cannot correct a socket that is too wide. This value is only
   for the export, so do not commit it.
5. Order two pieces. Ask for M2x0.4 threads in the four rim holes, or tap them
   by hand. Measure the sockets, and file the flats to fit.
6. Load the two horns on servos at the torque limit of 25 %, against a blocked
   leg, many times in both directions. Order the full set only if no horn cracks
   and no socket widens.
7. Order 25: 18 for the robot, and spares. Set the undersize from the sockets
   that were measured.

## Material and process

Print the horns in 316L stainless steel by selective laser melting. The process
holds ±0.3 mm, so each socket is filed to fit.

The strength and the cost of the materials are in [the
finding](../findings/servo-horn-material-strength.md).
