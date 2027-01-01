---
type: task
stage: pending
priority: high
created: 2027-01-01
description: Replace the plastic horns of the 18 servos with CNC-machined 7075-T6 ones, after the width of the output shaft is measured.
sources:
- id: horn
  resource: cad/servo_horn.py
- id: dimensions
  resource: https://www.pololu.com/product/3400/resources
- id: quotes
  resource: https://www.pcbway.com/rapid-prototyping/manufacture/
---

# Replace the plastic servo horns with metal ones

The square sockets of the printed horns wear round on the metal shafts of the
servos, and then the horns spin. The robot cannot stand or walk. Annealed PC-CF
fails as well.

`cad/servo_horn.py` has the metal horn. Its outside matches the manufacturer's
drawing and model. Neither shows the output shaft, so the width of the shaft in
the model is a nominal 4.00 mm, not a measured one.

## Work

1. Measure the shafts of at least three servos with a caliper: the width across
   both pairs of flats, the cut corner to the opposite corner, and the length.
   The fit matters more than the metal: a gap of 0.1 mm lets the horn turn by
   about 1.5° each way, and the play hammers the corners.
2. Set `SHAFT_WIDTH`, `SHAFT_CUT_CORNER_DISTANCE` and `SHAFT_END_Z` from the
   measurements.
3. Order one or two pieces, and check the fit on several servos.
4. Order the full set of 18.

## Material and process

CNC-machined 7075-T6 aluminum is the choice. A machine shop can hold the socket
to +0.02 mm, and this alloy is the strongest of the light ones. 6061-T6 costs
the same and is weaker. Stainless steel and titanium cost about 50 % more, and
steel adds about 150 g to the legs.

Metal 3D printing costs about a quarter as much for a full set, but its
tolerance is ±0.3 mm. A printed horn needs an undersized socket that is filed to
fit each shaft by hand.
