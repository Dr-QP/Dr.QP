---
type: adr
stage: accepted
sources:
- id: walk
  resource: packages/runtime/drqp_brain/drqp_brain/walk_controller.py
- id: brain
  resource: packages/runtime/drqp_brain/drqp_brain/brain_node.py
- id: commit
  resource: git 60dfda1 "Make gait targets pure and phase advancement time-based (locomotion spec 02) (#434)", 2026-07-11
---

# Gait phase advances by wall time

The gait phase advances once per control tick by the measured time, and each
gait has a cycle time in seconds. The foot targets are a pure function of the
phase and the steering. The walking speed therefore does not depend on
`control_rate_hz`, and the brain can compute a window of future targets without
changing the motion state, and a tick that publishes nothing needs no rollback.
The cycle times and the steering time constant keep the speed and the feel of
the earlier 8 Hz loop.

## Considered Options

- **A fixed number of phase steps per cycle.** It coupled the gait speed to the
  loop rate.
- **Saving and restoring the motion state around speculative solves.** Pure
  targets make it unnecessary.

## Consequences

- Retuning a gait means changing its cycle time, not the loop rate.
- The measured time is clamped to two control periods, so a stalled tick does
  not make the phase jump.
