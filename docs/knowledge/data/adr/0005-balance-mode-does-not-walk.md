---
type: adr
stage: accepted
sources:
- id: brain
  resource: packages/runtime/drqp_brain/drqp_brain/brain_node.py
- id: analysis
  resource: docs/source/Dev/ik-locomotion-analysis.md
- id: commit
  resource: git 17953af "Raise locomotion rate and harden stationary balance mode (#443)", 2026-09-11
---

# Balance mode does not walk

Balance mode holds the posture of a standing robot, and the brain ignores
movement commands while it is on. The controller corrects only the attitude of
the body: it knows neither which feet touch the ground nor the support polygon.
The first version balanced while walking. In simulation, a full forward stride
then moved the robot 0.019 m instead of 0.649 m, and legs were clamped at their
limits. Walking and balancing together waits for contact-aware locomotion.

## Considered Options

- **Balance while walking, with a shorter stride when the correction
  saturates.** This shipped first and was removed, because the robot hardly
  moved.
