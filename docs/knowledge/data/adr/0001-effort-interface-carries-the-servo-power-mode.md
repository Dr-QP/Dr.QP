---
type: adr
stage: accepted
sources:
- id: hw
  resource: packages/runtime/drqp_control/src/a1_16_hardware_interface.cpp
- id: brain
  resource: packages/runtime/drqp_brain/drqp_brain/brain_node.py
- id: commit
  resource: git 59315ef "Migrate to ros2_control (#225)", 2025-08-10
---

# The effort interface carries the servo power mode

Each joint's `effort` command interface carries the power mode of the servo, not
a torque: a negative value reboots the servo, a value from 0 up to 0.1 turns the
torque off, and a value of 0.1 or more is position control. The migration to
ros2_control chose this, so one `JointTrajectory` or `FollowJointTrajectory`
goal expresses both motion and power sequencing. The trajectory controller sets
the timing, and no second path into the hardware interface is needed.

## Considered Options

- **Custom nodes** that set and read poses through the driver directly. They
  existed before the migration and were removed in favor of the stock
  `ros2_controllers`.

## Consequences

- The thresholds 0 and 0.1 are a contract between `drqp_brain` and
  `drqp_control`. Changing one side alone breaks the lifecycle of the robot.
- `effort` cannot carry a real torque command without a redesign.
- In simulation, `gz_ros2_control` receives the same values with semantics of
  its own. What they do there is not known.
