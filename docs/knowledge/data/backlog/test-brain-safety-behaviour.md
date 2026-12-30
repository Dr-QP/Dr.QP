---
type: task
description: Several safety rules of the brain exist only in the code, with no focused test for them.
stage: pending
priority: high
created: 2026-12-30
sources:
- id: brain
  resource: packages/runtime/drqp_brain/drqp_brain/brain_node.py
- id: brain-tests
  resource: packages/runtime/drqp_brain/test/test_brain_node.py
---

# Test the safety behaviour of the brain

The tests of the state machine cover its transitions, but not what the brain
does in each state. No focused test covers the rules below, so a change can
break one of them unnoticed. Add a test for each:

- Leaving `torque_on` stops the walking loop, and `torque_off` and `finalized`
  send zero effort. This is what the kill switch relies on.
- The walking loop runs only in `torque_on`.
- Leaving `torque_on` turns balance mode off.
- An unavailable IMU orientation (negative covariance or a zero quaternion)
  turns an active balance mode off.
- Balance mode is refused in `torque_on` without a fresh IMU tilt, and when
  `enable_imu_balance` is false. Test the IMU timeout by letting time elapse,
  not by clearing `last_imu_update`.
- The servo reboot sends effort -1 and then 0, and reports that it is done.
- The state node survives an event that the state machine refuses.
- The PS and touchpad buttons send `kill_switch_pressed`.
- The brain publishes nothing until the joint states and the kinematics are
  ready.

The fixes for [the stuck servo
reboot](../bugs/servo-reboot-without-result-leaves-robot-stuck.md) and [the
surviving movement command](../bugs/movement-command-survives-disarming.md)
bring their own tests.
