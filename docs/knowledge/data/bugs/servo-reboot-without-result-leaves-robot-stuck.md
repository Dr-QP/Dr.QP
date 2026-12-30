---
type: bug
stage: pending
severity: high
rank: 150
description: When the reboot trajectory is not accepted or never returns a result, the robot stays in servos_rebooting, refuses every operator event, and can keep its servos powered.
sources:
- id: brain
  resource: packages/runtime/drqp_brain/drqp_brain/brain_node.py
- id: builder
  resource: packages/runtime/drqp_brain/drqp_brain/joint_trajectory_builder.py
- id: machine
  resource: packages/runtime/drqp_brain/drqp_brain/robot_state/robot_state_machine.py
- id: issue
  resource: https://github.com/Dr-QP/Dr.QP/issues/260
---

# Bug: a servo reboot that returns no result leaves the robot stuck

## Symptom

This is read from the code; it has not been observed on a running robot. The
robot stays in `servos_rebooting`. It refuses the kill switch, `turn_off`, and a
second `reboot_servos`, so no operator control recovers it. A restart of the
state node does, and so does a restart of the brain once the controller accepts
goals.

A reboot normally cuts the servo power. When the trajectory controller does not
accept the reboot, that never happens: a robot that was in `torque_on` keeps its
servos powered, and the operator cannot turn them off.

## Reproduction

1. Bring the robot to `torque_on`.
2. Stop the trajectory controller, or make it reject goals.
3. Send `reboot_servos`. The brain logs
   `Timed out waiting for trajectory action server` or `Goal rejected`.
4. Send `kill_switch_pressed`. The state stays `servos_rebooting`.

## Root cause

- `JointTrajectoryBuilder.publish_action` returns without calling its callback
  when the action server is missing or rejects the goal. The brain then never
  publishes `servos_rebooting_done`.
- `servos_rebooting_done` is the only event that leaves `servos_rebooting`.
- `goal_time` is negative in the controller configuration, so the controller
  does not end a late goal either.

The stand-up and sit-down sequences use the same function, but `turn_off` leaves
their states. For those there is a related defect: the callback runs for any
result, so an aborted stand-up still reports `initializing_done`.

## Potential solution

The kill switch stays refused in `servos_rebooting`. A reboot takes the robot
down, so the robot is not alive during it, and at rest the kill switch starts
the robot. `TestKillSwitch` pins the refusal.

The reboot has to end by itself instead. `publish_action` reports a failure to
its caller, and the brain sets a time limit on the reboot. Either one publishes
an event that takes `servos_rebooting` to `torque_off`, where the brain turns
the torque off.

## Key references

- `packages/runtime/drqp_brain/drqp_brain/joint_trajectory_builder.py@JointTrajectoryBuilder.publish_action`
- `packages/runtime/drqp_brain/drqp_brain/brain_node.py@HexapodBrain.reboot_servos`
- `packages/runtime/drqp_brain/drqp_brain/robot_state/robot_state_machine.py@RobotStateMachine`
- `packages/runtime/drqp_brain/test/test_robot_state_machine.py@TestKillSwitch`
