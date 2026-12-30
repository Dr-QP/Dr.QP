---
type: bug
stage: pending
severity: medium
description: A vertical stride command used to make the robot walk in place; since the twist-based steering the walk controller drops it and the robot stands still.
sources:
- id: walk
  resource: packages/runtime/drqp_brain/drqp_brain/walk_controller.py
- id: board-test
  resource: packages/simulation/drqp_gazebo/test/test_balance_board_motion_response.py
- id: commit
  resource: git 6b145b6 "Add twist-based locomotion steering (#442)", 2026-07-13
---

# Bug: vertical stride does not walk in place

## Symptom

A `MovementCommand` with only `stride_direction.z` set has to make the robot
walk in place. The robot stands still instead. The left trigger of the gamepad,
the keyboard GUI, and `stride_z` of the MCP server all send this command.

## Reproduction

In `torque_on`, with balance mode off, publish a `MovementCommand` with
`stride_direction.z` at 1.0 and everything else at zero. The gait phase does not
advance and no foot lifts. This is read from the code; it was not run.

`test_board_holds_level_during_robot_motion` sends this command and passes,
because it checks only that the board stays level, not that the robot steps.

## Root cause

It is a regression from the twist-based steering (#442).

- Before it, the magnitude of the stride included z, so a vertical stride ran
  the gait and lifted the feet without a heading.
- `WalkController.command_to_twist` now maps the command to a planar twist and
  sets z to zero. `WalkController.advance` moves the phase only when the twist
  has motion, and `WalkController.targets_at` returns the resting feet
  otherwise.

## Potential solution

Carry the vertical stride next to the planar twist, as a request to run the gait
at zero speed. It counts as motion for the phase and for the foot lift, and adds
no travel. The test on the balance board then also checks that the feet lift,
and a unit test of the walk controller covers the case.

## Key references

- `packages/runtime/drqp_brain/drqp_brain/walk_controller.py@WalkController.command_to_twist`
- `packages/runtime/drqp_brain/drqp_brain/walk_controller.py@WalkController.advance`
- `packages/runtime/drqp_brain/drqp_brain/joystick_input_handler.py › "left_trigger = axes[ButtonAxis.TriggerLeft.value]"`
- `packages/simulation/drqp_gazebo/test/test_balance_board_motion_response.py@test_board_holds_level_during_robot_motion`
