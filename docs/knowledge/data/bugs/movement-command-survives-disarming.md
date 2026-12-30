---
type: bug
stage: pending
severity: high
rank: 175
description: Disarming stops the walking loop but keeps the last movement command, so a robot that is armed again can start to walk without a new command.
sources:
- id: brain
  resource: packages/runtime/drqp_brain/drqp_brain/brain_node.py
- id: mcp
  resource: packages/simulation/drqp_robot_mcp/drqp_robot_mcp/controller.py
---

# Bug: a movement command survives disarming

## Symptom

This is read from the code; it has not been observed on a running robot. A robot
that was disarmed while walking resumes the old command as soon as it stands up
again.

The gamepad hides this, because it publishes continuously and replaces the old
command. A sender that publishes once, such as the MCP server, does not.

## Reproduction

1. In `torque_on`, publish one `MovementCommand` with a forward stride, with no
   gamepad connected.
2. Send `kill_switch_pressed`. The robot goes to `torque_off`.
3. Send `kill_switch_pressed` again. After the stand-up the state is
   `torque_on`, and the robot walks forward without a new command.

## Root cause

- `HexapodBrain.stop_walk_controller` cancels the timer and resets the gait, but
  leaves `current_movement` as it is.
- `HexapodBrain._clear_semantic_movement` discards the command, but only the
  entry to and the exit from balance mode call it.
- `HexapodBrain.process_movement_command` stores a command in every state, and a
  command has no expiry.

## Potential solution

Discard the stored command whenever the robot leaves `torque_on`, and ignore
commands that arrive outside `torque_on`. A command timeout would also stop a
robot whose sender disappears, but it changes the contract for senders that
publish once, so it is a separate decision.

## Key references

- `packages/runtime/drqp_brain/drqp_brain/brain_node.py@HexapodBrain.process_robot_state`
- `packages/runtime/drqp_brain/drqp_brain/brain_node.py@HexapodBrain.stop_walk_controller`
- `packages/runtime/drqp_brain/drqp_brain/brain_node.py@HexapodBrain._clear_semantic_movement`
- `packages/simulation/drqp_robot_mcp/drqp_robot_mcp/controller.py › "def send_motion_command"`
