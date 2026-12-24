---
type: feature
stage: proposed
status: draft
description: Nav2 drives the robot to map poses and named locations, preemptable by the joystick and the kill switch (RM-06).
sources:
- id: guide
  resource: docs/source/Dev/roadmap/06-navigation.md
---

# RM-06: Autonomous navigation

## Purpose

The robot walks to a map pose or a named place, such as the kitchen, by itself.

## Behaviour

A new package, `drqp_navigation`, holds the Nav2 launch file, parameters, and a
footprint of about 0.35 × 0.30 m. It uses configuration and thin plugins only,
never a Nav2 fork.

- The controller is MPPI (preferred) or DWB with lateral velocity enabled. Its
  limits must agree with the walk controller's metric limits, and a test checks
  that.
- Nav2 output goes through `/cmd_vel_nav` and the RM-02 mux.
- Goals use the standard `NavigateToPose` and `NavigateThroughPoses` actions. A
  `named_goal_server` resolves names from `locations.yaml`.
- MCP tools: `robot.go_to`, `robot.cancel_goal`, and `robot.nav_status`.
- Recoveries are the built-in backup and spin, plus a new `re_settle` that
  stops, then lowers and raises the body.
- Nav2 may run off-board. The mux and the brain stay on the robot.

### Acceptance criteria

- In the apartment world, a goal 3 m away through a doorway succeeds, with a
  final pose within 0.20 m and 15°.
- A goal directly beside the robot is reached with lateral velocity.
- `robot.go_to("kitchen")` succeeds in simulation.
- Launch tests cover the joystick, goal rejection, and kill switch cases below.
- On hardware, a series of 20 or more runs is recorded, with a target of 80 %
  first-pass success.

## Edge cases

- Joystick activity during navigation: Nav2 velocity is ignored within one
  control cycle.
- Goals are rejected unless `/robot_state` is `torque_on`.
- Kill switch during navigation: the trajectory stops, and the state machine
  behaves as it does today.
- A static map cannot see people, pets, or moved furniture. Hardware navigation
  is therefore blocked until [RM-10](obstacle-perception.md) supplies a live
  obstacle source.

## Open questions

- Whether navigation resumes or cancels after a joystick override.

## Depends on

- [RM-02: Metric velocity interface](velocity-interface.md)
- [RM-05: Home localization and mapping](home-localization.md)
