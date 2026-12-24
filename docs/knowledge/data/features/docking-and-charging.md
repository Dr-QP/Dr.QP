---
type: feature
stage: proposed
status: draft
description: The robot returns to its dock, aligns by AprilTag, confirms charging, and manages its own energy (RM-11).
sources:
- id: spec
  resource: https://github.com/Dr-QP/Dr.QP/blob/a96c13a/docs/agents/specs/roadmap/11-docking-charging.md
---

# RM-11: Docking and self-charging

## Purpose

The robot can operate unattended because it charges itself. Map accuracy of
about 0.15 m is too coarse for electrical contact, so a separate controller
handles the final approach.

## Behaviour

A new package, `drqp_docking`, provides:

- **`robot/dock` and `robot/undock` actions** with progress feedback. Docking
  navigates to a staging pose with Nav2, then aligns using an AprilTag on the
  dock. Undocking backs out to a clear pose.
- **An approach controller**, either `opennav_docking` or a thin visual servo,
  that emits velocity through the RM-02 path. It runs on the robot.
- **Charge confirmation** from a rise in the battery reading, and `charge_full`
  when it levels off.
- **An energy policy**, deterministic and with hysteresis. It docks on low
  battery or idle timeout, and undocks on command, on full charge, or for a
  scheduled activity. It sends intent to the RM-07 behavior engine and does not
  command motion.
- **MCP:** `robot.dock`, `robot.undock`, and `robot.battery_status`.

A dock model in the apartment world simulates charging while the robot holds the
engaged pose.

### Acceptance criteria

- From across the apartment, the robot aligns to within 2 cm and 5° and reports
  `engaged`.
- Holding the pose reports `charging`. Leaving it stops the report.
- An injected low battery makes the robot dock without a command.
- Launch tests cover failed approaches and a battery level that hovers at the
  threshold.
- Undocking returns the robot to normal `torque_on` operation.
- On hardware, the docking success rate and charge current are recorded, and the
  contact and thermal checks are documented.

## Edge cases

- Failed approach: retry a limited number of times, then abort cleanly.
- Battery level hovering at the threshold does not cause repeated docking.
- The joystick preempts docking, and the kill switch stops it.
- No walking while charging. Undocking needs an explicit transition out of the
  charging state.

## Open questions

- Whether `opennav_docking` fits.
- The dock and contact hardware design.
- Whether to add a battery health and runtime estimate later.

## Depends on

- [RM-01: Baseline and hardening](../backlog/baseline-and-hardening.md)
- [RM-05: Home localization and mapping](home-localization.md)
- [RM-06: Autonomous navigation](autonomous-navigation.md)
