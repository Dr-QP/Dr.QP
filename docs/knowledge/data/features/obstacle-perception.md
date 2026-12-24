---
type: feature
stage: proposed
status: draft
description: A live obstacle source for the Nav2 costmap, plus an on-robot stop reflex that does not need Nav2 (RM-10).
sources:
- id: spec
  resource: https://github.com/Dr-QP/Dr.QP/blob/a96c13a/docs/agents/specs/roadmap/10-obstacle-perception.md
---

# RM-10: Obstacle perception

## Purpose

Navigation reacts to people, pets, and moved furniture, not only to the static
map. This unblocks hardware navigation in [RM-06](autonomous-navigation.md).

## Behaviour

- Obstacles are published on `/obstacles/points` (`PointCloud2`) and/or
  `/obstacles/scan` (`LaserScan`). Consumers cannot tell which source produced
  them.
- The Nav2 local costmap consumes them. Raytrace clearing removes obstacles that
  have moved away.
- A stop reflex on the robot reads the obstacle source directly. When an
  obstacle enters the stop zone in the direction of travel, it sets the velocity
  to zero and publishes a stop event, even if Nav2 is off-board and stalled.
- MCP: `robot.obstacle_snapshot` returns the distance and bearing of the nearest
  obstacle.

### Sources

1. **Simulation:** a gz-sim depth camera or lidar. All CI criteria use it.
2. **Camera floor plane (`drqp_perception`):** pixels that are not floor become
   obstacles, using the known camera pose.
3. **Depth or time-of-flight sensor:** a real sensor behind the same topics, on
   a new `drqp/tof_link` frame.

### Acceptance criteria

- The simulated source publishes at 5 Hz or more, and the costmap shows the
  obstacle in the correct place.
- When a moving obstacle blocks the path, the robot replans or stops without a
  collision.
- After the obstacle leaves, the costmap clears and the path opens.
- A unit test on recorded frames finds a known obstacle, and an empty floor
  stays within a bounded false-positive rate.
- The reflex stops the robot within one control cycle with Nav2 absent.
- CPU and memory cost of detection and the stop reflex on the Pi is recorded
  against the RM-01 baseline. Downscale or limit the rate to fit.
- On hardware, range and latency are recorded, and the RM-06 hardware navigation
  criterion passes.

## Edge cases

- Floors with little texture or contrast degrade the camera source. Document the
  limit.
- The stop event must be idempotent and must not toggle the state machine, for
  the reason given in [RM-07](voice-and-pet-behavior.md).

## Open questions

- Which depth or time-of-flight sensor to use, if any.
- Whether to later classify obstacles (person, pet, furniture) for RM-07
  behaviors.

## Depends on

- [RM-04: Camera bring-up](camera.md)
- [RM-06: Autonomous navigation](autonomous-navigation.md)
