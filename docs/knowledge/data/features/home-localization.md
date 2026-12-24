---
type: feature
stage: proposed
status: draft
description: A persistent home map with a global pose corrected by AprilTags, and named locations on top (RM-05).
sources:
- id: guide
  resource: docs/source/Dev/roadmap/05-localization-mapping.md
---

# RM-05: Home localization and mapping

## Purpose

The robot knows where it is in a persistent map of the home. AprilTag sightings
correct the drift of the RM-03 odometry.

## Behaviour

A new Python package, `drqp_localization`, provides:

- **Tag detection** on `/camera/image_raw`, published on `/tag_detections`, at 5
  Hz or less on the Pi.
- **`landmark_localizer`**, which combines the detections, the tag map, and
  `/odometry/filtered`. It publishes `/pose_in_map`
  (`PoseWithCovarianceStamped`) and is the only publisher of `map → odom`.
  Nothing publishes `map → base_link` directly.
- **Map assets:** `tag_map.yaml` (tag id, pose, size), `locations.yaml` (name to
  pose), and an occupancy grid served by `nav2_map_server`.
- **MCP:** `robot.where_am_i` returns the map pose, the nearest location, and a
  confidence.

Tests use a new `apartment.sdf` world with two rooms, a doorway, and at least
four tags that match a checked-in `tag_map.yaml`.

### Acceptance criteria

- Facing a tag after spawn, `/pose_in_map` converges to within 0.15 m and 10° of
  ground truth.
- After the model is teleported, the pose recovers once a tag is visible.
- On a repeated loop between two tags, the error does not grow with laps.
- `locations.yaml` has schema validation and unit tests.
- After a restart, the pose is found again without remapping.

## Edge cases

- No visible tag: localization falls back to odometry. A stale `map → odom` is
  legal, and consumers read its timestamp.
- Large corrections while moving are smoothed to a configurable rate, not
  applied as a jump.

## Open questions

- Whether RTAB-Map or visual-inertial odometry should later replace the tags
  behind the same TF and `/pose_in_map` contract.

## Depends on

- [RM-03: Leg odometry and IMU fusion](state-estimation.md)
- [RM-04: Camera bring-up](camera.md)
