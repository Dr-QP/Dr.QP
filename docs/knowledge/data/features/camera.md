---
type: feature
stage: proposed
status: draft
description: Front camera images and calibration on the same topics in simulation and on hardware, plus an MCP snapshot tool (RM-04).
sources:
- id: guide
  resource: docs/source/Dev/roadmap/04-camera.md
- id: urdf
  resource: packages/runtime/drqp_control/urdf/body.urdf.xacro
---

# RM-04: Camera bring-up

## Purpose

Give the robot sight. The `drqp/camera` link exists in the URDF, but it has no
driver, simulated sensor, or bridge.

## Behaviour

- `/camera/image_raw` and `/camera/camera_info` use frame `drqp/camera` and have
  the same names in simulation and on hardware.
- **Simulation:** a gz-sim `camera` sensor in `gazebo.xacro` at 640×480, 15 fps,
  and about 90° horizontal field of view, to match the Pi Camera 3 Wide. The
  bridge carries the image and the camera info.
- **Hardware:** the `camera_ros` (libcamera) node starts in bringup, with
  parameters and the calibration file in `drqp_control/config/`.
- **MCP:** `robot.camera.snapshot` returns a JPEG captured from
  `/camera/image_raw`.
- The xacro is the single source for the camera pose. Check it against the
  physical mount.
- Raw images stay on the robot. Only compressed images leave over Wi-Fi.

### Acceptance criteria

- A launch test receives images, nonzero intrinsics, and a resolvable
  `drqp/base_link → drqp/camera` transform whose frame matches the image.
- The snapshot tool returns a decodable JPEG in simulation.
- On hardware, calibration reprojection error is below 0.5 px.
- CPU cost on the Pi is recorded against the RM-01 baseline.

## Edge cases

- None recorded.

## Open questions

- Whether to pitch the camera down by 10–15°.

## Depends on

- [RM-01: Baseline and hardening](../backlog/baseline-and-hardening.md)
