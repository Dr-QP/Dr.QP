---
type: someday
description: Try Bazel as an optional second build for selected ROS 2 packages, with colcon staying authoritative until a measured decision.
sources:
- id: specs
  resource: https://github.com/Dr-QP/Dr.QP/tree/a96c13a/docs/agents/specs/bazel-ros2-migration
  title: the nine detailed specs, written for ROS 2 Jazzy
- id: rules
  resource: https://github.com/mvukov/rules_ros2
---

# Bazel as an optional build

Build a selected set of runtime packages with Bazel beside colcon, measure it,
and then decide to promote it, keep it optional, or stop. Nothing has been
started.

**Refresh before use.** The detailed specs target ROS 2 Jazzy, Python 3.12, and
a July 2026 `rules_ros2` revision. This repository now uses Lyrical, so check
first whether the rules support it. The stages and gates below do not depend on
the distribution.

## Rules for the trial

- Ament metadata and the colcon build, test, and release paths stay
  authoritative. No Bazel target replaces an ament test.
- Native `amd64` and native `arm64` are both required at every stage.
  Cross-compilation does not count.
- Start from a fork of `rules_ros2` pinned to an exact commit. Generic fixes go
  upstream.
- Gazebo and MoveIt come from the ROS installation in the development image, so
  the build is not hermetic. The ros2_control libraries must be built from
  source, because mixing them with binary ones creates an unproven ABI boundary.

## Stages

1. Rules fork, Bazel entry point, and lock files.
2. Generated interfaces for C, C++, and Python, with cross-language tests.
3. ros2_control support in the rules.
4. C++ libraries and the hardware plugin.
5. Python packages, joystick, and launch-test support.
6. Gazebo tests.
7. MoveIt tests.
8. Optional CI jobs with metrics.
9. Twenty builds of observation, a rollback drill, and the decision.

## Known risks

- The rules had no ros2_control support.
- Generating C and C++ interfaces together was reported to conflict.
- Plugin, ament index, and resource lookup can fail at run time even when the
  build passes.
- The vendored `launch` patches must keep their behavior.
- The cost in CI time, disk, and maintenance is unknown.

## Gates for making it required

- A clean checkout passes the selected tests on both architectures without
  colcon output.
- Colcon and Bazel both pass on the same commit for 20 consecutive
  default-branch builds.
- Build time, cache behavior, disk use, and failure diagnosis are measured.
- Removing the Bazel job leaves the release path intact.
