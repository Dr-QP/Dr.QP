---
type: codebase
description: The ROS 2 packages that run on the robot — servo transport and driver, ros2_control plugin, brain, kinematics, MoveIt config, joystick node — plus their shared test helpers.
source: packages/runtime
source_digest: sha256:08bb73fc882d904ae062572f9dda9112d467768994bc79494602545935022b38
verified:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
stale_after: 2027-03-15
generated:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
sources:
- id: code
  resource: packages/runtime
---

# packages/runtime

The colcon packages that make up the robot stack. The deploy image installs
their dependencies with rosdep and builds `--packages-up-to drqp_brain`.
Everything the robot needs to stand, walk, and stop safely lives here.
Simulation-only packages live in `packages/simulation`.

## Contains

[drqp_serial](runtime/drqp_serial.md)

[drqp_a1_16_driver](runtime/drqp_a1_16_driver.md)

[drqp_control](runtime/drqp_control.md)

[drqp_interfaces](runtime/drqp_interfaces.md)

[drqp_joy](runtime/drqp_joy.md)

[drqp_brain](runtime/drqp_brain.md)

[drqp_kinematics](runtime/drqp_kinematics.md)

[drqp_moveit](runtime/drqp_moveit.md)

[drqp_launch_testing](runtime/drqp_launch_testing.md)

[drqp_lint_common](runtime/drqp_lint_common.md)

- `drqp_rapidjson`: a repackaged copy of Tencent RapidJSON, used by
  `drqp_serial` for serial recordings. It is vendored code and *not mapped*.

## How it works

The layering runs bottom-up:

1. `drqp_serial` provides UART and TCP byte streams.
2. `drqp_a1_16_driver` speaks the A1-16 servo protocol over them.
3. `drqp_control` exposes the servos to ros2_control.
4. `drqp_brain` turns semantic commands into joint trajectories for the
   `joint_trajectory_controller`.

`drqp_kinematics` supplies the leg geometry and analytic IK. `drqp_moveit`
supplies the planning scene that the brain uses for collision checks.

## Depends on

- ROS 2 Lyrical (`rclcpp`, `rclpy`, ros2_control, MoveIt 2, `launch_pytest`).
- `packages/vendor` (`sdl3_vendor` for `drqp_joy`, and the patched `launch`).
- [packages/cmake](cmake.md): the C++ packages include its helpers by relative
  path, among them `drqp_target_dependencies` for linking.

## Invariants & gotchas

- The deploy build runs rosdep only over `packages/runtime` and
  `packages/vendor`. A runtime package must not depend on a
  `packages/simulation` package.

## Key references

Verified anchor points (line numbers as of 2026-12-15):

- `docker/ros/deploy/ros-deploy.Dockerfile:1` — `ROS_DISTRO=lyrical`
- `docker/ros/deploy/ros-deploy.Dockerfile:37` — `DEPLOY_PACKAGE="drqp_brain"`
- `docker/ros/deploy/ros-deploy.Dockerfile:43` — rosdep `--from-paths` runtime
  and vendor
- `packages/cmake/TargetDependencies.cmake:12` — `drqp_target_dependencies`
