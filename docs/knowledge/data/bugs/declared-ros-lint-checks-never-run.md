---
type: bug
description: drqp_gazebo and drqp_robot_mcp declare ament lint dependencies but register no lint tests, so colcon test never lints them.
sources:
- id: gazebo
  resource: packages/simulation/drqp_gazebo
- id: robot-mcp
  resource: packages/simulation/drqp_robot_mcp
---

# Bug: declared ROS lint checks never run in two packages

## Symptom

`drqp_gazebo` and `drqp_robot_mcp` list ament lint packages as test
dependencies, which suggests they are linted. `colcon test` runs no lint test
for either, so ament style violations in them reach `main`.

## Reproduction

1. `grep ament_lint_auto packages/simulation/drqp_gazebo/package.xml` finds the
   dependency;
   `grep -r ament_lint packages/simulation/drqp_gazebo --include CMakeLists.txt`
   finds nothing.
2. `packages/simulation/drqp_robot_mcp/package.xml` declares `ament_copyright`,
   `ament_flake8`, and `ament_pep257`; its `test/` directory has no test that
   calls them.

## Root cause

A `package.xml` dependency only installs a linter. An `ament_cmake` package must
also call `ament_lint_auto_find_test_dependencies()`, and an `ament_python`
package must hold a test for each linter. Neither package does, and nothing
checks that declarations and registrations agree.

## Fix

Call `ament_lint_auto_find_test_dependencies()` under `BUILD_TESTING` in
`drqp_gazebo`, and add the lint tests to `drqp_robot_mcp` as `drqp_brain` has
them. Fix the violations this exposes.

## Key references

Verified anchor points (line numbers as of 2026-12-24):

- `packages/simulation/drqp_gazebo/CMakeLists.txt:13` — the `BUILD_TESTING`
  block
- `packages/simulation/drqp_robot_mcp/package.xml:22` — the lint `test_depend`s
- `packages/runtime/drqp_joy/CMakeLists.txt:63` —
  `ament_lint_auto_find_test_dependencies()`
- `packages/runtime/drqp_brain/test/test_flake8.py:24` — `test_flake8`, a Python
  lint test
