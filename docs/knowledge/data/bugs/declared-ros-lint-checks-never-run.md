---
type: bug
stage: pending
severity: low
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

## Potential solution

Call `ament_lint_auto_find_test_dependencies()` under `BUILD_TESTING` in
`drqp_gazebo`, and add the lint tests to `drqp_robot_mcp` as `drqp_brain` has
them. Fix the violations this exposes.

## Key references

- `packages/simulation/drqp_gazebo/CMakeLists.txt › "if(BUILD_TESTING)"` — the
  block without a lint call
- `packages/simulation/drqp_robot_mcp/package.xml › "<test_depend>ament_flake8</test_depend>"`
  — a declared linter
- `packages/runtime/drqp_joy/CMakeLists.txt@ament_lint_auto_find_test_dependencies`
  — the call that registers the linters
- `packages/runtime/drqp_brain/test/test_flake8.py@test_flake8` — a Python lint
  test
