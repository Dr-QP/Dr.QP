---
type: bug
description: CI checks C++ formatting with two clang-format versions, so code that one version reformats can fail the other.
sources:
- id: pre-commit-config
  resource: .pre-commit-config.yaml
- id: lint-common
  resource: packages/runtime/drqp_lint_common/package.xml
- id: dockerfile
  resource: docker/ros/desktop/ros-desktop.Dockerfile
- id: pr-761
  resource: https://github.com/Dr-QP/Dr.QP/pull/761
---

# Bug: Two clang-format versions check C++

## Symptom

On #761 the `pre-commit` job passes and the `clang_format` test of
`drqp_control` fails on the same lines of `a1_16_hardware_interface.cpp`.

## Reproduction

1. Write an `if` with an initializer that does not fit on one line.
2. Format it with clang-format 23. It breaks the line after `if (`.
3. Check it with clang-format 20. It wants the initializer on the `if (` line.

## Root cause

The pre-commit hook pins its own clang-format, which Renovate moves. The
`ament_clang_format` test uses the clang-format of the dev image, set by
`CLANG_VERSION`. Nothing keeps the two versions equal.

## Fix

Unfixed. `a1_16_hardware_interface.cpp` declares the variable before the `if`, a
form both versions format the same way. A lasting fix is to keep only one check:
drop `ament_cmake_clang_format` from `drqp_lint_common`, because the pre-commit
job already checks the same files.

## Key references

Verified anchor points (line numbers as of 2026-12-25):

- `.pre-commit-config.yaml:19` — clang-format hook
- `packages/runtime/drqp_lint_common/package.xml:16` — second check
- `docker/ros/desktop/ros-desktop.Dockerfile:18` — dev image version
