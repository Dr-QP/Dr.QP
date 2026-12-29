---
type: bug
description: drqp_robot_state sometimes exits with code 1 when its launch test tears down, because the KeyboardInterrupt is lost in a destructor and rclpy then spins on an invalid context.
sources:
- id: test
  resource: packages/runtime/drqp_brain/test/test_robot_state_node.py
- id: node
  resource: packages/runtime/drqp_brain/drqp_brain/robot_state/robot_state_node.py
- id: exit-codes
  resource: packages/runtime/drqp_launch_testing/drqp_launch_testing/process_exit_codes.py
- id: ci-run
  resource: https://github.com/Dr-QP/Dr.QP/actions/runs/52434335522
- id: pr-806
  resource: https://github.com/Dr-QP/Dr.QP/pull/806
---

# Bug: robot state node exits with code 1 on SIGINT

## Symptom

`test_robot_state_node.py::test_processes_events_and_publishes_state` failed on
amd64 with `AssertionError: Proc python3-2 exited with code 1`. The node had
processed the event and published its state. Only the clean-exit check after
teardown failed. The other 254 tests of `drqp_brain` passed, and the same commit
passed on arm64. #806 changed only Renovate and CI configuration, so this is an
intermittent shutdown flake and not a regression from it.

The node's last output is:

```text
Exception ignored while calling deallocator <function Future.__del__ at 0x7fbeab019430>:
KeyboardInterrupt:
rclpy._rclpy_pybind11.RCLError: failed to initialize wait set: the given context is not valid
```

## Reproduction

Seen once: CI run 52434335522, attempt 1, job
`CI/CD / Build and test ROS2 workspace (amd64)`, on #806 (head `0b36cbf`,
2026-12-29). No local reproduction yet. Repeated runs of
`colcon test --packages-select drqp_brain` would show the failure rate.

## Root cause

The log shows this order:

1. The launch teardown sends SIGINT while the node is still handling an event.
2. Python raises the `KeyboardInterrupt` inside `Future.__del__`. Python ignores
   an exception that leaves a destructor, so the interrupt never reaches
   `main()`.
3. `rclpy.spin()` goes on, builds its next wait set on a context that is already
   shut down, and raises `RCLError`.
4. `main()` catches `KeyboardInterrupt` and `ExternalShutdownException`, but not
   `RCLError`, so the process exits with code 1.

The clean-exit check does not ignore this. `DEFAULT_SHUTDOWN_KILLED_PROCESSES`
holds `drqp_robot_state`, but the test runs the node through
`python3 -m coverage run`, so the launch names the process `python3`.

`imu_node.py` and `joystick_translator_node.py` catch the same two exceptions
around `rclpy.spin()`, so they can fail the same way. So can `brain_node.py`,
which catches them around `executor.spin()`. Its launch test also runs the node
through `python3 -m coverage run`, so the `drqp_brain` entry of the ignore list
does not match it either. [Bug: joystick translator exits on SIGINT in launch
teardown](joystick-translator-exits-on-sigint-in-launch-teardown.md) is a
different failure: there the interrupt escapes, with exit code -2.

## Fix

Unfixed. The options, in order of preference:

- **Handle the error in `main()`.** Treat an `RCLError` from `rclpy.spin()` as a
  normal shutdown when `rclpy.ok()` is false, and raise it again otherwise. To
  test it first, make a patched `rclpy.spin` raise `RCLError` with the context
  shut down, and assert that `main()` returns 0. Do the same for the IMU,
  joystick translator, and brain nodes. The brain node's handler also sets
  `clean_process_exit`, as its existing `except` does.
- **Retry.** Add `@pytest.mark.flaky(retries=3)` to the test. This is safe
  because its launch fixture is function-scoped, but it hides a real shutdown
  defect.

## Key references

Verified anchor points (line numbers as of 2026-12-29):

- `packages/runtime/drqp_brain/drqp_brain/robot_state/robot_state_node.py:78` —
  `rclpy.spin(node)`
- `packages/runtime/drqp_brain/drqp_brain/robot_state/robot_state_node.py:79` —
  `except KeyboardInterrupt, ExternalShutdownException`
- `packages/runtime/drqp_brain/test/test_robot_state_node.py:83` —
  `test_processes_events_and_publishes_state`
- `packages/runtime/drqp_brain/test/test_robot_state_node.py:115` —
  `assert_processes_exited_cleanly(proc_info)`
- `packages/runtime/drqp_launch_testing/drqp_launch_testing/process_exit_codes.py:62`
  — `DEFAULT_SHUTDOWN_KILLED_PROCESSES`
- `packages/runtime/drqp_brain/drqp_brain/imu_node.py:237` — same `except`
- `packages/runtime/drqp_brain/drqp_brain/joystick_translator_node.py:278` —
  same `except`
- `packages/runtime/drqp_brain/drqp_brain/brain_node.py:1081` —
  `executor.spin()`
- `packages/runtime/drqp_brain/drqp_brain/brain_node.py:1082` — same `except`
- `packages/runtime/drqp_brain/test/test_brain_node.py:540` —
  `assert_processes_exited_cleanly(proc_info)`
