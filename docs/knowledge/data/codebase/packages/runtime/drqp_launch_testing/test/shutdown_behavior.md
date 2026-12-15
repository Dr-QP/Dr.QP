---
type: codebase
description: Executable specification of launch_pytest shutdown=True behavior across fixture scopes and pytest-retry, guarding the patterns the workspace's launch tests rely on.
source: packages/runtime/drqp_launch_testing/test/shutdown_behavior
source_digest: sha256:7e21722895f827ffd9df57d5c41df5bd2a22e3d7a4f8e43e541780c876e77c90
verified:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
stale_after: 2027-03-15
generated:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
sources:
- id: code
  resource: packages/runtime/drqp_launch_testing/test/shutdown_behavior
---

# shutdown_behavior

"An executable specification of how `launch_pytest` shutdown handling interacts
with fixture scope." The `SPEC.md` header names `launch_pytest` 3.4.x with
pytest 8.x on ROS 2 Jazzy; its combo 3 and combo 6 sections describe the
`launch_pytest` that ROS 2 Lyrical ships. Each `test_combo*.py` asserts one row
of the matrix in `SPEC.md`, so a toolchain upgrade that changes the behavior
fails here first.

## Public surface

- `SPEC.md`: the matrix and the recommended patterns.
  - **Single test that needs post-shutdown checks:** use combo 5, a
    function-scoped generator test that yields once.
  - **Several tests sharing one simulation:** use combo 4, a module-scoped
    fixture plus a separate `shutdown=True` test.
- `probe_support.make_probe_launch(ready_delay)` returns
  `(launch_description, proc_info, launch_id)`. `recorded_exit_codes(proc_info)`
  reads the results.

## How it works

`launch_id` comes from a process-wide counter that increments once per launch
fixture invocation. When an active test and a shutdown test see the same id,
they shared one launch.

| Combo | Scope and pattern                          | Result                                             |
| ----- | ------------------------------------------ | -------------------------------------------------- |
| 1     | function scope, separate shutdown function | separate launch; exit codes unusable               |
| 2     | class scope, separate shutdown function    | separate launch; exit codes unusable               |
| 3     | module scope, generator                    | shares the launch                                  |
| 4     | module scope, separate shutdown function   | shares the launch                                  |
| 5     | function scope, generator                  | shares the launch                                  |
| 6     | `@pytest.mark.flaky(retries=2)` on combo 4 | crash-safe; only combo 5 truly relaunches on retry |

## Depends on

- [drqp_launch_testing](../../drqp_launch_testing.md)
  (`track_process_exit_codes`)
- `launch_pytest` from the ROS 2 Lyrical distribution; no copy is vendored in
  the workspace.

## Invariants & gotchas

- Combo 3 works because Lyrical's `launch_pytest` does not pass the stale
  `funcargs=True` keyword to `FixtureManager.getfixtureinfo`. A `launch_pytest`
  that passes it raises `TypeError` there.
- Combo 6 depends on Lyrical's `launch_pytest` caching the original test
  callable on the item (`pyfuncitem._launch_pytest_original_obj`) and
  re-wrapping from it on every call. A `launch_pytest` that re-wraps
  `pyfuncitem.obj` instead fails a retry with
  `RuntimeError: Event loop is closed`.
- `pytest-retry` does not re-run module-scoped fixture setup, so retries on
  combos 1, 2, and 4 re-check the same recorded launch.

## Key references

Verified anchor points (line numbers as of 2026-12-15):

- `packages/runtime/drqp_launch_testing/test/shutdown_behavior/SPEC.md` — matrix
  and recommendations
- `packages/runtime/drqp_launch_testing/test/shutdown_behavior/probe_support.py:35`
  — `make_probe_launch`
- `packages/runtime/drqp_launch_testing/test/shutdown_behavior/test_combo4_module_scope_separate_shutdown.py:36`
  — module-scoped fixture
- `packages/runtime/drqp_launch_testing/test/shutdown_behavior/test_combo6_retry_compat.py:67`
  — `flaky(retries=2)`
