---
type: codebase
description: Workspace shell/Python helpers — the ROS env wrapper every command goes through, dependency install, lint/format, test retry, and Pi maintenance utilities.
source: scripts
source_digest: sha256:7c5e47226ddb447ae966dba9f89510bd11909b06573a8fc3d7fb94aa27c1129d
verified:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
stale_after: 2027-03-15
generated:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
sources:
- id: code
  resource: scripts
---

# scripts

The top-level helper scripts. A `COLCON_IGNORE` file keeps colcon out of the
directory. `__utils.sh` exports `root_dir` and `sources_dir=$root_dir/packages`
for the others, along with `ROS_DISTRO=lyrical`, `CC=clang`, and `CXX=clang++`.

## Public surface

- **`with-ros-env.sh <cmd…>`:** sources `setup.bash`, then `exec`s the command.
  This is the required wrapper for `colcon` and `ros2` calls.
- **`setup.bash`:** sources `/opt/ros/$ROS_DISTRO/setup.bash`, then
  `install/local_setup.bash` when it exists. When ROS is missing, it prints
  escalation guidance and fails: use the `devcontainer-sandbox` skill when a
  Docker daemon is available, otherwise report the blocker.
- **`ros-dep.sh`:** runs `apt-get update`, rosdep install over `packages/`, and
  `install-overlay-python-requirements.py`.
- **Formatting and lint:**
  - `python-reformat.sh`: ruff format, lint-fix, and isort over the packages,
    notebooks, scripts, and `py_packages`.
  - `python-lint-check.sh`: `ament_flake8`, the CI gate.
  - `ruff-commands.sh`, `shellcheck-fix.sh`, `super-linter-*.sh`.
  - `validate-super-linter-tool-versions.sh`: checks the repository's configured
    tool versions against the versions the Super-Linter image ships. zizmor is
    the exception: `BASE_IMAGE_ZIZMOR_VERSION` in `super-linter-defaults.sh` is
    compared with the installed `zizmor --version` when the binary is on `PATH`,
    and the Super-Linter zizmor version is only reported.
- **`renovate-post-upgrade.sh`:** Renovate's post-upgrade task. It runs
  `uv run --frozen pre-commit run --files` over the files the bump changed, with
  a second pass when the first one rewrites files.
- **`colcon-test-retry.sh`:** `colcon test`, then up to
  `COLCON_TEST_MAX_ATTEMPTS` (default 3) retries with
  `--packages-select-test-failures` and pytest `--lf`.
- **Package scaffolds:** `pkg-create-cmake.sh`, `pkg-create-py.sh`.
- **Notebook tooling:** `notebooks-format.sh`, `notebooks-sync.sh`.
- **Pi utilities:**
  - `backup-pi.sh`, `backup-ubuntu.sh`
  - `pistatus.sh`
  - `bno.py`: reads the BNO055 over I2C with the Adafruit driver.
  - `bt_pair.expect`
  - `ser2net/`
- **`vendor-update-all.py`:** updates each vendor package with `git subtree`.
- **`tests/`:** pytest files for `renovate-post-upgrade.sh`
  (`test_renovate_post_upgrade.py`), plus `test_paths_filter_last_pass.py` and
  `test_pre_commit_default_branch_guard.py`.

## Invariants & gotchas

- `setup.bash` turns off `set -u` while it sources the ROS setup scripts and
  restores it afterwards. The ROS scripts fail under `nounset`.
- `with-ros-env.sh` clears `$@` before sourcing, so the command's arguments do
  not leak into `setup.bash`.

## Key references

Verified anchor points (line numbers as of 2026-12-15):

- `scripts/with-ros-env.sh:8` — `set --` before sourcing
- `scripts/setup.bash` — ROS and overlay sourcing, missing-ROS guidance
- `scripts/ros-dep.sh` — dependency install
- `scripts/python-lint-check.sh` — `ament_flake8` gate
- `scripts/colcon-test-retry.sh` — retrying test runner
- `scripts/__utils.sh:5` — `sources_dir`
- `scripts/__utils.sh:12` — `ROS_DISTRO=lyrical`
- `scripts/renovate-post-upgrade.sh:27` — pre-commit over the changed files
- `scripts/validate-super-linter-tool-versions.sh:173` — installed zizmor check
- `scripts/super-linter-defaults.sh:18` — `BASE_IMAGE_ZIZMOR_VERSION`
