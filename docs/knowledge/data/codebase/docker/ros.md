---
type: codebase
description: The two container images — the ROS desktop/dev image the devcontainer and CI run in, and the multi-stage deploy image that runs on the robot — plus Ansible provisioning.
source: docker/ros
source_digest: sha256:7949ed76b8d251afb05f91b93bb8e0fa5e8d0e1115b506a77ba18524c4c114f6
verified:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
stale_after: 2027-03-15
generated:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
sources:
- id: code
  resource: docker/ros
---

# docker/ros

The image definitions. CI publishes both images as
`ghcr.io/dr-qp/<distro>-ros-desktop` and `ghcr.io/dr-qp/<distro>-ros-deploy`;
the distro is `lyrical`.

## Contains

[ansible](ros/ansible.md)

## Public surface

- **`desktop/ros-desktop.Dockerfile`:** builds on the digest-pinned
  `ghcr.io/plume-works/agentdev-devcontainer` image. That base supplies Ubuntu
  26.04, the `dev` account, systemd as PID 1 with the nested Docker engine,
  Xpra, the agent CLIs and catalog, and the Dev Container lifecycle commands.
  This image adds ROS and the C/C++ toolchain: it runs the Ansible
  `20_ros_setup.yml` playbook through `uvx` with a pinned `ansible-core`, as
  root, with `clang_version=20`, `colcon_setup_home=/opt/colcon`, and
  `rosdep_update_user_cache=false`. It sets `COLCON_HOME=/opt/colcon`, puts
  `/usr/lib/llvm-20/bin` first on `PATH`, and sets `CC=clang` and `CXX=clang++`.
  The devcontainer, CI, and CodeQL jobs run in this image.

- **`desktop/hooks/`:** this workspace's additions to the base image's lifecycle
  phases, copied to `/etc/agentdev/hooks/<phase>.d/`. The base image's runtime
  runs them at the end of each phase, in name order:

  - `created.d/10-drqp-volumes`: re-owns the named volumes mounted inside the
    checkout (`.ansible`, `.cache`, `build`, `install`, `lcov`, `log`,
    `docs/_build`, `.micromamba`) to the workspace account.
  - `started.d/50-drqp-vscode-extensions`: runs
    `scripts/workspace-extensions.sh`; a failure only warns.
  - `started.d/60-drqp-virtualhere`: starts the VirtualHere client, adds the hub
    at `host.docker.internal:7575`, and attaches the "DualSense Wireless
    Controller". It exits 0 when the client binary is absent.
  - `attached.d/50-drqp-rosdep`: runs `rosdep update` when the home volume has
    no rosdep cache, then `scripts/ros-dep.sh`.

- **`deploy/ros-deploy.Dockerfile`** has three stages:

  1. `cacher`: `vcs import` the repo at `GIT_SHA`.
  2. `builder`, on the desktop image: rosdep over `packages/runtime` and
     `packages/vendor`, then `colcon build --packages-up-to drqp_brain` with the
     `ninja rel-with-deb-info` mixins. It then builds wheels for the overlay's
     Python requirements into `/opt/wheels`.
  3. `deploy`, on `ros-base`: copies `install/`, installs `liblgpio1`,
     `python3-pip`, and the `exec` rosdep dependencies, installs the overlay's
     Python requirements with `PIP_FIND_LINKS=/opt/wheels` bind-mounted from the
     builder, and runs as the `rosdeploy` user.

  The default command is `ros2 launch drqp_brain bringup.launch.py`.

- **`deploy/ros_entrypoint.sh`:** sources ROS and the overlay, then runs
  `exec "$@"`. It is the deploy image's entrypoint. The desktop image installs
  it at `/ros_entrypoint.sh` without making it the entrypoint, for
  `docker run --entrypoint /ros_entrypoint.sh`.

- **`deploy/install-overlay-python-requirements.py [--wheel-dir <dir>] [roots…]`:**
  collects every `requires.txt` under the search roots (default `build` and
  `install`) and installs the deduplicated requirements in one pip call, under
  `pip-constraints.txt`. With `--wheel-dir <dir>` as the first arguments it runs
  `pip wheel` into that directory instead of installing. `scripts/ros-dep.sh`
  also uses it.

## Depends on

- [packages/runtime](../packages/runtime.md) (the deploy build input)

## Invariants & gotchas

- The deploy image's default command passes no launch arguments, so the control
  container starts `drqp_joystick_translator` but not `game_controller_node`.
  The on-robot joystick container runs only `game_controller_node`.
- `deploy/build.sh` tags its local build `ghcr.io/dr-qp/ros-deploy`, which
  differs from the `lyrical-ros-deploy` name that CI publishes and Ansible
  pulls.
- The `deploy` stage has no compiler, and some requirements (lgpio) publish no
  wheel for its Python. The wheels therefore come from the `builder` stage.
- The `builder` stage resets the shell to `bash -eo pipefail`. The desktop
  image's shell carries `-u`, and the ROS setup files read unset variables.
- A hook in `created.d/10-drqp-volumes` covers a fixed list of mount points. A
  volume added to `.devcontainer/devcontainer.json` must be added there too.
- The hooks read the checkout path from `DEV_WORKSPACE_FOLDER` and fail when it
  is unset; `60-drqp-virtualhere` is the exception and does not use it.
- The deploy image clones the repo from `GIT_REPO` at `GIT_SHA`, not from the
  build context, so a local build uses the pushed commit.

## Key references

Verified anchor points (line numbers as of 2026-12-15):

- `docker/ros/desktop/ros-desktop.Dockerfile:8` — pinned base image
- `docker/ros/desktop/ros-desktop.Dockerfile:14` — `ROS_DISTRO=lyrical`
- `docker/ros/desktop/ros-desktop.Dockerfile:22` — `COLCON_HOME`
- `docker/ros/desktop/ros-desktop.Dockerfile:39` — Ansible ROS setup in-image
- `docker/ros/desktop/ros-desktop.Dockerfile:61` — lifecycle hook install
- `docker/ros/desktop/hooks/created.d/10-drqp-volumes:10` — re-owned mount
  points
- `docker/ros/desktop/hooks/attached.d/50-drqp-rosdep:18` — `ros-dep.sh`
- `docker/ros/deploy/ros-deploy.Dockerfile:9` — `cacher` stage
- `docker/ros/deploy/ros-deploy.Dockerfile:37` — `DEPLOY_PACKAGE="drqp_brain"`
- `docker/ros/deploy/ros-deploy.Dockerfile:56` — wheel build in `builder`
- `docker/ros/deploy/ros-deploy.Dockerfile:83` — wheel-backed install in
  `deploy`
- `docker/ros/deploy/ros-deploy.Dockerfile:100` — default bringup command
- `docker/ros/deploy/install-overlay-python-requirements.py:89` — `--wheel-dir`
- `docker/ros/deploy/build.sh:4` — local image tag
- `.github/workflows/ci.yml:360` — published deploy image name
