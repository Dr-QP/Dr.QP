---
type: codebase
description: Ansible playbooks and roles that install ROS 2 into images and hosts, prepare the Raspberry Pi, and run the robot stack as systemd-managed containers.
source: docker/ros/ansible
source_digest: sha256:0d29698072cc8a2bb7592161bf32618bfcafa22c05607acce882f19cfc462b7a
verified:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
stale_after: 2027-03-15
generated:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
sources:
- id: code
  resource: docker/ros/ansible
---

# ansible

"Ansible playbooks to set up a ROS 2 development environment." They also
provision the robot. The user guide is `docs/source/GettingStarted/ansible.md`.

## Public surface

- Inventories: `localhost.yml`, `real-robots.yml`, `virtual-bots.yml`.
- Numbered playbooks, run in order:
  - `0_start_virtual_bots` and `9999_stop_virtual_bots`
  - `1_pam_ssh_agent_auth`
  - `5_raspberry_pi_setup`: SC16IS752 overlay in `config.txt`, power settings,
    and networkd wait.
  - `10_install_docker`
  - `20_ros_setup`: the role chain `extra_facts` → `cmake_system` (source
    installs only) → `ros_repo` and `osrf_repo` → `ros_dev_tools` →
    `ros_shell_setup` → `colcon_setup` → `rosdep` → prebuilt or source ROS
    install → `ros_patches` → `ros_dependencies` → `clang` →
    `virtualhere_usb_client` (only when `install_virtualhere_usb_client` is
    true). `ros_distro` comes from `playbooks/group_vars/all.yml` and is
    `lyrical`.
  - `100_startup_service`
  - `200_pair_controller`
- 17 roles under `roles/`.

## How it works

`20_ros_setup` provisions a robot host directly. The desktop image build runs
the same playbook on top of `ghcr.io/plume-works/agentdev-devcontainer`, which
supplies the generic environment, so there the playbook adds only ROS and the
compiler toolchain. The roles that the image build parameterizes:

- `ros_dev_tools` installs the C/C++ build toolchain, the colcon extensions, the
  `ament_flake8` plugins, the pytest plugins, `ros-dev-tools`, `rosdep`, and
  `vcstool`. `ros_distro` selects the Gazebo transport bindings:
  `python3-gz-transport13` for Jazzy, `15` for later distributions.
- `ros_shell_setup` writes the `ros2_activate` and `ros2_ws` shell integration
  system-wide, to `/etc/bash.bashrc` and `/etc/fish/conf.d/ros.fish`. Nothing
  goes into a home directory.
- `colcon_setup` takes `colcon_setup_home`: the directory for colcon's mixins
  and metadata. Empty keeps colcon's default `~/.colcon`.
- `rosdep` takes `rosdep_update_user_cache` (default `true`): whether to run
  `rosdep update` for `ros_user`.
- `clang` installs the requested version from the distribution's archive when it
  carries it, and from apt.llvm.org otherwise. It adds Clang to `PATH` through
  `/etc/bash.bashrc` and `/etc/fish/conf.d/clang.fish`.

`100_startup_service` installs three systemd units:

- `drqp-control-service`: runs `ghcr.io/dr-qp/lyrical-ros-deploy:edge` with host
  networking, IPC, and PID. It passes every `/dev/ttySC*` device and adds the
  dialout group.
- `drqp-joystick-service`: a watch loop that restarts a second container running
  `ros2 run drqp_joy game_controller_node` whenever the set of input devices
  changes.
- `drqp-docker-prune-service`.

## Depends on

- [docker/ros](../ros.md) (the deploy image)

## Invariants & gotchas

- Docker cannot hot-plug `/dev/input/event*`, even with `--privileged`. The
  joystick therefore runs in its own container that restarts on reconnect.
- The containers run as the host's primary user and group, so that shared-memory
  DDS works across them.
- When `colcon_setup_home` is set, the same path must be exported as
  `COLCON_HOME` wherever colcon runs.
- `extra_facts` asserts that `ros_distro` is defined; it is the fail-fast guard
  of `20_ros_setup`.

## Key references

Verified anchor points (line numbers as of 2026-12-15):

- `docker/ros/ansible/playbooks/100_startup_service.yml:35` — deploy image tag
- `docker/ros/ansible/playbooks/100_startup_service.yml:68` — control container
  `docker run`
- `docker/ros/ansible/playbooks/100_startup_service.yml:124` — joystick
  container command
- `docker/ros/ansible/playbooks/20_ros_setup.yml:20` — ROS setup role chain
- `docker/ros/ansible/playbooks/group_vars/all.yml:3` — `ros_distro`
- `docker/ros/ansible/roles/colcon_setup/defaults/main.yml:4` —
  `colcon_setup_home`
- `docker/ros/ansible/roles/rosdep/tasks/main.yml:27` —
  `rosdep_update_user_cache`
- `docker/ros/ansible/playbooks/5_raspberry_pi_setup.yml:23` — SC16IS752
  `config.txt`
