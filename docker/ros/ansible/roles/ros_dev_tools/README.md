# ros_dev_tools

Installs the apt packages this workspace builds and tests with: the C/C++ build
toolchain, the Python packaging tools, `ffmpeg`, the colcon extensions, the `ament_flake8` plugin set, the pytest
plugins, `ros-dev-tools`, `rosdep`, `vcstool`, and the C++ libraries ROS 2
packages link against.

This role is deliberately only the **delta** over the base image
(`ghcr.io/plume-works/agentdev-devcontainer`). That image ships git, gh, jq and
mise, but no compiler, CMake or Ninja. `mise.toml` pins uv, bun, pre-commit and
the linters, which the checkout installs for itself. Before
adding a package here, check that the base image does not already provide it: a
duplicate installs fine but hides drift between the two.

## Requirements

Run after `ros_repo` and `osrf_repo`: `ros-dev-tools` and the `python3-colcon-*`
packages come from the ROS 2 apt repository, and the `python3-gz-transport*`
bindings from the OSRF repository.

## Role Variables

| Variable     | Source       | Purpose                                                                                         |
| ------------ | ------------ | ----------------------------------------------------------------------------------------------- |
| `ros_distro` | `group_vars` | Selects the Gazebo transport bindings: `python3-gz-transport13` for Jazzy, `15` for later ones. |
