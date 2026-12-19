# ros_shell_setup

Adds this workspace's ROS shell integration to bash and fish, system-wide:

- `ros2_activate` and `ros2_ws` aliases in `/etc/bash.bashrc`;
- `/etc/fish/conf.d/ros.fish`, providing `ros2_activate`, `ros2_ws`,
  `xpra_display`, and `ros2`/`colcon`/`rosidl`/`ament_index` tab completion.

Nothing is written into a home directory. The development image mounts the
account's home as a per-container volume, which is populated once, so
image-time files there would not reach a container whose volume already
exists.

## Requirements

`fish` and `bash` on the host. `ros.fish` sources ROS's bash setup scripts
through its own `ros_bash_source` function, so no fish plugin is needed.

## Role Variables

| Variable     | Source       | Purpose                                     |
| ------------ | ------------ | ------------------------------------------- |
| `ros_distro` | `group_vars` | ROS distribution sourced by `ros2_activate` |
