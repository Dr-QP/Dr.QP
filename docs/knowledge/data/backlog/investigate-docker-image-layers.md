---
type: task
description: The ROS desktop and deploy images each hold one very large layer, so a pull is slow and a change to anything in the step that makes it downloads the whole layer again.
stage: planned
priority: medium
created: 2026-12-30
sources:
- id: desktop
  resource: docker/ros/desktop/ros-desktop.Dockerfile
- id: deploy
  resource: docker/ros/deploy/ros-deploy.Dockerfile
- id: playbook
  resource: docker/ros/ansible/playbooks/20_ros_setup.yml
- id: services
  resource: docker/ros/ansible/playbooks/100_startup_service.yml
---

# Investigate the huge layers in the ROS Docker images

Docker downloads a layer as one unit. In both images, one `RUN` step makes most
of the image, so a change to anything in that step downloads all of it again.

Compressed `linux/arm64` sizes of the `edge` images built from commit
`a7855221`:

| Image                 | Total   | Largest layer | Step that makes it                                          |
| --------------------- | ------- | ------------- | ----------------------------------------------------------- |
| `lyrical-ros-desktop` | 3107 MB | 2481 MB       | The Ansible run of `20_ros_setup.yml`                       |
| `lyrical-ros-deploy`  | 1403 MB | 906 MB        | `rosdep install -t exec` for the overlay, and `python3-pip` |

The last `jazzy-ros-desktop:edge` has the same problem: 3375 MB in total, with
layers of 1848 MB and 1387 MB.

The deploy image matters most, because the robot services pull it each time they
start.

## Questions to answer

1. What fills each large layer? List the installed packages and the largest
   directories by size.
2. Which of it is not needed? For the deploy image, check for build tools,
   simulation, and GUI packages that the `exec` dependencies bring in.
   `rosdep install` also installs the packages that apt recommends, unless it is
   told not to.
3. Does the large layer change its digest when its packages do not change? If it
   does, each build makes the robot download it again.
4. Can the step be split into layers that change at different rates, such as the
   ROS base, the C/C++ toolchain, the Xpra desktop, and the workspace
   dependencies?

## Done when

The sizes above are explained, and each worthwhile change is filed as its own
task with the size that it saves, both for a first pull and for an update.
