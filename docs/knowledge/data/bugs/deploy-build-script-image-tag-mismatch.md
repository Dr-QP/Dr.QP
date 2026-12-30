---
type: bug
stage: pending
severity: low
description: docker/ros/deploy/build.sh tags local builds ghcr.io/dr-qp/ros-deploy, not the lyrical-ros-deploy name that CI publishes and Ansible pulls.
sources:
- id: build
  resource: docker/ros/deploy/build.sh
- id: ci
  resource: .github/workflows/ci.yml
---

# Bug: deploy build script uses the wrong image tag

## Symptom

A locally built deploy image is named `ghcr.io/dr-qp/ros-deploy`. The robot
services pull `ghcr.io/dr-qp/lyrical-ros-deploy:edge`, so a local build never
replaces what the robot runs. Pushing it would also create a stray package.

## Reproduction

1. Run `docker/ros/deploy/build.sh`.
2. `docker images` lists `ghcr.io/dr-qp/ros-deploy`, not
   `ghcr.io/dr-qp/lyrical-ros-deploy`.

## Root cause

`build.sh` hard-codes `IMAGE=ghcr.io/dr-qp/ros-deploy`. CI builds
`${REGISTRY}/dr-qp/${ROS_DISTRO}-ros-deploy`, and Ansible uses
`lyrical-ros-deploy:edge`.

## Potential solution

Set `IMAGE="ghcr.io/dr-qp/${ROS_DISTRO}-ros-deploy"` in `build.sh`. The script
already defines `ROS_DISTRO=lyrical`.

## Key references

- `docker/ros/deploy/build.sh › "IMAGE=ghcr.io/dr-qp/ros-deploy"`
- `.github/workflows/ci.yml#jobs.build-deploy-image` — publishes
  `<distro>-ros-deploy`
- `docker/ros/ansible/playbooks/100_startup_service.yml › "ghcr.io/dr-qp/lyrical-ros-deploy:edge"`
  — the image that the robot pulls
