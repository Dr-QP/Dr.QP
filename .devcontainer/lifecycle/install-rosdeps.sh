#!/usr/bin/env bash
# Resolve the workspace's ROS package dependencies each time an editor attaches,
# so a package.xml change since the image was built is picked up.
set -euo pipefail

workspace="${DEV_WORKSPACE_FOLDER:?DEV_WORKSPACE_FOLDER is not set}"

if [[ ! -x "$workspace/scripts/ros-dep.sh" ]]; then
    echo "$workspace/scripts/ros-dep.sh is absent; skipping."
    exit 0
fi

# The rosdep cache is on the home volume, which starts without one.
if [[ ! -d "$HOME/.ros/rosdep/sources.cache" ]]; then
    rosdep update
fi

"$workspace/scripts/ros-dep.sh"
