#!/usr/bin/env bash
# The engine creates each named volume owned by root. The workspace account must
# own the ones devcontainer.json mounts inside the checkout before anything
# builds into them. A caller that mounts none of them skips every entry.
set -euo pipefail

workspace="${DEV_WORKSPACE_FOLDER:?DEV_WORKSPACE_FOLDER is not set}"
owner="$(id -u):$(id -g)"

for mount_point in \
    "$workspace/.ansible" \
    "$workspace/.cache" \
    "$workspace/build" \
    "$workspace/install" \
    "$workspace/lcov" \
    "$workspace/log" \
    "$workspace/docs/_build" \
    "$workspace/.micromamba"; do
    if ! mountpoint -q "$mount_point"; then
        echo "$mount_point is not a mount; skipping its ownership fix."
        continue
    fi
    if [[ "$(stat -c '%u:%g' "$mount_point")" == "$owner" ]]; then
        continue
    fi
    echo "Re-owning $mount_point to $owner."
    sudo chown -R "$owner" "$mount_point"
done
