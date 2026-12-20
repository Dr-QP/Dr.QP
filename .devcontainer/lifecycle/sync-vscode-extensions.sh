#!/usr/bin/env bash
# Clone or update the workspace's VS Code extension set before the editor
# attaches. A failure here, such as no network, must not stop the container.
set -uo pipefail

workspace="${DEV_WORKSPACE_FOLDER:?DEV_WORKSPACE_FOLDER is not set}"

if [[ ! -x "$workspace/scripts/workspace-extensions.sh" ]]; then
    echo "$workspace/scripts/workspace-extensions.sh is absent; skipping."
    exit 0
fi

if ! "$workspace/scripts/workspace-extensions.sh"; then
    echo "The VS Code extension sync failed; continuing without it." >&2
fi
