#!/usr/bin/env bash
set -euo pipefail

script_dir=$(dirname "${BASH_SOURCE[0]}")

# A caller that runs initializeCommand through `/bin/sh -c` may pass no HOME. The host
# MCP/secrets integration below is a local Docker Desktop convenience keyed off $HOME;
# under `set -u` an unbound HOME aborts the whole init. Default it to empty so those
# host-path `-d`/`-S` probes fall through to their stub branches.
: "${HOME:=}"

if [[ -f "$script_dir/local.env" ]]; then
    cp -f "$script_dir/local.env" "$script_dir/.env"
else
    rm -f "$script_dir/.env"
    touch "$script_dir/.env"
fi

# Claude's credentials outlive every Compose project and are shared only by containers
# remapped to the same host UID and GID; docker-compose.yml declares the volume external.
auth_volume="agentdev-agents-auth-$(id -u)-$(id -g)"
docker volume create "$auth_volume" >/dev/null
echo "AGENTDEV_AUTH_VOLUME=$auth_volume" >> "$script_dir/.env"

gitdir=$(realpath "$(git rev-parse --git-common-dir)")
echo "GIT_REPO=$gitdir" >> "$script_dir/.env"

LOCAL_WORKSPACE_FOLDER=$(realpath "$script_dir/..")
# Remote Control names its environment after this hostname.
host="${HOSTNAME:-$(hostname)}"
host="${host%%.*}"
stem="$(basename "$LOCAL_WORKSPACE_FOLDER")"
if [[ -n "${CODER_WORKSPACE_NAME:-}" ]]; then
    container_hostname="coder-$CODER_WORKSPACE_NAME"
elif [[ -n "${VSCODE_PID:-}" || -n "${VSCODE_IPC_HOOK:-}" ]]; then
    container_hostname="vscode-$host-$stem"
else
    container_hostname="cli-$host-$stem"
fi
container_hostname="$(printf '%s' "$container_hostname" | tr '[:upper:]' '[:lower:]' | tr -cs 'a-z0-9' '-')"
container_hostname="${container_hostname#-}"
container_hostname="${container_hostname:0:63}"
container_hostname="${container_hostname%-}"
{
    echo "LOCAL_WORKSPACE_FOLDER=$LOCAL_WORKSPACE_FOLDER"
    # Compose has no equivalent of devcontainer.json's ${localWorkspaceFolderBasename},
    # so export it here for the /workspaces/<basename> mount in docker-compose.yml.
    echo "WORKSPACE_BASENAME=$(basename "$LOCAL_WORKSPACE_FOLDER")"
    echo "CONTAINER_HOSTNAME=$container_hostname"
} >> "$script_dir/.env"

# The CA of a proxy that intercepts TLS, for the runtime to trust.
# Always written, empty when the host names none, so Compose bind-mounts a file.
extra_ca="$script_dir/.extra-ca.crt"
: > "$extra_ca"
if [[ -n "${AGENTDEV_EXTRA_CA_CERTS:-}" ]]; then
    if [[ ! -r "$AGENTDEV_EXTRA_CA_CERTS" ]]; then
        echo "devcontainer-init: AGENTDEV_EXTRA_CA_CERTS=$AGENTDEV_EXTRA_CA_CERTS is not readable" >&2
        exit 1
    fi
    cat "$AGENTDEV_EXTRA_CA_CERTS" > "$extra_ca"
fi

# CONTAINER_MCP_DIR is the path inside the mcp-gateway sidecar, whose HOME is /root. The
# devcontainer service mounts the same host directory at a fixed path of its own; see
# docker-compose.yml.
HOST_MCP_DIR="$HOME/.docker/mcp"
CONTAINER_MCP_DIR="/root/.docker/mcp"
if [[ -d "$HOST_MCP_DIR" ]]; then
    {
        echo "HOST_MCP_DIR=$HOST_MCP_DIR"
        echo "CONTAINER_MCP_DIR=$CONTAINER_MCP_DIR"
        echo "COMPOSE_PROFILES=mcp"
    } >> "$script_dir/.env"
    # Ensure the secrets socket stub exists so Docker Compose always bind-mounts a file,
    # not a directory (Linux creates a directory when the source path is missing).
    touch "/tmp/stub-secrets-engine.sock"
else
    # Ensure the container MCP dir exists to avoid bind mount errors, even if empty.
    mkdir -p "/tmp/stub-mcp"
fi

# docker/mcp/ secrets are served to the containers by mounting the host's
# docker-secrets-engine socket directly (see HOST_SECRETS_SOCKET below); the
# gateway and the devcontainer service both talk to that socket, so no
# secret export/import step is needed here. DOCKER_SECRETS_ENGINE_SOCKET is the
# path inside the mcp-gateway sidecar.
HOST_SECRETS_SOCKET="$HOME/Library/Caches/docker-secrets-engine/engine.sock"
DOCKER_SECRETS_ENGINE_SOCKET="/root/.cache/docker-secrets-engine/engine.sock"
if [[ -S "$HOST_SECRETS_SOCKET" ]]; then
    {
        echo "HOST_SECRETS_SOCKET=$HOST_SECRETS_SOCKET"
        echo "DOCKER_SECRETS_ENGINE_SOCKET=$DOCKER_SECRETS_ENGINE_SOCKET"
    } >> "$script_dir/.env"
else
    touch "/tmp/stub-secrets-engine.sock"
fi
