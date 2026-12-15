---
type: codebase
description: The Docker Compose devcontainer — the lyrical-ros-desktop service, its mcp-gateway sidecar, the host-side init script, and the firewall allowlist; lifecycle commands come from the image.
source: .devcontainer
source_digest: sha256:587749ab57c34db61b717d11bb90eca1ea2ce49e386823871b8153bd2a91ccce
verified:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
stale_after: 2027-03-15
generated:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
sources:
- id: code
  resource: .devcontainer
---

# devcontainer

The supported development environment. It is a Docker Compose devcontainer: the
`devcontainer` service runs `ghcr.io/dr-qp/lyrical-ros-desktop:edge` with the
workspace at `/opt/ros/overlay_ws`, next to a `mcp-gateway` sidecar
(`docker/mcp-gateway`). The directory is a tracked path of the
`plume-works/agent-devcontainer` template (root `.agent.metadata.json`).

## Public surface

- `devcontainer.json`:
  - `initializeCommand` → `devcontainer-init.sh`.
  - `dockerComposeFile`: `docker-compose.yml`, then the repo-root
    `devcontainer-compose-pins.yml`, which overrides the service image with the
    pin Renovate manages.
  - It declares no features, lifecycle commands, or remote user. The image
    metadata of the `agentdev-devcontainer` base supplies the lifecycle
    commands, `waitFor`, the `dev` remote user, privileged mode, and the volumes
    for `/home/dev`, `/var/lib/docker`, and `/var/lib/containerd`.
  - `containerEnv`: `ENABLE_FIREWALL` (`false`), `DEVCONTAINER_ID`,
    `DEV_WORKSPACE_FOLDER`, `AGENTDEV_VENV_ROOT`
    (`/home/dev/.local/share/uv/venvs`), and `CTEST_PARALLEL_LEVEL`.
  - Forwards port 14500 (Xpra HTML5).
  - Eight named volumes mounted inside the checkout: `.ansible`, `.cache`,
    `build`, `install`, `lcov`, `log`, `docs/_build`, and `.micromamba`.
- `docker-compose.yml`: the `devcontainer` and `mcp-gateway` services.
  - The devcontainer runs `privileged: true` for the nested Docker engine, GPU
    rendering, and TTY servo access. It sets no `init` or `command`; the image's
    systemd is PID 1.
  - It mounts the checkout at its host path, at `/opt/ros/overlay_ws`, and at
    `/workspaces/<basename>`, the path the Coder agent and template tooling
    expect. The git common dir is mounted at its host path so worktree checkouts
    resolve.
  - The external volume `agentdev-agents-auth` is mounted at
    `/var/lib/agentdev/auth` and holds Claude's credentials, shared by every
    devcontainer of the host user's UID and GID.
  - The host's Docker MCP directory and secrets-engine socket are mounted
    read-only under `/var/lib/drqp/`; `.extra-ca.crt` is mounted at
    `/etc/agentdev/extra-ca.crt`.
  - `mcp-gateway` is in the `mcp` Compose profile and serves SSE on port 8811
    over the Compose network, with no host-published port.
- `devcontainer-init.sh`: runs on the host and writes `.devcontainer/.env` and
  `.devcontainer/.extra-ca.crt`.
- `firewall-allowlist.txt`: the allowed destinations, read at container start by
  `agentdev-runtime firewall apply`.

## How it works

**`devcontainer-init.sh`:**

1. Starts `.env` from `local.env` when that file exists, otherwise empty.
2. Creates the Docker volume `agentdev-agents-auth-<uid>-<gid>` and writes its
   name as `AGENTDEV_AUTH_VOLUME`.
3. Writes `GIT_REPO` (the git common dir), `LOCAL_WORKSPACE_FOLDER`,
   `WORKSPACE_BASENAME`, and `CONTAINER_HOSTNAME`. The hostname is
   `coder-<workspace>` under Coder, `vscode-<host>-<checkout>` under VS Code,
   and `cli-<host>-<checkout>` otherwise, lowercased and cut to 63 characters.
4. Writes `.extra-ca.crt` from `AGENTDEV_EXTRA_CA_CERTS`, or leaves it empty. An
   unreadable path fails the init.
5. When `~/.docker/mcp` exists, writes `HOST_MCP_DIR`, `CONTAINER_MCP_DIR`, and
   `COMPOSE_PROFILES=mcp`; otherwise it creates the stub directory the mounts
   fall back to. It writes the secrets-engine socket paths when the host socket
   exists.

**Lifecycle phases.** The image runs the create, start, and attach commands.
This workspace's additions to those phases are the hooks in
`docker/ros/desktop/hooks/`, built into the image (see
[docker/ros](docker/ros.md)).

## Depends on

- [docker/ros](docker/ros.md) (the desktop image and its lifecycle hooks)

## Invariants & gotchas

- A lifecycle command declared in `devcontainer.json` as well as in the image
  metadata runs two times.
- The engine creates the named volumes owned by root. The image's
  `created.d/10-drqp-volumes` hook re-owns them to the `dev` account from a
  fixed list, so a new mount in `devcontainer.json` must be added to that list.
- `UV_PROJECT_ENVIRONMENT` must stay unset: uv ignores a checkout's `.venv`
  while it is set.
- The firewall is opt-in. It is installed in the image and inert unless
  `ENABLE_FIREWALL` is `"true"`.
- `docker-compose.yml` carries the image tag only. A direct `docker compose`
  call needs `-f devcontainer-compose-pins.yml` as well to get the pin.
- The `agentdev-agents-auth` volume is declared `external`, so Compose fails
  when `devcontainer-init.sh` has not created it.

## Key references

Verified anchor points (line numbers as of 2026-12-15):

- `.devcontainer/devcontainer.json:3` — `initializeCommand`
- `.devcontainer/devcontainer.json:7` — `dockerComposeFile` with the pins file
- `.devcontainer/devcontainer.json:11` — compose `service`
- `.devcontainer/devcontainer.json:12` — lifecycle commands come from the image
- `.devcontainer/devcontainer.json:28` — `ENABLE_FIREWALL`
- `.devcontainer/devcontainer.json:50` — in-checkout volume mounts
- `.devcontainer/docker-compose.yml:6` — `mcp` profile
- `.devcontainer/docker-compose.yml:58` — desktop image
- `.devcontainer/docker-compose.yml:69` — `privileged: true`
- `.devcontainer/docker-compose.yml:96` — `/workspaces/<basename>` mount
- `.devcontainer/docker-compose.yml:109` — shared auth volume mount
- `.devcontainer/docker-compose.yml:130` — external auth volume declaration
- `.devcontainer/devcontainer-init.sh:21` — auth volume creation
- `.devcontainer/devcontainer-init.sh:33` — container hostname selection
- `.devcontainer/devcontainer-init.sh:48` — `WORKSPACE_BASENAME`
- `.devcontainer/devcontainer-init.sh:56` — extra CA handling
- `.devcontainer/firewall-allowlist.txt:2` — allowlist consumer
- `devcontainer-compose-pins.yml:18` — pinned service image
