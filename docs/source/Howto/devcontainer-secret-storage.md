# Devcontainer secret storage

This page explains how secrets are stored inside the devcontainer, and what
that storage does and does not protect against.

## What is stored, and where

The devcontainer keeps three kinds of secrets:

- **docker/mcp secrets** — always served from the host's `docker-secrets-engine`
  socket, with no in-container fallback or import step. `.devcontainer/devcontainer-init.sh`
  detects the socket and `docker-compose.yml` mounts it directly into both the
  `devcontainer` and `mcp-gateway` services, where `DOCKER_SECRETS_ENGINE_SOCKET`
  names it. In the devcontainer that path is
  `/var/lib/drqp/docker-secrets-engine/engine.sock`. If the socket isn't present, a
  non-functional stub is mounted instead and docker/mcp secrets are simply
  unavailable until the host engine is running. Either way, these secrets never
  persist inside the container.
- **`gh auth login` tokens** — GitHub CLI credentials, in `gh`'s own
  `~/.config/gh/hosts.yml`, readable only by the `dev` account. The file is on the
  container's home volume, so it survives a rebuild and is not shared with other
  worktrees.
- **Claude Code logins** — in `/var/lib/agentdev/auth/claude`, on the
  `agentdev-agents-auth-<uid>-<gid>` volume. Every devcontainer of the same host
  user shares it, so a new worktree does not need a new login.

## The tradeoff: plain files, no keyring

The image runs no D-Bus Secret Service and no GNOME Keyring. An unlocked keyring
in a container protects a token no better than a file only its owner can read,
because any password that unlocks it would have to live in the same container.

### What this protects against

- Other accounts in the container reading the token.

### What actually protects the secrets

- **Host-level disk encryption** — on a typical single-user dev machine the
  volumes live on a host-encrypted disk (macOS FileVault, or the Docker Desktop
  VM disk). At rest, the files are protected by that layer.
- **Container/host isolation** — the files are only reachable by processes with
  access to the container's volumes.

For a single-user devcontainer this is an acceptable tradeoff.

## Hardening

If a token must not rest on disk in the container, do not log in there. Pass a
short-lived token through the environment for the session instead, for example
`GH_TOKEN`, sourced from the host keychain or 1Password.

## Summary

| Secret             | At rest in the container            | Shared across worktrees |
| ------------------ | ----------------------------------- | ----------------------- |
| docker/mcp secrets | No, served from the host socket     | Yes, it is the host's   |
| `gh` token         | Yes, `hosts.yml` on the home volume | No                      |
| Claude Code login  | Yes, on the shared auth volume      | Yes, per host user      |
