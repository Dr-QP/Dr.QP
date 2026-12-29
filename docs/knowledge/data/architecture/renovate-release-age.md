---
type: architecture
description: Which shared decisions set how long Renovate and uv wait before they take a release, and what that means in this repository.
sources:
- id: config
  resource: .github/renovate.json
- id: uv
  resource: pyproject.toml
- id: standard
  resource: https://github.com/plume-works/agent-main/blob/main/docs/knowledge/data/adr/0001-one-renovate-standard-for-every-repository.md
- id: lock-files
  resource: https://github.com/plume-works/agent-main/blob/main/docs/knowledge/data/adr/0002-uv-and-bun-hold-lock-files-for-3-days.md
---

# Renovate waits before it merges a release

## Decision

Two shared decisions of `plume-works/agent-main` set the wait:

- **ADR-0001, One Renovate standard for every repository:** a release waits 3
  days, and an `x.y.0` release waits 10 days. An update of any size then merges
  on its own once the required checks pass. `.github/renovate.json` takes these
  rules from the shared preset.
- **ADR-0002, uv and Bun hold the packages of a lock file for 3 days:** uv
  applies its own wait to `uv.lock`, through `exclude-newer` in
  `pyproject.toml`. It covers every package from PyPI, for Renovate and for a
  person who runs `uv lock`. Git and path sources are not affected.

The one rule of this repository keeps `lyrical-ros-desktop` without a digest in
`.devcontainer/docker-compose.yml`. A change to that file builds the image, so a
digest there would start the build that replaces it, without end.
`.devcontainer/docker-compose.pins.yml` holds the digest, and the `ros` path
filter leaves it out.

## Why

The checks cannot catch every bad release. On a `mise.toml` bump, CI runs the
new tools only through what the hooks and workflows call.

## Consequences

- Renovate proposes an update in any run, up to its limit of 10 open pull
  requests.
- A Python security fix waits until it is 3 days old. Until then, uv either
  fails or keeps the old version without an error. For an urgent fix, set
  `exclude-newer-package = { <name> = false }` under `[tool.uv]`, and remove it
  once the release is 3 days old. Removed earlier, uv moves the package back.
- uv has one wait for all versions, so lock file maintenance takes an `x.y.0`
  release after 3 days, not 10.
