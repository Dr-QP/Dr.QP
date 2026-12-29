---
type: guide
description: What a person does for a dependency update that the hosted Renovate app cannot finish on its own.
sources:
- id: config
  resource: .github/renovate.json
- id: uv
  resource: pyproject.toml
- id: standard
  resource: https://github.com/plume-works/agent-main/blob/main/docs/knowledge/data/adr/0001-one-renovate-standard-for-every-repository.md
- id: lock-files
  resource: https://github.com/plume-works/agent-main/blob/main/docs/knowledge/data/adr/0002-uv-and-bun-hold-lock-files-for-3-days.md
- id: upstream
  resource: https://github.com/plume-works/agent-devcontainer/pull/1119
---

# Update a pinned dependency that Renovate cannot finish

The Mend-hosted Renovate app updates the pins, the lock files, and the digests.
It runs no command of this repository, because few updates need one, and a bot
of our own costs a workflow, a token with write access, and a pinned Renovate
release. Two shared decisions set how long a release waits before it merges on
its own: [ADR-0001 of
agent-main](https://github.com/plume-works/agent-main/blob/main/docs/knowledge/data/adr/0001-one-renovate-standard-for-every-repository.md)
for Renovate, and [ADR-0002 of
agent-main](https://github.com/plume-works/agent-main/blob/main/docs/knowledge/data/adr/0002-uv-and-bun-hold-lock-files-for-3-days.md)
for `uv.lock`.

Renovate stops updating a branch that has a commit from someone else. Each
formatter and iwe therefore has a pull request of its own.

## A clang-format, ruff, or prettier bump fails the pre-commit job

The new version formats files that the bump did not touch.

1. Check out the branch of the pull request.
2. Run `pre-commit run --all-files`, and commit the result.

## An iwe bump fails the knowledge base validation

The new version changes the normalized form.

1. Check out the branch, and run `mise install` to get the new iwe.
2. Run `iwe normalize`, and commit the result.

## A Python security fix is less than 3 days old

uv fails or keeps the old version without an error.

1. Set `exclude-newer-package = { <name> = false }` next to
   `pyproject.toml#tool.uv.exclude-newer`, and lock again.
2. Remove it once the release is 3 days old. Removed earlier, uv moves the
   package back.

uv has one wait for all versions, so lock file maintenance takes an `x.y.0`
release after 3 days, not 10.

## A new pin

- A pin with a checksum must be one that a Renovate manager or datasource
  updates by itself.
- Never add a digest for `lyrical-ros-desktop` to
  `.devcontainer/docker-compose.yml`. A change to that file builds the image, so
  the digest would start the build that replaces it, without end.
  `.devcontainer/docker-compose.pins.yml` holds the digest, and the `ros` path
  filter leaves it out.

## A change to the Renovate configuration

`.pre-commit-config.yaml › "id: renovate-config-validator"` is not the release
that the hosted app runs, so a configuration that passes can still fail there.
Keep `--no-global`: without it, the validator accepts options that Renovate
ignores in a repository.
