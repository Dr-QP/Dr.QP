---
type: architecture
description: Why the Mend-hosted Renovate app updates the pins instead of a bot in our own workflow, and which updates then need a commit from a person.
sources:
- id: config
  resource: .github/renovate.json
- id: validation
  resource: .github/workflows/validate-renovate-config.yml
- id: upstream
  resource: https://github.com/plume-works/agent-devcontainer/pull/1119
---

# The hosted Renovate app updates the pins

## Decision

The Mend-hosted Renovate app updates this repository's pins, as it does in the
`plume-works` repositories. It refreshes each lock file and digest in the commit
that bumps the version, but it runs no command of ours. An update that needs one
gets a commit from a person or an agent instead.

## Why

Few updates need such a commit, and running our own bot costs a workflow, a
GitHub App token with write access, and a pinned Renovate release.

## Rejected alternatives

- **Renovate in our own workflow, with a post-upgrade script** that runs the
  formatters and `iwe normalize`: only a formatter or iwe bump that changes
  files the bump did not touch needs the script.

## Consequences

- A clang-format, ruff or prettier bump that reformats files fails the
  `pre-commit` job until its branch holds the result of
  `pre-commit run --all-files`.
- An iwe bump that changes the normalized form fails CI until its branch holds
  the result of `iwe normalize`, run with the bumped iwe.
- Renovate stops updating a branch that carries such a commit. Each formatter
  and iwe therefore has a pull request of its own, outside the `mise tools`
  group.
- A new pin with a checksum must be one that a Renovate manager or datasource
  updates by itself.
- The hosted app picks its own Renovate release. The `renovate-config-validator`
  hook and `validate-renovate-config.yml` check `.github/renovate.json` at the
  release the hook pins, which can differ.
- The validation needs `--no-global`. Without it, the validator accepts global
  options that Renovate ignores in a repository's configuration.
