---
type: architecture
description: Why Renovate waits 3 days before it merges a release, 10 days for an x.y.0 release, and which updates skip the wait.
sources:
- id: config
  resource: .github/renovate.json
- id: origin
  resource: https://github.com/plume-works/images/blob/main/docs/adr/0019-renovate-release-wait.md
- id: upstream
  resource: https://github.com/plume-works/agent-devcontainer/pull/1108
---

# Renovate waits before it merges a release

## Decision

Renovate merges an update on its own once the required checks pass, but only
when the release is old enough:

- **3 days** for a release, bug fix releases included.
- **10 days** for an `x.y.0` release, since those usually have the most bugs. A
  version of another shape, such as `v2.7` or `v0.12.0.1`, waits 3 days.

While an `x.y.0` release waits, Renovate proposes the newest older release that
has passed its own wait, if there is one.

These updates skip the wait:

- **`lyrical-ros-desktop` and `agentdev-devcontainer` digests:** the registry
  does not say when a digest was published, and the pipelines that build these
  images test them.
- **The `plume-works/quill-gha` commit:** Renovate gets no timestamp for it, so
  the update would stay pending forever.
- **Lock file maintenance:** a refresh has no release timestamp, so its
  stability check would stay pending forever.
- **Security fixes:** Renovate's `vulnerabilityAlerts` defaults remove the wait.

## Why

The checks cannot catch every bad release. On a `mise.toml` bump, CI runs the
new tools only through what the hooks and workflows call.

The 10-day rule uses `matchJsonata` on `version` and `newVersion`. Renovate does
not know `newValue` when it filters releases by age, so a `matchNewValue` rule
lets an `x.y.0` release through after the global 3 days.

## Rejected alternatives

- **No wait:** a release can merge minutes after it is published.
- **The same wait for every release:** it treats an `x.y.0` release like a bug
  fix release.

## Consequences

- A new dependency whose source has no release timestamp stays pending until a
  package rule sets its `minimumReleaseAge` to `null`.
- Lock file maintenance can bring in a release of any age. It refreshes
  `uv.lock` with `uv`, which takes the newest versions the constraints allow.
