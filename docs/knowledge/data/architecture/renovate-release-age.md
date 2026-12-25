---
type: architecture
description: Why Renovate waits 3 days before it merges a release, 10 days for an x.y.0 release, how uv applies the wait to uv.lock, which updates skip it, and why updates come once a day.
sources:
- id: config
  resource: .github/renovate.json
- id: workflow
  resource: .github/workflows/renovate.yml
- id: uv
  resource: pyproject.toml
- id: origin
  resource: https://github.com/plume-works/images/blob/main/docs/adr/0019-renovate-release-wait.md
- id: upstream
  resource: https://github.com/plume-works/agent-devcontainer/pull/1108
---

# Renovate waits before it merges a release, and proposes updates once a day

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
  stability check would stay pending forever. uv applies the wait to the
  packages instead.
- **Security fixes:** Renovate's `vulnerabilityAlerts` defaults remove the wait.
  Python packages are the exception, because uv still holds them.

uv applies its own 3-day wait to `uv.lock`, through `exclude-newer` in
`pyproject.toml`. It covers every package from PyPI, for Renovate and for a
person who runs `uv lock`. Git and path sources are not affected.

Renovate proposes new updates once a day, in its daily scheduled run, and in any
other run between 03:00 and 04:59 UTC. A push to `main` outside those hours does
not propose them. The `lyrical-ros-desktop` and `agentdev-devcontainer` digests
and security fixes come in any run. A person can take another update sooner
through its checkbox on the Dependency Dashboard.

Lock file maintenance is the exception: outside the daily run it keeps
Renovate's own schedule, before 04:00 UTC on Monday.

## Why

The checks cannot catch every bad release. On a `mise.toml` bump, CI runs the
new tools only through what the hooks and workflows call.

The 10-day rule uses `matchJsonata` on `version` and `newVersion`. Renovate does
not know `newValue` when it filters releases by age, so a `matchNewValue` rule
lets an `x.y.0` release through after the global 3 days.

The bot also runs on every push to `main`, so without a window each merge can
open and start CI for more pull requests. GitHub starts scheduled runs hours
late, so the daily run ignores the window: `renovate.yml` sets `RENOVATE_FORCE`
for it. Waiting runs queue instead of replacing each other, so a push cannot
take the place of the daily run.

Renovate's default limit of two new pull requests an hour is off. With one run a
day, it would be a limit of two a day.

## Rejected alternatives

- **No wait:** a release can merge minutes after it is published.
- **The same wait for every release:** it treats an `x.y.0` release like a bug
  fix release.
- **`UV_EXCLUDE_NEWER` in the Renovate workflow only:** uv records the wait in
  `uv.lock`, so `uv lock --check` and `uv run --locked` fail wherever the
  variable is not set.
- **Proposing updates on every run of the bot:** a day with many merges becomes
  a day with many dependency pull requests.

## Consequences

- A new dependency whose source has no release timestamp stays pending until a
  package rule sets its `minimumReleaseAge` to `null`.
- A Python security fix waits until it is 3 days old. Until then, uv either
  fails or keeps the old version without an error. For an urgent fix, set
  `exclude-newer-package = { <name> = false }` under `[tool.uv]`, and remove it
  once the release is 3 days old. Removed earlier, uv moves the package back.
- uv has one wait for all versions, so lock file maintenance takes an `x.y.0`
  release after 3 days, not 10.
- The daily run also ignores the Monday schedule of lock file maintenance, so
  `uv.lock` is refreshed daily.
- A daily run can open several pull requests at once, up to Renovate's limit of
  10 open ones.
