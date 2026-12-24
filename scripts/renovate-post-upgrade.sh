#!/usr/bin/env bash
# Renovate's one post-upgrade task: format what a bump changed, so the branch passes CI
# without a foreign commit that would stop Renovate updating it.

set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

# Renovate's edits are uncommitted in its clone, so the diff against HEAD is the bump.
changed_files()
{
  git diff --name-only --diff-filter=d HEAD
  git ls-files --others --exclude-standard
}

mapfile -t changed < <(changed_files)
if [[ ${#changed[@]} -eq 0 ]]; then
  exit 0
fi

# pre-commit through uv (uv.lock pins it), not whatever the image ships. Only its own
# group: the Renovate image cannot build the lgpio and pygame source distributions.
# Post-upgrade runs on the base branch, so the default-branch commit guard must not fire.
# hadolint-docker bind-mounts this clone into a container started on the host's Docker
# daemon, which cannot see the clone's path; Super-Linter still lints Dockerfiles in CI.
# Renovate's artifact comment shows only stderr, so send pre-commit's report there.
export SKIP="${SKIP:+${SKIP},}no-commit-to-branch,hadolint-docker"
if ! uv run --frozen --only-group pre-commit pre-commit run --files "${changed[@]}" >&2; then
  mapfile -t changed < <(changed_files)
  uv run --frozen --only-group pre-commit pre-commit run --files "${changed[@]}" >&2
fi
