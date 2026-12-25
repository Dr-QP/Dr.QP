#!/usr/bin/env bash
# Renovate's one post-upgrade task: format what a bump changed, and the whole repository
# when the bump moves a formatter, so the branch passes CI without a foreign commit that
# would stop Renovate updating it.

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

bumps()
{
  [[ " ${bumped[*]} " == *" $1 "* ]]
}
bumped=("${changed[@]}")

# PATH holds the tools the base branch pins; put the bumped ones first. Renovate passes
# only basic variables to this script, so the trust setting cannot come from the workflow.
if bumps mise.toml; then
  export MISE_TRUSTED_CONFIG_PATHS="$PWD"
  mise install --yes >&2
  tool_paths=$(mise bin-paths)
  export PATH="${tool_paths//$'\n'/:}:$PATH"
fi

# pre-commit through uv (uv.lock pins it), not whatever the image ships. Only its own
# group: the Renovate image cannot build the lgpio and pygame source distributions.
# Post-upgrade runs on the base branch, so the default-branch commit guard must not fire.
# Renovate's artifact comment shows only stderr, so send pre-commit's report there.
export SKIP="${SKIP:+${SKIP},}no-commit-to-branch"
pre_commit()
{
  uv run --frozen --only-group pre-commit pre-commit run "$@" >&2
}

if ! pre_commit --files "${changed[@]}"; then
  mapfile -t changed < <(changed_files)
  pre_commit --files "${changed[@]}"
fi

# CI checks every file, and a new formatter version can reformat files the bump did not
# touch. Only the formatters run here: other hooks need packages this image cannot build.
# mise.toml counts because it pins the Bun that runs Prettier.
if bumps .pre-commit-config.yaml || bumps mise.toml; then
  for hook in clang-format ruff-format ruff prettier; do
    pre_commit "$hook" --all-files || pre_commit "$hook" --all-files
  done
fi

# Not the iwe-normalize hook: that one fails on any uncommitted change, such as the bump.
if bumps mise.toml; then
  iwe normalize >&2
fi
