---
type: bug
stage: done
severity: medium
description: Renovate's post-upgrade task formatted only the files a bump changed, so a new formatter version failed the all-files pre-commit job on files the bump did not touch.
sources:
- id: post-upgrade
  resource: scripts/renovate-post-upgrade.sh
- id: renovate-config
  resource: .github/renovate.json
- id: primary-checks
  resource: .github/workflows/primary-checks.yml
- id: pr-766
  resource: https://github.com/Dr-QP/Dr.QP/pull/766
---

# Bug: Renovate formatter bumps fail pre-commit

## Symptom

Renovate PRs that move a formatter stay open with a failing `pre-commit` job:
#756 (prettier), #760 (ruff), #761 (clang-format), and #766 (iwe). #766 also
fails `Validate knowledge base`. Rebasing does not help.

## Reproduction

1. Change only the prettier version in `.pre-commit-config.yaml` to 3.10.3.
2. Run `scripts/renovate-post-upgrade.sh`. It changes no other file.
3. `pre-commit run prettier --all-files` rewrites two Markdown files and fails.

## Root cause

CI runs `pre-commit run --all-files`. The post-upgrade task ran the hooks only
on the files the bump changed, and `fileFilters` dropped edits outside a short
list of paths. For a `mise.toml` bump, the task also ran the tools the base
branch pins instead of the bumped ones.

`iwe-normalize` fails next to any other rewriting hook because it ends in
`git diff --exit-code`. Alone, its failure means iwe itself rewrote documents.

## Fix

When the bump changes `.pre-commit-config.yaml` or `mise.toml`, the task runs
the clang-format, ruff, and prettier hooks on every file. For `mise.toml` it
first installs the bumped tools and puts them on `PATH`, and it ends with
`iwe normalize`. `fileFilters` is gone, so Renovate commits every file the task
changes.

## Key references

Verified anchor points (line numbers as of 2026-12-25):

- `scripts/renovate-post-upgrade.sh:32` — installs the bumped tools
- `scripts/renovate-post-upgrade.sh:56` — repository-wide formatter loop
- `scripts/renovate-post-upgrade.sh:63` — `iwe normalize`
- `.github/workflows/renovate.yml:116` — GitHub token for `mise install`
