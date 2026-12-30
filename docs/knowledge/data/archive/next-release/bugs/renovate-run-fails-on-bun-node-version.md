---
type: bug
stage: done
severity: low
description: Every Renovate workflow run ends in failure after finishing its work, because Bun reports a Node.js version below the range Renovate supports.
sources:
- id: renovate-workflow
  resource: .github/workflows/renovate.yml
- id: renovate-run
  resource: https://github.com/Dr-QP/Dr.QP/actions/runs/51673399663
---

# Bug: Renovate run fails on Bun's Node version

## Symptom

The `Run Renovate` step exits 1 although Renovate logs `"result": "done"` and
updates its branches. A real Renovate failure looks the same.

## Reproduction

1. Open the log of any `Renovate` run on `main`.
2. It ends with `Unsupported node environment detected` and the supported range
   `^24.22.3 || ^26.13.1`.

## Root cause

The workflow runs Renovate on Bun. `process.version` is v26.3.0 on Bun 1.4.5 and
v26.12.1 on Bun 1.5.0. Both are below the range, so Renovate 45.51.1 logs an
error, and any logged error makes it exit non-zero.

## Fix

The workflow installs a supported Node.js with `actions/setup-node`, and `bunx`
runs Renovate on it. Node.js is not in `mise.toml`: Node.js 26 needs
`libatomic`, so `mise install` would fail on hosts without that library.

## Key references

Verified anchor points (line numbers as of 2026-12-25):

- `.github/workflows/renovate.yml:67` — `Setup Node.js` step
- `.github/workflows/renovate.yml:129` — `Run Renovate` command
