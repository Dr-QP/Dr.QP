---
type: codebase
description: GitHub Actions CI/CD — primary-checks orchestrator, image builds, colcon build/test in two containers, deploy image, docs, CodeQL, reformat, knowledge-base and agent-file validation, and the AI responder.
source:
- .github/workflows
- .github/actions
source_digest: sha256:30f9a0b28ad9f005159478c7fa8d63817f64a5781e05b0d1377747d44ef0e43b
verified:
  by: claude-code/opus-5.5
  at: 2026-12-15T20:59:07Z
stale_after: 2027-03-15
generated:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
sources:
- id: code
  resource: .github/workflows
---

# github/workflows

The CI/CD definitions and their composite actions (`.github/actions/`: Docker
build, push, and merge; paths-filter; test-result publishing; Python venv setup;
the Claude responder).

## Public surface

- `primary-checks.yml` runs on push, pull request, merge queue, and dispatch. It
  calls these reusable workflows:
  - `reformat.yml`
  - `ci.yml`
  - `docs.yml`
  - `codeql.yml`
- Standalone workflows:
  - `validate-knowledge-base.yml` and `validate-agent-files.yml`, on PR, push,
    and merge queue.
  - `ai-responder.yml`, on issue and review events.
  - `renovate.yml` and `validate-renovate-config.yml`, whose jobs run in the
    digest-pinned `ghcr.io/plume-works/agentdev-devcontainer` image, the same
    digest as `FROM_IMAGE` in `ros-desktop.Dockerfile`.
  - `act-docker-*`, `delete-old-containers`, and
    `validate-super-linter-tool-versions`.

## How it works

`ci.yml` runs these jobs in order:

1. `paths-filter`.
2. `build-dev-image`, per architecture, then `merge-dev-image`.
3. Two test jobs on the dev image:
   - `ros-ci`: `colcon mixin list` (the image keeps the mixins under
     `$COLCON_HOME`, outside any home directory), `ros-dep.sh`, then
     `colcon build --mixin coverage-pytest ninja rel-with-deb-info --symlink-install`,
     then `colcon test` with `PYTEST_ADDOPTS="-rA"`, then LLVM coverage export
     and a Codecov upload.
   - `dev-container-ci`: the same in the devcontainer. It first rewrites the
     service image in both `.devcontainer/docker-compose.yml` and
     `devcontainer-compose-pins.yml` to the image this run built. The matrix
     pairs one architecture with `sim_test_mode: slow`, which sets
     `DRQP_TEST_MODE`. The `devcontainers/ci` step sets
     `BUILDX_BAKE_ENTITLEMENTS_FS=0`: compose builds through buildx bake, which
     otherwise refuses to read the devcontainer CLI's generated
     `Dockerfile-with-features` from outside the build context.
4. `build-deploy-image` and `merge-deploy-image`.
5. `promote-images`, after both test jobs.
6. `merge-all`.

The merge jobs push only the `sha-<commit>` candidate tag
(`docker/metadata-action` with `candidate: 'true'`). `docker/promote` later
points the event's moving tags at the tested digest and skips any tag that
already names a descendant commit. `act-docker-build-image.yml` promotes each
`act-<distro>-` image the same way after its act tests.

`paths-filter` diffs a push to the base branch against the last commit the
calling workflow passed on, falling back to the previous push when that lookup
fails; every caller job needs `actions: read` for it.

`ci.yml` and `codeql.yml` set `ROS_DISTRO: lyrical`. The `container:` jobs of
`reformat.yml`, `codeql.yml`, `validate-agent-files.yml`, and `ai-responder.yml`
run in `ghcr.io/dr-qp/lyrical-ros-desktop:pr-710`, the image PR 710 promotes,
until a `main` build publishes `:edge` (issue 711).

Artifacts: `colcon-logs-<arch>`, `colcon-test-reports-<arch>`, and the
`devcontainer-*` equivalents.

## Depends on

- [docker/ros](../docker/ros.md) (both images)
- [scripts](../scripts.md) (`ros-dep.sh`, `setup.bash`)

## Invariants & gotchas

- CI colcon output is reduced. A failing job log names the package, not the
  failure; the details are in the uploaded colcon log and report artifacts.
- `primary-checks.yml` cancels an in-progress run except on `main`, where runs
  queue so `edge` keeps advancing.
- The arm64 and amd64 roles swap through the `AMD_ONLY` and `ARM_ONLY`
  repository variables.
- A `container:` job starts no systemd and runs no Dev Container lifecycle
  command. The Claude responder gets the `agentdev` skills only by running the
  phases itself in its job container
  (`.github/actions/run-claude-responder/action.yml:103`):
  `agentdev-runtime lifecycle created`,
  `agentdev-runtime lifecycle ready --no-wait`,
  `uv sync --all-groups --all-extras`, and
  `agentdev-runtime lifecycle hooks attached`. The image stages the catalog
  without installing it; the create phase installs it. Without it the reviewer
  cannot load `agentdev:pr-review`.
- `claude-code-action` merges its `settings` input into
  `~/.claude/settings.json` one level deep, so a project `enabledPlugins` key
  would replace the hook-enabled plugins. The responder deep-merges the user
  settings into that input first (`action.yml:124`).
- `validate-knowledge-base.yml` pins `IWE_VERSION` to the iwe the dev image
  ships, so CI and the devcontainer read `.iwe/config.toml` with one schema.
- `renovate.yml` sets `RENOVATE_X_IGNORE_RE2`: the image runs Renovate on Bun,
  where the re2 native module does not load.

## Key references

Verified anchor points (line numbers as of 2026-12-15):

- `.github/workflows/primary-checks.yml:18` — `cancel-in-progress` except `main`
- `.github/workflows/primary-checks.yml:56` — `ci` job calling `ci.yml`
- `.github/workflows/ci.yml:144` — `ros-ci`
- `.github/workflows/ci.yml:177` — colcon build command
- `.github/workflows/ci.yml:194` — colcon test command
- `.github/workflows/ci.yml:224` — `dev-container-ci`
- `.github/workflows/ci.yml:278` — devcontainer image patch
- `.github/workflows/ci.yml:344` — `build-deploy-image`
- `.github/workflows/ci.yml:415` — `promote-images`
- `.github/workflows/ci.yml:31` — `ROS_DISTRO`
- `.github/workflows/act-docker-build-image.yml:202` — act image `promote`
- `.github/actions/docker/metadata-action/action.yml:59` — candidate `sha` tag
- `.github/actions/docker/promote/action.yml:66` — descendant-tag guard
- `.github/actions/paths-filter/action.yml:63` — `last-pass` base lookup
