# Project Update Log

The history of this workspace, newest first. The `ship` skill appends a dated
group on every release; any skill that creates or retires a document adds a line
to the current day's group.

## 2026-12-24

- **Deletion**: Removed the `generated` stamp from every document and schema.
  Git history records who changed a document and when.
- **Deletion**: Removed the nine hub documents and the `hub` schema. The folder
  and the `type` field are the only record of membership, and
  [`index.md`](index.md) lists only the trackers.

## 2026-12-15

- **Deletion**: Removed the codebase map hub and its 40 map docs, with the
  `codebase` schema binding and the `iwe-map` digest-ignore metadata.

## 2026-10-21

- **Creation**: Recorded the agent-devcontainer [template
  adoption](template-adoption.md): the adopted ref, workflow, bundles, and
  settled choices, pointing to `.agentdev-template-progress.md`.
- **Update**: Refreshed 5 codebase map docs after the `5392c1c` template update.
  devcontainer covers `setup-agent-state.sh`, the OpenCode volume, and the Coder
  start hook's image prune and OpenCode web UI; flow-ci and github/workflows
  cover gated image promotion and the last-pass path filter, and were
  re-verified after the iwe `0.28.0` CI pin; `docker/ros` and `scripts` only
  re-verified.

## 2026-10-12

- **Update**: Refreshed 16 codebase map docs. devcontainer now covers the Coder
  agent start hook, the `/workspaces/<basename>` mount, and the OpenCode catalog
  install; the rest only re-verified after the launch-test fixture rename and
  pin bumps.

## 2026-09-27

- **Update**: Fixed two bugs: the deployed robot now starts the joystick
  translator by default (new `load_joystick_translator` bringup argument), and
  bringup declares `load_joystick` once.
- **Update**: Refreshed github/workflows: the Claude responder now runs the
  devcontainer lifecycle hooks to get the `agentdev` skills.

## 2026-09-26

- **Creation**: Mapped the codebase in codebase: 20 components, 3 flows (teleop
  command, robot lifecycle, CI), and 2 interfaces (ROS graph, robot MCP), each
  pinned to a `source_digest` (`/agentdev:iwe-map` initial mode, commit
  `map: 20 components, 3 flows, 2 interfaces`).
- **Creation**: Recorded the mapping findings: five open bugs (deployed robot
  has no joystick translator, clamping diagnostic rejected by the state machine,
  deploy build tag mismatch, duplicate `load_joystick`, stale MCP copy), one
  proposed feature (translator haptic effects), and four architecture decisions
  (effort lifecycle channel, time-based gait timing, joystick container split,
  serial record/replay).
- **Creation**: Extended the codebase map by 15 docs: `packages/cmake`,
  `drqp_lint_common`, `py_packages` (with `sphinxcontrib_spotlight` and the
  stale MCP copy), seven `drqp_brain` modules, `drqp_kinematics/geometry`,
  `drqp_control/urdf`, and the `drqp_launch_testing` shutdown-behavior suite.
  Filed two more bugs: IMU covariance misuse and balance toggle desync.

## 2026-08-01

- **Initialization**: Created the project workspace — [product](product.md) as
  the foundation, with plans, backlog, [milestones](milestone.md), and someday
  for work, and features, bugs, and releases for delivery.
- **Creation**: Seeded the reference side — spec, codebase, architecture, and
  concept — with example documents showing the shape of each type.
