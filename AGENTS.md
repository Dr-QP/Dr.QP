# Agents Guidelines

NEVER use "$TMPDIR" env variable.
ALWAYS use `<repo-root>/.tmp` for temporary files; create it if it does not exist.
NEVER use GitHub API or GitHub MCP tools to update branch refs or push branch contents. Use local git branch workflows instead; if push authentication is unavailable, stop and report the blocker rather than updating the branch remotely via API.
NEVER force-push.
NEVER use gh stack or GitHub native stacked pull requests.
NEVER rebase or reset a branch that has been pushed; bring in other history with a merge.
Commit at checkpoints as meaningful progress is achieved, rather than accumulating a whole task into one commit at the end.
NEVER commit on a harness-generated branch (`worktree-*` or `claude/*`). Before the first edit, create a work branch with `/agentdev:git-new-branch`, named from the user's request by that skill's "Choose the Name" rules.

## Best Practices for Agents

0. NEVER change git config on any level unless explicitly instructed. NEVER switch/change remote.
1. **Always use scripts/with-ros-env.sh** to run ROS commands like `colcon build` or `colcon test`
2. **Use incremental builds** (`--packages-up-to <pkg>`) during development
3. **Test specific packages** (`--packages-select <pkg>`) for rapid iteration
4. **Escalate to a containerized environment when local ROS 2 is missing — never give up after a local failure.** If `colcon`/`ros2` is not found, or `scripts/with-ros-env.sh` fails because `/opt/ros/$ROS_DISTRO/setup.bash` does not exist, the host has no ROS 2 and retrying locally cannot succeed. With a Docker daemon available, use the `/agentdev:devcontainer-sandbox` skill to run the command through `devcontainer exec`. It forwards the command verbatim, so keep `scripts/with-ros-env.sh` as part of the command you pass it (e.g. `scripts/with-ros-env.sh python3 -m colcon build --packages-up-to <pkg>`). Without a Docker daemon there is no second route: the development image needs systemd as PID 1, privileged mode, and its volumes, so GitHub Codespaces cannot run it. Report that as the blocker
5. **Only run full builds/tests** when explicitly requested
6. **Collect test output** from `log/latest_test/<package_name>/stdout_stderr.log` or `streams.log` (timestamped) in same folder.
7. **Check build logs** in `log/latest_build/` if builds fail. In CI, `colcon` build and test use reduced (default) console output, so a GitHub Actions log only shows _which_ package failed, not the actual failure — download the colcon logs and test report artifacts (via `/agentdev:extract-github-actions-logs`) to see it
8. **Use `--symlink-install`** for Python coverage and hot-reload
9. **Enable coverage** with `--mixin coverage-pytest` when testing
10. **Re-run failed tests** with `--packages-select-test-failures`
11. **For yes/no and multiple-choice questions, prefer the assistant's structured-question tool** over free-text (VS Code Copilot: `vscode/askQuestions`; Claude Code: `AskUserQuestion`)
12. **Do not re-declare, bind, or explicitly forward launch arguments owned by included ROS launch files**. Externally set launch arguments are available to included launch descriptions through the launch context; only use `DeclareLaunchArgument`, `LaunchConfiguration`, or `launch_arguments={...}` entries for arguments owned by the current launch file.
13. **`@pytest.mark.flaky` on a `@pytest.mark.launch(...)` (`launch_pytest`) test is safe out of the box.** The `launch_pytest` that ROS 2 Lyrical ships re-wraps from the cached original test callable on every attempt, so no per-package shim or `test/conftest.py` registration is needed. See `drqp_launch_testing/test/shutdown_behavior/SPEC.md` (combo 6) for the root cause and proof. Retry only usefully rescues **function-scoped** launch fixtures (combo 5): `pytest-retry` does not re-run a `module`-scoped fixture's setup on retry, so a combo 4 (module-scoped shared simulation) `shutdown=True` test is crash-safe but not relaunch-safe — don't add `flaky` there expecting it to help.
14. **`launch` itself is vendored (`packages/vendor/launch/launch`, see `source-info.yaml`); `launch_pytest` is not.** The fork kills the subprocesses a launched process leaves behind (ros2/launch#632, not merged upstream). Without it Gazebo's server outlives its launch, and the next launch in the same test run finds the old controller manager and fails with `Controller already loaded`. Retire the fork only once that change ships in the ROS distribution.

### When in Doubt

Consult the **`agentdev:Principal Engineer`** agent for architecture, design decisions, and implementation strategies. It is supplied by the installed `agentdev` catalog, along with the TDD Red/Green/Refactor agents it orchestrates.

## Coding Conventions

### Python

- Follow **PEP 8**: 4 spaces per indentation level, lines ≤ 79 characters, descriptive names
- Use type hints (PEP 484, `typing` module) and PEP 257 docstrings placed immediately after `def`/`class`
- Format and autofix with **ruff first** (`scripts/python-reformat.sh`), then verify compliance with **`ament_flake8`** — which CI enforces as well as ruff — via `scripts/python-lint-check.sh`. Never judge style with pure `flake8`: its stock defaults (79-char limit, stock isort grouping) produce false positives that do not match this repo (`ruff.toml` uses a 99-char limit) and do not fail CI. Full workflow in the [python-format-lint](/.claude/skills/python-format-lint/) skill
- Add ROS and workspace packages to Ruff's `lint.isort.known-third-party` configuration when that classification aligns its import order with `ament_flake8`. Use a targeted `# noqa: <rule>` only for a formatter-required incompatibility such as `E203` on a slice; do not disable rules for a whole file or package
- **Exception handling**: never write empty handlers (`except ...: pass`). Handle expected exceptions explicitly by at least one of: logging context, returning a safe fallback value, re-raising with context, or raising `SystemExit` for CLI interruption paths (`raise SystemExit(130)` for user interrupts). If an exception must be intentionally ignored, document the reason in a comment and keep the ignored scope minimal. Prefer specific exception types over broad `except Exception`

### Python Testing

- **Always use `pytest`** — never `unittest`
- For ROS 2 launch or node integration tests use `launch_pytest`: decorate `launch_test_description` with `@launch_pytest.fixture` and tests with `@pytest.mark.launch(fixture=launch_test_description)` — full rules in the [launch-testing](/.claude/skills/launch-testing/) skill
- Prefer multiple smaller, focused test files over large monolithic ones

### Local Scripts, Docs, and Notebooks (`scripts/`, `docs/`)

- Use the `.venv` virtual environment for executing scripts locally; define workspace dependencies in `pyproject.toml` and sync `.venv` with `uv`. Avoid global package installations
- Ensure code snippets in documentation are executable and tested

### C++

- Follow the C++ Core Guidelines with modern C++ (C++17 or later): RAII for resource management, value semantics by default, smart pointers instead of raw pointers, standard library containers and algorithms
- Make ownership explicit in API design; focus on correctness first, then optimize with evidence

### ROS 2

- Follow ROS 2 naming conventions for packages, nodes, topics, services, and actions
- Document package dependencies in `package.xml`, and parameter defaults and constraints
- Include launch files for complex multi-node systems and integration tests for node interactions

## Shared decisions

Before a design, tooling, or configuration decision, run
`/agentdev-iwe:shared-knowledge-base`. It reads the decisions that several repositories share. An
accepted shared decision takes precedence over a decision of this repository, unless this
repository records an explicit exception.

## Catalog Locations

General-purpose skills and agents — PR workflow, git, code review, skill and agent authoring, sandbox escalation — come from the installed **`agentdev`** catalog and are invoked under the `agentdev:` prefix (`/agentdev:pr-review`, the `agentdev:Principal Engineer` agent). They are not vendored into this repository: the devcontainer's create phase installs the plugins `.claude/settings.json` enables from the `plume-works/agent-devcontainer` marketplace. The CI review runs from the `plume-works/quill-gha` reusable workflow, which brings its own environment. Do not re-add a local copy of a skill the catalog already provides — a same-named local skill shadows it and the two drift.

This repository owns only the ROS- and project-specific catalog, in `.claude/skills/` (`ros2-*`, `launch-testing`, `create-ros2-package-*`, `python-format-lint`, …). Use `/agentdev:create-skill` to add one, and `uv run --locked --only-group agent-files validate_agent_files .claude` to check it.

\*\*Edit `AGENTS.md`; `CLAUDE.md` only includes it (`@AGENTS.md`), so changes there cover all agents.

## Spikes

Record the results of investigation work in the knowledge base under `docs/knowledge/data/`, never in a separate specs folder. File each result as the document type that fits it: a defect in `bugs/`, work that one session can complete in `backlog/`, a measurement that leaves a question open in `findings/`, a decision that passes the three tests of [the ADR rules](docs/knowledge/schema/adrs.md) in `adr/`, a repeatable procedure in `guides/`, and an idea or a proposed capability without commitment in `someday/`. [`SCHEMA.md`](docs/knowledge/SCHEMA.md) defines the types, and [the knowledge base manual](docs/knowledge/AGENTS.md) gives the checks to run.
