# Formatting and linting

## Ownership

Pre-commit is the one entry point. `.pre-commit-config.yaml` declares every formatter and linter,
a commit runs them on the changed files, and the `pre-commit` job in `primary-checks.yml` runs them
on every file. That job reports defects and commits nothing; fix them locally with
`pre-commit run --all-files`.

| Files                               | Hook                                | Additional gate                                              |
| ----------------------------------- | ----------------------------------- | ------------------------------------------------------------ |
| Ordinary Python                     | `ruff-format`, `ruff`               | `ament_flake8` and pep257 where a ROS package registers them |
| Notebook Markdown                   | `notebooks-format`, then `prettier` | none                                                         |
| C/C++                               | `clang-format`                      | cpplint and cppcheck through ament                           |
| Ansible YAML                        | `ansible-lint`                      | none                                                         |
| Markdown, generic YAML, JSON, JSONC | `prettier`                          | none                                                         |
| Bash                                | `shellcheck`                        | none                                                         |
| Dockerfiles                         | `hadolint`                          | none                                                         |
| GitHub Actions                      | `actionlint`, `zizmor`, `prettier`  | CodeQL                                                       |
| Commits                             | `gitleaks`                          | none                                                         |
| CMake, XML, package manifests       | none                                | `ament_lint_cmake` and `xmllint`                             |

Tool versions come from the hook revisions or `bunx` pins in `.pre-commit-config.yaml`; the other
`language: system` tools come from the dev image. `mise.toml` repeats the image's versions for
other hosts, and `scripts/tests/test_mise_versions.py` fails when they differ.

`python-reformat.sh`, `notebooks-format.sh`, and `notebooks-sync.sh` stay as focused scripts for
fast iteration. `python-reformat.sh` does not format or synchronize notebooks.

Ament lint is an additional ROS package gate. The hooks do not replace package lint registration
or `ament_flake8` compatibility.

## Remaining specs

| Order | Spec                                                               | Result                                                       |
| ----- | ------------------------------------------------------------------ | ------------------------------------------------------------ |
| 1     | [03 — ROS package lint gates](03-ros-package-lint-gates.md)        | Ament coverage is explicit, reproducible, and non-accidental |
| 2     | [04 — VS Code and agent workflow](04-vscode-and-agent-workflow.md) | Editor feedback and guidance match repository ownership      |

## Remaining issues

### P0 — required gates can be absent

1. **ROS lint registration has holes.** `drqp_gazebo` declares lint-auto dependencies without
   invoking `ament_lint_auto_find_test_dependencies()`, and `drqp_robot_mcp` declares Python lint
   dependencies without registering corresponding tests.

### P1 — version drift

2. **Ruff has two pins.** The uv lock, which the focused scripts use, and the `ruff-pre-commit`
   revision can differ.
3. **Editor tool versions are not authoritative.** clangd, the Prettier extension, and local
   ansible-lint diagnostics can differ from the hooks' versions.

### P2 — feedback and documentation

4. **VS Code exposes tools without an ownership distinction.** The workspace and guidance do not
   say which editor formatters match the hooks.
5. **Human onboarding is incomplete.** No short sequence covers ordinary Python, notebook, and
   other changes, and full ROS verification.

## Decisions deferred

- **markdownlint adoption**: add a pinned hook or document the extension as advisory.
- **generic yamllint adoption**: evaluate only after excluding Ansible and avoiding a second style
  authority beside Prettier.
- **clang-tidy**: keep semantic and static analysis outside this formatting program.
