"""Tests for scripts/renovate-post-upgrade.sh, with its tools replaced by recording stubs."""

from __future__ import annotations

from collections.abc import Iterator
import os
from pathlib import Path
import shutil
import subprocess
from uuid import uuid4

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPT = 'scripts/renovate-post-upgrade.sh'
TMP_ROOT = REPO_ROOT / '.tmp'

# Each stub logs its arguments; STUB_* variables choose its outcome per call.
UV_STUB = """#!/usr/bin/env bash
set -euo pipefail
printf 'uv %s\\n' "$*" >> "$STUB_LOG"
printf '%s\n' "${SKIP-<unset>}" >> "$STUB_LOG.skip"
echo 'pre-commit hook report'
count_file="$STUB_LOG.precommit"
count=$(( $(cat "$count_file" 2>/dev/null || echo 0) + 1 ))
echo "$count" > "$count_file"
if [[ $count -eq 1 && -n "${STUB_PRECOMMIT_REWRITE:-}" ]]; then
  echo formatted > "$STUB_PRECOMMIT_REWRITE"
  exit 1
fi
if [[ "$*" == *" ${STUB_FORMATTER_REWRITES:-none} --all-files" && ! -e "$STUB_LOG.rewrote" ]]; then
  touch "$STUB_LOG.rewrote"
  exit 1
fi
if [[ "$*" == *--all-files ]]; then
  exit "${STUB_FORMATTER_EXIT:-0}"
fi
exit "${STUB_PRECOMMIT_EXIT:-0}"
"""

# `mise bin-paths` points at a directory whose `iwe` differs from the one on PATH.
MISE_STUB = """#!/usr/bin/env bash
set -euo pipefail
printf 'mise %s trusted=%s\\n' "$*" "${MISE_TRUSTED_CONFIG_PATHS-<unset>}" >> "$STUB_LOG"
if [[ $1 == bin-paths ]]; then
  echo "$PWD/bin/bumped"
  echo "$PWD/bin/other"
fi
"""
IWE_STUB = """#!/usr/bin/env bash
printf '%s iwe %s\\n' "$(basename "$(dirname "$0")")" "$*" >> "$STUB_LOG"
"""

PRE_COMMIT = 'uv run --frozen --only-group pre-commit pre-commit run'
FORMATTER_CALLS = [
    f'{PRE_COMMIT} {hook} --all-files'
    for hook in ('clang-format', 'ruff-format', 'ruff', 'prettier')
]


@pytest.fixture
def repo() -> Iterator[Path]:
    """Create a Git repository holding the script, with one committed file per concern."""
    TMP_ROOT.mkdir(exist_ok=True)
    root = TMP_ROOT / f'post-upgrade-{uuid4().hex}'
    (root / 'scripts').mkdir(parents=True)
    (root / 'bin').mkdir()
    shutil.copy(REPO_ROOT / SCRIPT, root / SCRIPT)
    (root / 'bin' / 'bumped').mkdir()
    for name, stub in {
        'uv': UV_STUB,
        'mise': MISE_STUB,
        'iwe': IWE_STUB,
        'bumped/iwe': IWE_STUB,
    }.items():
        (root / 'bin' / name).write_text(stub)
        (root / 'bin' / name).chmod(0o755)
    (root / '.gitignore').write_text('bin/\nstub.log*\n')
    for path in ('pins.yml', 'gone.yml', 'mise.toml', '.pre-commit-config.yaml'):
        (root / path).write_text('original\n')
    try:
        git(root, 'init', '--quiet', '--initial-branch=main')
        git(root, 'add', '-A')
        git(root, 'commit', '--quiet', '-m', 'fixture')
        yield root
    finally:
        shutil.rmtree(root)


def git(root: Path, *arguments: str) -> None:
    """Run Git in the fixture repository, isolated from any outer Git environment."""
    identity = ['-c', 'user.name=Fixture', '-c', 'user.email=fixture@example.invalid']
    env = {k: v for k, v in os.environ.items() if not k.startswith('GIT_')}
    subprocess.run(['git', *identity, *arguments], cwd=root, check=True, env=env)


def run_script(root: Path, **stub_env: str) -> subprocess.CompletedProcess[str]:
    """Run the script with stubbed tools, capturing its output."""
    env = {k: v for k, v in os.environ.items() if not k.startswith('GIT_')}
    env.update(stub_env, STUB_LOG=str(root / 'stub.log'), PATH=f'{root / "bin"}:{env["PATH"]}')
    return subprocess.run(
        [str(root / SCRIPT)], cwd=root, env=env, check=False, capture_output=True, text=True
    )


def run(root: Path, **stub_env: str) -> tuple[int, list[str]]:
    """Run the script with stubbed tools; return its exit code and the stub call log."""
    result = run_script(root, **stub_env)
    log = root / 'stub.log'
    calls = log.read_text().splitlines() if log.exists() else []
    return result.returncode, calls


def test_changed_files_reach_pre_commit(repo: Path) -> None:
    """Modified and new files are checked; deleted files are skipped."""
    (repo / 'pins.yml').write_text('bumped\n')
    (repo / 'new.yml').write_text('added\n')
    (repo / 'gone.yml').unlink()

    code, calls = run(repo)

    assert code == 0
    assert calls == [
        'uv run --frozen --only-group pre-commit pre-commit run --files pins.yml new.yml'
    ]


def test_a_hook_rewrite_passes_on_the_second_pass(repo: Path) -> None:
    """A first pass that only rewrites files is followed by a clean second pass."""
    (repo / 'pins.yml').write_text('bumped\n')

    code, calls = run(repo, STUB_PRECOMMIT_REWRITE=str(repo / 'pins.yml'))

    assert code == 0
    assert [call for call in calls if 'pre-commit' in call] == [
        'uv run --frozen --only-group pre-commit pre-commit run --files pins.yml',
        'uv run --frozen --only-group pre-commit pre-commit run --files pins.yml',
    ]
    assert (repo / 'pins.yml').read_text() == 'formatted\n'


def test_a_hook_still_failing_on_the_second_pass_fails(repo: Path) -> None:
    """A hook that fails both passes fails the task."""
    (repo / 'pins.yml').write_text('bumped\n')

    code, _ = run(repo, STUB_PRECOMMIT_EXIT='1')

    assert code != 0


def test_nothing_changed_runs_nothing(repo: Path) -> None:
    """With no edits against HEAD the task is a no-op."""
    code, calls = run(repo)

    assert code == 0
    assert calls == []


def pre_commit_skips(root: Path) -> list[str]:
    """Return the SKIP value each pre-commit invocation saw."""
    return (root / 'stub.log.skip').read_text().splitlines()


def test_pre_commit_skips_the_default_branch_guard_on_every_pass(repo: Path) -> None:
    """Both passes skip only no-commit-to-branch."""
    (repo / 'pins.yml').write_text('bumped\n')

    code, _ = run(repo, STUB_PRECOMMIT_REWRITE=str(repo / 'pins.yml'))

    assert code == 0
    assert pre_commit_skips(repo) == ['no-commit-to-branch', 'no-commit-to-branch']


def test_pre_commit_skip_keeps_the_callers_value(repo: Path) -> None:
    """A SKIP set by the caller is extended, not replaced."""
    (repo / 'pins.yml').write_text('bumped\n')

    code, _ = run(repo, SKIP='fixture-hook')

    assert code == 0
    assert pre_commit_skips(repo) == ['fixture-hook,no-commit-to-branch']


def test_pre_commit_report_goes_to_stderr(repo: Path) -> None:
    """Renovate's artifact comment shows only stderr, so the hook report must land there."""
    (repo / 'pins.yml').write_text('bumped\n')

    result = run_script(repo, STUB_PRECOMMIT_EXIT='1')

    assert result.returncode != 0
    assert 'pre-commit hook report' in result.stderr
    assert 'pre-commit hook report' not in result.stdout


def test_a_hook_bump_reformats_the_whole_repository(repo: Path) -> None:
    """A new hook version runs every formatter on every file, after the bumped files."""
    (repo / '.pre-commit-config.yaml').write_text('bumped\n')

    code, calls = run(repo)

    assert code == 0
    assert calls == [f'{PRE_COMMIT} --files .pre-commit-config.yaml', *FORMATTER_CALLS]


def test_a_tool_bump_formats_with_the_bumped_tools(repo: Path) -> None:
    """A mise.toml bump installs its tools first, and iwe runs from their directory."""
    (repo / 'mise.toml').write_text('bumped\n')

    code, calls = run(repo)

    assert code == 0
    assert calls == [
        f'mise install --yes trusted={repo}',
        f'mise bin-paths trusted={repo}',
        f'{PRE_COMMIT} --files mise.toml',
        *FORMATTER_CALLS,
        'bumped iwe normalize',
    ]


def test_a_formatter_still_failing_on_the_second_pass_fails(repo: Path) -> None:
    """A repository-wide formatter that fails twice fails the task."""
    (repo / '.pre-commit-config.yaml').write_text('bumped\n')

    code, _ = run(repo, STUB_FORMATTER_EXIT='1')

    assert code != 0


def test_a_formatter_rewrite_passes_on_the_second_pass(repo: Path) -> None:
    """A formatter that rewrites files runs again, and the later formatters still run."""
    (repo / '.pre-commit-config.yaml').write_text('bumped\n')

    code, calls = run(repo, STUB_FORMATTER_REWRITES='ruff-format')

    clang_format, ruff_format, *later = FORMATTER_CALLS
    assert code == 0
    assert calls[1:] == [clang_format, ruff_format, ruff_format, *later]
