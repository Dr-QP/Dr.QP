"""Tests that the gitleaks hook scans commits in CI and the staged change elsewhere."""

from __future__ import annotations

import os
from pathlib import Path
import shlex
import subprocess

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
RANGE_VARIABLE = 'GITLEAKS_LOG_OPTS'


def run_hook(tmp_path: Path, **extra_env: str) -> list[str]:
    """Run the hook's entry against a stub gitleaks and return the stub's arguments."""
    config = yaml.safe_load((REPO_ROOT / '.pre-commit-config.yaml').read_text())
    entry = next(
        hook['entry']
        for repo in config['repos']
        for hook in repo['hooks']
        if hook['id'] == 'gitleaks'
    )
    stub = tmp_path / 'gitleaks'
    stub.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$@"\n')
    stub.chmod(0o755)
    env = {k: v for k, v in os.environ.items() if k != RANGE_VARIABLE}
    env.update(extra_env, PATH=f'{tmp_path}:{env["PATH"]}')
    result = subprocess.run(
        shlex.split(entry), check=True, capture_output=True, text=True, env=env
    )
    return result.stdout.splitlines()


def test_a_commit_range_is_scanned_when_ci_sets_it(tmp_path: Path) -> None:
    """The range reaches gitleaks as one argument, and nothing limits it to staged changes."""
    arguments = run_hook(tmp_path, GITLEAKS_LOG_OPTS='-1 abc')

    assert '--log-opts=-1 abc' in arguments
    assert '--staged' not in arguments


def test_the_staged_change_is_scanned_without_a_range(tmp_path: Path) -> None:
    """A local commit scans what it is about to add."""
    arguments = run_hook(tmp_path)

    assert '--staged' in arguments
    assert not any(argument.startswith('--log-opts') for argument in arguments)


def test_the_ci_job_scans_the_pull_request_or_the_whole_history() -> None:
    """A single-commit or empty range would let a secret in an earlier commit pass."""
    workflow = yaml.safe_load((REPO_ROOT / '.github/workflows/primary-checks.yml').read_text())
    steps = workflow['jobs']['pre-commit']['steps']
    step = next(step for step in steps if 'pre-commit run' in step.get('run', ''))
    checkout = next(step for step in steps if 'actions/checkout' in step.get('uses', ''))

    assert ' '.join(step['env'][RANGE_VARIABLE].split()) == (
        "${{ github.event_name == 'pull_request' && format('{0}..{1}', "
        'github.event.pull_request.base.sha, github.event.pull_request.head.sha) '
        '|| github.sha }}'
    )
    assert checkout['with']['fetch-depth'] == 0
