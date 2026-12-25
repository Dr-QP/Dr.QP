"""Tests for scripts/install-toolchain, run against a stubbed mise in a fixture checkout."""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess

import pytest

SCRIPT = Path(__file__).resolve().parents[2] / 'scripts' / 'install-toolchain'

# Logs its arguments and settings; `bin-paths` prints $TOOL_DIRS, one per line.
MISE_STUB = """#!/bin/sh
echo "mise $* cwd=$PWD trusted=$MISE_TRUSTED_CONFIG_PATHS" >> "$CALLS"
if [ "$1" = install ]; then exit "${INSTALL_EXIT:-0}"; fi
if [ "$1" = bin-paths ]; then printf '%s\\n' $TOOL_DIRS; fi
"""


def add_executable(path: Path, body: str = '#!/bin/sh\n') -> None:
    """Write an executable file, with its parent directories."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(body)
    path.chmod(0o755)


@pytest.fixture
def checkout(tmp_path: Path) -> Path:
    """Create a checkout that holds only the script."""
    root = tmp_path / 'repo'
    (root / 'scripts').mkdir(parents=True)
    shutil.copy(SCRIPT, root / 'scripts')
    return root


def run(checkout: Path, *args: str, **env: str) -> subprocess.CompletedProcess[str]:
    """Run the checkout's script with the stubs first on PATH."""
    stubs = checkout.parent / 'stubs'
    return subprocess.run(
        [str(checkout / 'scripts' / 'install-toolchain'), *args],
        cwd=checkout.parent,
        env={'PATH': f'{stubs}:/usr/bin:/bin', 'CALLS': str(checkout.parent / 'calls'), **env},
        capture_output=True,
        text=True,
        check=False,
    )


def test_installs_the_locked_tools_and_links_their_executables(
    checkout: Path, tmp_path: Path
) -> None:
    """The checkout's locked tools are installed; only executables are linked."""
    add_executable(tmp_path / 'stubs' / 'mise', MISE_STUB)
    first, second = tmp_path / 'installs' / 'a', tmp_path / 'installs' / 'b'
    add_executable(first / 'alpha')
    add_executable(second / 'beta')
    (second / 'LICENSE').write_text('not a tool')
    bin_dir = tmp_path / 'home' / 'bin'

    result = run(checkout, str(bin_dir), TOOL_DIRS=f'{first} {second}')

    assert result.returncode == 0, result.stderr
    assert (tmp_path / 'calls').read_text().splitlines() == [
        f'mise install --locked --yes cwd={checkout} trusted={checkout}',
        f'mise bin-paths cwd={checkout} trusted={checkout}',
    ]
    assert {path.name: os.readlink(path) for path in bin_dir.iterdir()} == {
        'alpha': str(first / 'alpha'),
        'beta': str(second / 'beta'),
    }


def test_a_repeated_install_moves_only_stale_links(checkout: Path, tmp_path: Path) -> None:
    """An attach can rerun the install while the tools are in use."""
    add_executable(tmp_path / 'stubs' / 'mise', MISE_STUB)
    old, new = tmp_path / 'installs' / 'old', tmp_path / 'installs' / 'new'
    same = tmp_path / 'installs' / 'same'
    for tool in (old / 'alpha', new / 'alpha', same / 'beta'):
        add_executable(tool)
    bin_dir = tmp_path / 'bin'
    assert run(checkout, str(bin_dir), TOOL_DIRS=f'{old} {same}').returncode == 0
    before = (bin_dir / 'beta').lstat()

    result = run(checkout, str(bin_dir), TOOL_DIRS=f'{new} {same}')

    assert result.returncode == 0, result.stderr
    assert os.readlink(bin_dir / 'alpha') == str(new / 'alpha')
    after = (bin_dir / 'beta').lstat()
    assert (after.st_ino, after.st_ctime_ns) == (before.st_ino, before.st_ctime_ns)


def test_a_failed_install_fails_and_links_nothing(checkout: Path, tmp_path: Path) -> None:
    """The caller must see the failure, because the image has no copy of the tools."""
    add_executable(tmp_path / 'stubs' / 'mise', MISE_STUB)
    add_executable(tmp_path / 'installs' / 'alpha')
    bin_dir = tmp_path / 'bin'

    result = run(checkout, str(bin_dir), TOOL_DIRS=str(tmp_path / 'installs'), INSTALL_EXIT='3')

    assert result.returncode == 3
    assert list(bin_dir.iterdir()) == []


def test_without_an_argument_it_prints_its_usage(checkout: Path) -> None:
    """The target directory has no default."""
    result = run(checkout)

    assert result.returncode == 2
    assert 'usage: install-toolchain BIN_DIR' in result.stderr
