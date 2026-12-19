"""Tests for docker/ros/deploy/install-overlay-python-requirements.py."""

from __future__ import annotations

from collections.abc import Iterator
import importlib.util
from pathlib import Path
import shutil
import subprocess
import tempfile
from types import ModuleType
from uuid import uuid4

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPT = REPO_ROOT / 'docker/ros/deploy/install-overlay-python-requirements.py'
TMP_ROOT = REPO_ROOT / '.tmp'
PIP = ['/usr/bin/python3', '-m', 'pip']


def load_installer() -> ModuleType:
    """Load the script, whose hyphenated filename rules out a plain import."""
    spec = importlib.util.spec_from_file_location('install_overlay_python_requirements', SCRIPT)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def installer() -> ModuleType:
    return load_installer()


@pytest.fixture
def scratch(monkeypatch: pytest.MonkeyPatch) -> Iterator[Path]:
    """Give each test its own directory under .tmp, also used for the requirements file."""
    TMP_ROOT.mkdir(exist_ok=True)
    root = TMP_ROOT / f'overlay-requirements-{uuid4().hex}'
    root.mkdir()
    monkeypatch.setattr(tempfile, 'tempdir', str(root))
    try:
        yield root
    finally:
        shutil.rmtree(root, ignore_errors=True)


class RecordedRun:
    """Stand in for subprocess.run, keeping each command and its requirements file text."""

    def __init__(self) -> None:
        self.commands: list[list[str]] = []
        self.requirements: list[str] = []

    def __call__(self, command: list[str], check: bool) -> subprocess.CompletedProcess:
        assert check is True
        self.commands.append(command)
        requirements_file = Path(command[command.index('-r') + 1])
        self.requirements.append(requirements_file.read_text(encoding='utf-8'))
        return subprocess.CompletedProcess(command, 0)


@pytest.fixture
def recorded_run(monkeypatch: pytest.MonkeyPatch) -> RecordedRun:
    recorder = RecordedRun()
    monkeypatch.setattr(subprocess, 'run', recorder)
    return recorder


def write_requires(root: Path, package: str, *lines: str) -> Path:
    path = root / package / f'{package}.egg-info' / 'requires.txt'
    path.parent.mkdir(parents=True)
    path.write_text(''.join(f'{line}\n' for line in lines), encoding='utf-8')
    return path


def run_main(installer: ModuleType, monkeypatch: pytest.MonkeyPatch, *arguments: str) -> int:
    monkeypatch.setattr('sys.argv', [str(SCRIPT), *arguments])
    return installer.main()


# --- build_pip_command -----------------------------------------------------


def test_wheel_command_builds_into_wheel_dir_with_constraints(
    installer: ModuleType, scratch: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(installer.os, 'geteuid', lambda: 1000)
    constraints = scratch / 'pip-constraints.txt'
    constraints.write_text('numpy<3\n')
    requirements = scratch / 'reqs.txt'

    command = installer.build_pip_command(constraints, requirements, scratch / 'wheels')

    assert command == [
        *PIP,
        'wheel',
        '--wheel-dir',
        str(scratch / 'wheels'),
        '-c',
        str(constraints),
        '-r',
        str(requirements),
    ]


def test_wheel_command_never_uses_sudo(
    installer: ModuleType, scratch: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(installer.os, 'geteuid', lambda: 1000)

    command = installer.build_pip_command(
        scratch / 'missing-constraints.txt', scratch / 'reqs.txt', scratch / 'wheels'
    )

    assert 'sudo' not in command
    assert command[:4] == [*PIP, 'wheel']
    assert '-c' not in command


def test_install_command_uses_sudo_when_not_root(
    installer: ModuleType, scratch: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(installer.os, 'geteuid', lambda: 1000)
    constraints = scratch / 'pip-constraints.txt'
    constraints.write_text('numpy<3\n')

    command = installer.build_pip_command(constraints, scratch / 'reqs.txt')

    assert command == [
        'sudo',
        *PIP,
        'install',
        '--break-system-packages',
        '--ignore-installed',
        '-c',
        str(constraints),
        '-r',
        str(scratch / 'reqs.txt'),
    ]


def test_install_command_skips_sudo_for_root(
    installer: ModuleType, scratch: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(installer.os, 'geteuid', lambda: 0)

    command = installer.build_pip_command(scratch / 'missing.txt', scratch / 'reqs.txt')

    assert command == [
        *PIP,
        'install',
        '--break-system-packages',
        '--ignore-installed',
        '-r',
        str(scratch / 'reqs.txt'),
    ]


# --- main: argument parsing -------------------------------------------------


def test_wheel_dir_without_directory_exits_2(
    installer: ModuleType,
    recorded_run: RecordedRun,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    assert run_main(installer, monkeypatch, '--wheel-dir') == 2

    assert '--wheel-dir needs a directory' in capsys.readouterr().err
    assert recorded_run.commands == []


def test_wheel_dir_builds_wheels_from_remaining_roots(
    installer: ModuleType,
    scratch: Path,
    recorded_run: RecordedRun,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    monkeypatch.setattr(installer.os, 'geteuid', lambda: 1000)
    build = scratch / 'build'
    write_requires(build, 'pkg_a', 'requests>=2', '[test]', 'pytest')
    write_requires(build, 'pkg_b', '# comment', 'requests>=2', 'pyyaml')
    wheels = scratch / 'wheels'

    status = run_main(installer, monkeypatch, '--wheel-dir', str(wheels), str(build))

    assert status == 0
    [command] = recorded_run.commands
    assert command[:6] == [*PIP, 'wheel', '--wheel-dir', str(wheels)]
    assert 'sudo' not in command
    # Requirements are deduplicated in first-seen order. Only a section
    # header such as [test] is skipped; the lines under it are kept.
    assert recorded_run.requirements == ['requests>=2\npytest\npyyaml\n']
    assert 'Building wheels for requirements from:' in capsys.readouterr().out
    # The temporary requirements file is removed after pip runs.
    assert list(scratch.glob('filtered-requires-*')) == []


def test_wheel_dir_is_only_recognised_as_first_argument(
    installer: ModuleType,
    scratch: Path,
    recorded_run: RecordedRun,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A later --wheel-dir is a search root, matching the documented contract."""
    monkeypatch.setattr(installer.os, 'geteuid', lambda: 0)
    build = scratch / 'build'
    write_requires(build, 'pkg_a', 'pyyaml')

    status = run_main(installer, monkeypatch, str(build), '--wheel-dir', str(scratch / 'w'))

    assert status == 0
    [command] = recorded_run.commands
    assert command[3] == 'install'


def test_wheel_dir_with_no_requirements_runs_nothing(
    installer: ModuleType,
    scratch: Path,
    recorded_run: RecordedRun,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    status = run_main(
        installer, monkeypatch, '--wheel-dir', str(scratch / 'wheels'), str(scratch / 'absent')
    )

    assert status == 0
    assert recorded_run.commands == []


# --- main: the install path scripts/ros-dep.sh relies on -------------------


def test_install_path_from_build_and_install_roots(
    installer: ModuleType,
    scratch: Path,
    recorded_run: RecordedRun,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """Mirror scripts/ros-dep.sh, which passes <root>/build and <root>/install."""
    monkeypatch.setattr(installer.os, 'geteuid', lambda: 1000)
    write_requires(scratch / 'build', 'pkg_a', 'pyyaml')
    write_requires(scratch / 'install', 'pkg_b', 'numpy')

    status = run_main(installer, monkeypatch, str(scratch / 'build'), str(scratch / 'install'))

    assert status == 0
    [command] = recorded_run.commands
    assert command[:7] == [
        'sudo',
        *PIP,
        'install',
        '--break-system-packages',
        '--ignore-installed',
    ]
    assert '--wheel-dir' not in command
    constraints = SCRIPT.parent / 'pip-constraints.txt'
    if constraints.is_file():
        assert command[7:9] == ['-c', str(constraints)]
    assert recorded_run.requirements == ['pyyaml\nnumpy\n']
    assert 'Installing requirements from:' in capsys.readouterr().out


def test_install_path_is_a_no_op_before_metadata_exists(
    installer: ModuleType,
    scratch: Path,
    recorded_run: RecordedRun,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    status = run_main(installer, monkeypatch, str(scratch / 'build'), str(scratch / 'install'))

    assert status == 0
    assert recorded_run.commands == []


def test_install_path_propagates_pip_failure(
    installer: ModuleType,
    scratch: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def failing_run(command: list[str], check: bool) -> None:
        raise subprocess.CalledProcessError(1, command)

    monkeypatch.setattr(installer.os, 'geteuid', lambda: 0)
    monkeypatch.setattr(subprocess, 'run', failing_run)
    write_requires(scratch / 'build', 'pkg_a', 'pyyaml')

    with pytest.raises(subprocess.CalledProcessError):
        run_main(installer, monkeypatch, str(scratch / 'build'))

    assert list(scratch.glob('filtered-requires-*')) == []
