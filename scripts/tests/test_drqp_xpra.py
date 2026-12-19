"""Tests for the drqp-xpra launcher the xpra_desktop Ansible role installs."""

from __future__ import annotations

from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from pathlib import Path
from types import ModuleType

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
LAUNCHER = REPO_ROOT / 'docker/ros/ansible/roles/xpra_desktop/files/drqp-xpra'


@pytest.fixture
def launcher(monkeypatch: pytest.MonkeyPatch) -> ModuleType:
    """Load the extensionless launcher script as a module."""
    # main() installs SIGTERM and SIGINT handlers; keep pytest's own.
    monkeypatch.setattr('signal.signal', lambda *_args: None)
    loader = SourceFileLoader('drqp_xpra', str(LAUNCHER))
    spec = spec_from_loader('drqp_xpra', loader)
    assert spec is not None
    module = module_from_spec(spec)
    loader.exec_module(module)
    return module


@pytest.fixture
def no_xpra(launcher: ModuleType, monkeypatch: pytest.MonkeyPatch) -> None:
    """Hide every executable, xpra included, from the launcher."""
    monkeypatch.setattr(launcher.shutil, 'which', lambda _name: None)


def test_the_launcher_is_executable() -> None:
    assert LAUNCHER.stat().st_mode & 0o111


@pytest.mark.parametrize(('raw', 'expected'), [('100', ':100'), (':7', ':7')])
def test_a_display_gains_its_colon(launcher: ModuleType, raw: str, expected: str) -> None:
    assert launcher.normalize_display(raw) == expected


def test_the_server_binds_the_html5_client_on_the_given_address(
    launcher: ModuleType, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delenv('XPRA_PASSWORD', raising=False)
    args = launcher.xpra_args(':100', '127.0.0.1', '14500', False, 'x264')
    assert args[0] == ':100'
    assert '--bind-tcp=127.0.0.1:14500' in args
    assert '--html=on' in args
    assert '--daemon=no' in args
    assert '--video-encoders=x264' in args
    assert not any(arg.startswith('--tcp-auth') for arg in args)


def test_a_password_is_read_from_the_environment_not_the_command_line(
    launcher: ModuleType, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv('XPRA_PASSWORD', 's3cret')
    args = launcher.xpra_args(':100', '0.0.0.0', '14500', True, 'vpx')
    assert '--tcp-auth=env:name=XPRA_PASSWORD' in args
    assert '--daemon=yes' in args
    assert not any('s3cret' in arg for arg in args)


@pytest.mark.parametrize('value', ['1', 'true', 'YES', 'on'])
def test_a_true_skip_keeps_the_supervised_server_off(
    launcher: ModuleType,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    value: str,
) -> None:
    monkeypatch.setenv('DRQP_SKIP_XPRA', value)
    assert launcher.main(['--supervised']) == 0
    assert 'DRQP_SKIP_XPRA is set' in capsys.readouterr().out


@pytest.mark.usefixtures('no_xpra')
def test_a_supervised_start_without_xpra_fails(
    launcher: ModuleType,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    monkeypatch.delenv('DRQP_SKIP_XPRA', raising=False)
    assert launcher.main(['--supervised']) == 1
    assert 'xpra is not installed' in capsys.readouterr().out


@pytest.mark.usefixtures('no_xpra')
def test_a_plain_start_without_xpra_is_skipped(
    launcher: ModuleType, capsys: pytest.CaptureFixture[str]
) -> None:
    assert launcher.main([]) == 0
    assert 'xpra not found' in capsys.readouterr().out


def test_an_unknown_option_prints_usage_and_fails(
    launcher: ModuleType, capsys: pytest.CaptureFixture[str]
) -> None:
    with pytest.raises(SystemExit) as raised:
        launcher.main(['--bogus'])
    assert raised.value.code == 1
    assert 'Usage: drqp-xpra' in capsys.readouterr().out


def test_help_prints_usage(launcher: ModuleType, capsys: pytest.CaptureFixture[str]) -> None:
    assert launcher.main(['--help']) == 0
    assert 'Usage: drqp-xpra' in capsys.readouterr().out
