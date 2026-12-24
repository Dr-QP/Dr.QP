"""Tests for the drqp-xpra launcher the xpra_desktop Ansible role installs."""

from __future__ import annotations

from collections.abc import Iterator
from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from pathlib import Path
import shutil
import signal
import subprocess
from types import ModuleType
from uuid import uuid4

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


XPRA_LIST = 'Found the following xpra sessions:\n/home/dev/.xpra:\n\tLIVE session at :100\n'


@pytest.fixture
def scratch() -> Iterator[Path]:
    """Create a scratch directory under the repository's .tmp."""
    root = REPO_ROOT / '.tmp' / f'drqp-xpra-{uuid4().hex}'
    root.mkdir(parents=True)
    yield root
    shutil.rmtree(root, ignore_errors=True)


@pytest.fixture
def x_root(launcher: ModuleType, scratch: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """Point the launcher's X lock and socket directory at a scratch one."""
    (scratch / '.X11-unix').mkdir()
    monkeypatch.setattr(launcher, 'X_ROOT', scratch)
    return scratch


@pytest.fixture
def proc_root(launcher: ModuleType, scratch: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """Point the launcher's /proc at a scratch directory."""
    root = scratch / 'proc'
    root.mkdir()
    monkeypatch.setattr(launcher, 'PROC_ROOT', root)
    return root


def fake_xpra_list(
    launcher: ModuleType, monkeypatch: pytest.MonkeyPatch, listed: str
) -> list[list[str]]:
    """Make `xpra list` print `listed`, and record every command run."""
    calls: list[list[str]] = []

    def run(command: list[str], **_kwargs: object) -> subprocess.CompletedProcess[str]:
        calls.append(command)
        stdout = listed if command == ['xpra', 'list'] else ''
        return subprocess.CompletedProcess(command, 0, stdout=stdout)

    monkeypatch.setattr(launcher.subprocess, 'run', run)
    return calls


@pytest.mark.parametrize('display', [':1', ':10', ':1000'])
def test_a_session_on_another_display_does_not_count(
    launcher: ModuleType, monkeypatch: pytest.MonkeyPatch, display: str
) -> None:
    fake_xpra_list(launcher, monkeypatch, XPRA_LIST)
    assert not launcher.session_running(display)


def test_a_session_on_the_display_counts(
    launcher: ModuleType, monkeypatch: pytest.MonkeyPatch
) -> None:
    fake_xpra_list(launcher, monkeypatch, XPRA_LIST)
    assert launcher.session_running(':100')


def test_a_missing_xpra_lists_no_session(
    launcher: ModuleType, monkeypatch: pytest.MonkeyPatch
) -> None:
    def run(*_args: object, **_kwargs: object) -> None:
        raise FileNotFoundError('xpra')

    monkeypatch.setattr(launcher.subprocess, 'run', run)
    assert not launcher.session_running(':100')


def test_a_stale_lock_and_socket_are_removed(
    launcher: ModuleType, x_root: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (x_root / '.X7-lock').write_text('      4242\n')
    socket_path = x_root / '.X11-unix' / 'X7'
    socket_path.touch()
    monkeypatch.setattr(launcher, 'alive', lambda _pid: False)
    monkeypatch.setattr(Path, 'is_socket', lambda self: self == socket_path)
    launcher.ensure_display_lock_is_clear(':7')
    assert not (x_root / '.X7-lock').exists()
    assert not socket_path.exists()


def test_a_live_lock_holder_stops_the_start(
    launcher: ModuleType, x_root: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (x_root / '.X7-lock').write_text('      4242\n')
    monkeypatch.setattr(launcher, 'alive', lambda pid: pid == 4242)
    with pytest.raises(SystemExit) as raised:
        launcher.ensure_display_lock_is_clear(':7')
    assert raised.value.code == 1
    assert (x_root / '.X7-lock').exists()


def test_a_display_without_a_lock_is_left_alone(launcher: ModuleType, x_root: Path) -> None:
    launcher.ensure_display_lock_is_clear(':7')
    assert not (x_root / '.X7-lock').exists()


def hold_display(
    launcher: ModuleType,
    x_root: Path,
    proc_root: Path,
    monkeypatch: pytest.MonkeyPatch,
    cmdline: list[str],
) -> list[tuple[int, int]]:
    """Make PID 4242 hold :100 with `cmdline` until it is signalled."""
    (x_root / '.X100-lock').write_text('      4242\n')
    (proc_root / '4242').mkdir()
    (proc_root / '4242' / 'cmdline').write_bytes(b'\0'.join(a.encode() for a in cmdline) + b'\0')
    signals: list[tuple[int, int]] = []
    monkeypatch.setattr(launcher, 'alive', lambda pid: pid == 4242 and not signals)
    monkeypatch.setattr(launcher.os, 'kill', lambda pid, sig: signals.append((pid, sig)))
    return signals


@pytest.mark.parametrize('name', ['Xvfb-for-Xpra-100', 'Xvfb-for-Xpra-:100'])
def test_an_orphaned_xpra_x_server_is_stopped(
    launcher: ModuleType,
    x_root: Path,
    proc_root: Path,
    monkeypatch: pytest.MonkeyPatch,
    name: str,
) -> None:
    signals = hold_display(
        launcher, x_root, proc_root, monkeypatch, [name, '-screen', '0', ':100']
    )
    launcher.reclaim_orphaned_display(':100')
    assert signals == [(4242, signal.SIGTERM)]


@pytest.mark.parametrize(
    'cmdline',
    [
        ['Xvfb', '-screen', '0', ':100'],
        ['Xvfb-for-Xpra-1000', '-screen', '0', ':1000'],
    ],
)
def test_another_x_server_on_the_display_is_kept(
    launcher: ModuleType,
    x_root: Path,
    proc_root: Path,
    monkeypatch: pytest.MonkeyPatch,
    cmdline: list[str],
) -> None:
    signals = hold_display(launcher, x_root, proc_root, monkeypatch, cmdline)
    launcher.reclaim_orphaned_display(':100')
    assert signals == []


def test_stop_stops_the_live_session(
    launcher: ModuleType, monkeypatch: pytest.MonkeyPatch
) -> None:
    calls = fake_xpra_list(launcher, monkeypatch, XPRA_LIST)
    monkeypatch.setattr(launcher.shutil, 'which', lambda name: f'/usr/bin/{name}')
    monkeypatch.setattr(launcher.time, 'sleep', lambda _seconds: None)
    monkeypatch.setattr(launcher, 'port_in_use', lambda _port: False)
    with pytest.raises(SystemExit) as raised:
        launcher.main(['--stop'])
    assert raised.value.code == 0
    assert ['xpra', 'stop', ':100'] in calls


def test_stop_leaves_other_displays_alone(
    launcher: ModuleType,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    calls = fake_xpra_list(launcher, monkeypatch, XPRA_LIST)
    monkeypatch.setattr(launcher.shutil, 'which', lambda name: f'/usr/bin/{name}')
    monkeypatch.setattr(launcher, 'port_in_use', lambda _port: False)
    with pytest.raises(SystemExit):
        launcher.main(['--stop', '--display', '1'])
    assert not any(call[:2] in (['xpra', 'stop'], ['xpra', 'exit']) for call in calls)
    assert 'not running' in capsys.readouterr().out


def test_an_orphan_that_ignores_sigterm_is_killed(
    launcher: ModuleType, x_root: Path, proc_root: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    signals = hold_display(launcher, x_root, proc_root, monkeypatch, ['Xvfb-for-Xpra-100', ':100'])
    monkeypatch.setattr(launcher, 'alive', lambda pid: pid == 4242)
    monkeypatch.setattr(launcher.time, 'sleep', lambda _seconds: None)
    launcher.reclaim_orphaned_display(':100')
    assert signals == [(4242, signal.SIGTERM), (4242, signal.SIGKILL)]


@pytest.fixture
def xpra_installed(launcher: ModuleType, monkeypatch: pytest.MonkeyPatch) -> None:
    """Pretend xpra is installed, on a host with no GPU and default settings."""
    monkeypatch.setattr(launcher.shutil, 'which', lambda name: f'/usr/bin/{name}')
    monkeypatch.setattr(launcher, 'detect_gpu', lambda: False)
    monkeypatch.setattr(launcher.time, 'sleep', lambda _seconds: None)
    for name in ('DRQP_SKIP_XPRA', 'XPRA_HOST', 'XPRA_LOG_FILE', 'XPRA_PASSWORD'):
        monkeypatch.delenv(name, raising=False)
    # main() sets DISPLAY; register it so monkeypatch restores it.
    monkeypatch.setenv('DISPLAY', ':0')


def fake_xpra_start(
    launcher: ModuleType, monkeypatch: pytest.MonkeyPatch, returncode: int, goes_live: bool
) -> list[list[str]]:
    """Fake xpra beside a live :100; a start may add its display to the list."""
    starts: list[list[str]] = []
    live = [':100']

    def run(command: list[str], **_kwargs: object) -> subprocess.CompletedProcess[str]:
        if command == ['xpra', 'list']:
            listed = ''.join(f'\tLIVE session at {display}\n' for display in live)
            return subprocess.CompletedProcess(command, 0, stdout=listed)
        assert command[:2] == ['xpra', 'start']
        starts.append(command)
        if goes_live:
            live.append(command[2])
        return subprocess.CompletedProcess(command, returncode, stdout='')

    monkeypatch.setattr(launcher.subprocess, 'run', run)
    return starts


@pytest.mark.usefixtures('xpra_installed', 'x_root')
def test_a_second_server_starts_beside_a_live_one(
    launcher: ModuleType, scratch: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(scratch)
    starts = fake_xpra_start(launcher, monkeypatch, returncode=0, goes_live=True)
    assert launcher.main(['--display', '1', '--background', '--port', '14501']) == 0
    assert len(starts) == 1
    assert starts[0][2] == ':1'
    assert '--bind-tcp=127.0.0.1:14501' in starts[0]
    assert '--daemon=yes' in starts[0]
    assert starts[0][-1] == f'--log-file={scratch / ".tmp" / "xpra.log"}'
    assert (scratch / '.tmp').is_dir()


@pytest.mark.usefixtures('xpra_installed', 'x_root')
def test_the_background_log_file_follows_the_environment(
    launcher: ModuleType, scratch: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    log_file = scratch / 'logs' / 'custom.log'
    monkeypatch.setenv('XPRA_LOG_FILE', str(log_file))
    starts = fake_xpra_start(launcher, monkeypatch, returncode=0, goes_live=True)
    assert launcher.main(['--display', '1', '--background']) == 0
    assert starts[0][-1] == f'--log-file={log_file}'
    assert log_file.parent.is_dir()


@pytest.mark.parametrize(
    ('returncode', 'message'),
    [
        (3, 'failed to start in background mode'),
        (0, 'did not produce a live session on :1'),
    ],
)
def test_a_background_start_that_never_goes_live_fails(
    launcher: ModuleType,
    scratch: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    returncode: int,
    message: str,
) -> None:
    fake_xpra_start(launcher, monkeypatch, returncode=returncode, goes_live=False)
    monkeypatch.setattr(launcher.time, 'sleep', lambda _seconds: None)
    assert launcher.background(['xpra', 'start', ':1'], ':1', scratch / 'xpra.log') == 1
    assert message in capsys.readouterr().out


@pytest.mark.usefixtures('xpra_installed')
def test_a_supervised_start_refuses_a_duplicate(
    launcher: ModuleType,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    starts = fake_xpra_start(launcher, monkeypatch, returncode=0, goes_live=False)
    assert launcher.main(['--supervised']) == 1
    assert starts == []
    assert 'refusing to start a duplicate' in capsys.readouterr().out


@pytest.mark.usefixtures('xpra_installed')
def test_a_supervised_start_clears_the_display_then_becomes_xpra(
    launcher: ModuleType, monkeypatch: pytest.MonkeyPatch
) -> None:
    class Replaced(Exception):
        """Stands in for execvp, which never returns."""

    events: list[tuple[object, ...]] = []

    def execvp(file: str, args: list[str]) -> None:
        events.append(('exec', file, args[:3], '--daemon=no' in args))
        raise Replaced

    def set_handler(signum: int, handler: object) -> None:
        if handler == signal.SIG_DFL:
            events.append(('default', signum))

    fake_xpra_list(launcher, monkeypatch, '')
    monkeypatch.setattr(
        launcher, 'reclaim_orphaned_display', lambda display: events.append(('reclaim', display))
    )
    monkeypatch.setattr(
        launcher, 'ensure_display_lock_is_clear', lambda display: events.append(('lock', display))
    )
    monkeypatch.setattr(launcher.signal, 'signal', set_handler)
    monkeypatch.setattr(launcher.os, 'execvp', execvp)
    with pytest.raises(Replaced):
        launcher.main(['--supervised'])
    assert events == [
        ('reclaim', ':100'),
        ('lock', ':100'),
        ('default', signal.SIGTERM),
        ('default', signal.SIGINT),
        ('exec', 'xpra', ['xpra', 'start', ':100'], True),
    ]


@pytest.mark.usefixtures('xpra_installed', 'x_root')
@pytest.mark.parametrize(('returncode', 'expected'), [(0, 0), (3, 1)])
def test_a_foreground_start_reports_how_xpra_ended(
    launcher: ModuleType, monkeypatch: pytest.MonkeyPatch, returncode: int, expected: int
) -> None:
    starts = fake_xpra_start(launcher, monkeypatch, returncode=returncode, goes_live=False)
    assert launcher.main(['--display', '1', '--port', '14501']) == expected
    assert len(starts) == 1
    assert starts[0][2] == ':1'
    assert '--bind-tcp=127.0.0.1:14501' in starts[0]
    assert '--daemon=no' in starts[0]


@pytest.mark.usefixtures('xpra_installed')
def test_a_foreground_start_beside_its_own_live_session_is_skipped(
    launcher: ModuleType,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    starts = fake_xpra_start(launcher, monkeypatch, returncode=0, goes_live=False)
    assert launcher.main([]) == 0
    assert starts == []
    assert 'Xpra already running on :100' in capsys.readouterr().out
