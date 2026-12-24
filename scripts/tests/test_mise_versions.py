"""Tests that mise.toml pins the tool versions installed here; CI runs them in the dev image."""

from __future__ import annotations

from pathlib import Path
import re
import shutil
import subprocess
import tomllib

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
TOOLS = tomllib.loads((REPO_ROOT / 'mise.toml').read_text())['tools']


@pytest.mark.parametrize('name', TOOLS)
def test_pin_equals_the_installed_version(name: str) -> None:
    """A dev image with a different version fails here until mise.toml follows it."""
    pin = TOOLS[name]
    expected = pin if isinstance(pin, str) else pin['version']
    command = name.rsplit('/', 1)[-1]
    if shutil.which(command) is None:
        pytest.skip(f'{command} is not installed')

    output = subprocess.run([command, '--version'], check=True, capture_output=True, text=True)

    installed = re.search(r'\d+\.\d+\.\d+', output.stdout)
    assert installed is not None, output.stdout
    assert installed.group() == expected
