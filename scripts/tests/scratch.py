"""Where tests put scratch files: the repository's .tmp (AGENTS.md, temporary files)."""

import os
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]

# A launcher may set its own root, so files it leaves never block a later run.
TMP_ROOT = Path(os.environ.get('AGENTDEV_TEST_TMP_ROOT', REPO_ROOT / '.tmp' / 'agentdev-tests'))
