"""Run the documented exercise against the installed planner in fresh processes."""

import subprocess
import sys
from importlib.metadata import version
from pathlib import Path

# Allow discovery, two solves plus their results, and graceful shutdown on a loaded host.
EXERCISE_TIMEOUT_S = 120


def test_installed_preview() -> None:
    assert version("tesseract-robotics-nanobind") == version("tesseract-robotics-nanobind-support")
    subprocess.run(
        [sys.executable, "demo.py", "--trials", "2"],
        cwd=Path(__file__).resolve().parents[1],
        check=True,
        timeout=EXERCISE_TIMEOUT_S,
    )
