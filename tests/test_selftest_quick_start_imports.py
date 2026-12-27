"""Subprocess regression tests for the installed selftest's Quick Start imports."""

import subprocess
import sys
from pathlib import Path

import pytest

from tesseract_robotics.selftest import REPORT_NAME

_RUN_SELFTEST = """
import sys

sys.modules["pytest"] = None
for name in sys.argv[1:]:
    sys.modules[name] = None

from tesseract_robotics.selftest import main
sys.exit(main())
"""


def _run_selftest(tmp_path: Path, *blocked_imports: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-c", _RUN_SELFTEST, *blocked_imports],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=600,
    )


@pytest.mark.parametrize("blocked_import", ["viser", "tesseract_robotics.viewer"])
def test_selftest_reports_missing_quick_start_import(tmp_path: Path, blocked_import: str) -> None:
    proc = _run_selftest(tmp_path, blocked_import)

    assert proc.returncode == 1, proc.stdout + proc.stderr
    report = (tmp_path / REPORT_NAME).read_text()
    assert "FAIL  Quick Start imports (" in report
    assert "from tesseract_robotics.viewer import TesseractViewer" in report
    assert f"ModuleNotFoundError: import of {blocked_import} halted" in report
    for check in (
        "discovered imports",
        "load a robot",
        "forward and inverse kinematics",
        "collision check",
        "short plan",
    ):
        assert f"PASS  {check} (" in report


def test_selftest_reports_quick_start_import_coverage(tmp_path: Path) -> None:
    proc = _run_selftest(tmp_path)

    assert proc.returncode == 0, proc.stdout + proc.stderr
    report = (tmp_path / REPORT_NAME).read_text()
    assert "PASS  Quick Start imports (" in report
    assert "README Quick Start" in report
    assert "tesseract_robotics.viewer.TesseractViewer" in report
