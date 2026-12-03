"""A plain `import tesseract_robotics.planning` must exit clean (gh-464).

`typing.overload` records every overload stub in `typing._overload_registry`, and each
recorded function keeps its module's globals alive through `__globals__`. At shutdown
the registry outlives this package's modules, so nanobind reported the types their
globals reach as leaked on a bare import. The package registers
`typing.clear_overloads` with `atexit` to release the globals before teardown; this
test runs the import in a child process and fails on any stderr output, so the next
exit-time report is caught here instead of in a CI log check.
"""

from __future__ import annotations

import subprocess
import sys


def test_import_planning_exits_without_stderr() -> None:
    proc = subprocess.run(
        [sys.executable, "-I", "-c", "import tesseract_robotics.planning"],
        capture_output=True,
        text=True,
        timeout=600,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert proc.stderr == "", proc.stderr
