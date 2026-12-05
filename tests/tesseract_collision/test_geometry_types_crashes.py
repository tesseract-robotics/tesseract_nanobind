"""The crashing cells of the geometry support table, each pinned in a child interpreter (#486).

`SUPPORT` (test_geometry_types_backends.py) marks some cells `Outcome.CRASHES`, and FCL's plane
`Outcome.ZERO_MARGIN_ONLY` because a positive margin crashes it. Each such cell runs here in its own
child interpreter, which replays the cell's scene up to the call `CRASHES_ON` names. The test
asserts that the child reached that call, that the call did not return, and that the process died
of a memory fault. When upstream fixes one, the call returns or raises a Python exception instead,
and the test fails until the cell in `SUPPORT` says what the manager now does.

The child embeds the plugin config, the geometry and the manager calls as literals, so it needs
nothing from the test package.
"""

import signal
import subprocess
import sys

import numpy as np
import pytest

from tesseract_robotics.common import Isometry3d
from tesseract_robotics.geometry import GeometryType

from ..contact_manager_backends import BACKENDS_YAML, CONTINUOUS_MANAGERS, MANAGERS
from . import test_geometry_types_backends as table

# [s] Bound on one child: an import, a plugin load and one manager call take about 1 s.
CHILD_TIMEOUT_S = 60
# Printed by the child right before and right after the call that crashes.
CALLING = "CALLING"
RETURNED = "RETURNED"
# Windows' STATUS_ACCESS_VIOLATION, the exit status of a process killed by an invalid memory access
# (ntstatus.h). subprocess reports the DWORD exit code unsigned (3221225477); its signed form
# (-1073741819) is accepted too, as some launchers pass it on that way.
STATUS_ACCESS_VIOLATION = 0xC0000005
# Return codes of a child that died of a memory fault. On POSIX subprocess reports death by signal
# N as -N: a null dereference raises SIGSEGV, and macOS raises SIGBUS for some invalid addresses.
CRASH_STATUSES = (
    frozenset({STATUS_ACCESS_VIOLATION, STATUS_ACCESS_VIOLATION - 2**32})
    if sys.platform == "win32"
    else frozenset({-signal.SIGSEGV, -signal.SIGBUS})
)
# The Win32 SetErrorMode flags SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX: the child dies with
# its status instead of opening an error dialog that would wait for a click.
WINDOWS_NO_ERROR_DIALOGS = 0x0001 | 0x0002

_CHILD = """
import sys

if sys.platform == "win32":
    import ctypes

    ctypes.windll.kernel32.SetErrorMode({error_mode})
else:
    import resource

    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))  # no core file for the expected crash

import numpy as np

from tesseract_robotics.collision import (
    ContactManagersPluginFactory,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
)
from tesseract_robotics.common import CollisionMarginData, GeneralResourceLocator, Isometry3d
from tesseract_robotics.geometry import Plane, PolygonMesh, Sphere


def arg(value):
    return Isometry3d(np.array(value["pose"])) if isinstance(value, dict) else value


factory = ContactManagersPluginFactory({config!r}, GeneralResourceLocator())
manager = factory.{create}({name!r})
identity = Isometry3d(np.eye(4))


def add():
    manager.addCollisionObject("geometry", 0, [{geometry}], [identity])


def place():
    manager.addCollisionObject("probe", 0, [Sphere({probe_radius!r})], [identity])
    for method, args in {calls!r}:
        getattr(manager, method)(*map(arg, args))


def check():
    manager.setCollisionMarginData(CollisionMarginData({margin!r}))
    manager.contactTest(ContactResultMap(), ContactRequest(ContactTestType.CLOSEST))


for call, step in (("addCollisionObject", add), ("place", place), ("contactTest", check)):
    if call == {crash_call!r}:
        print({calling!r}, flush=True)
    step()
    if call == {crash_call!r}:
        print({returned!r}, flush=True)
"""


class NoChildSourceError(Exception):
    """A crashing cell's geometry type has no source form for the child interpreter yet."""


def _geometry_source(geometry):
    """Python source that rebuilds `geometry` in the child; geometry does not pickle."""
    kind = geometry.getType()
    if kind == GeometryType.PLANE:
        return f"Plane({geometry.getA()!r}, {geometry.getB()!r}, {geometry.getC()!r}, {geometry.getD()!r})"
    if kind == GeometryType.POLYGON_MESH:
        vertices = [[float(x) for x in vertex] for vertex in geometry.getVertices()]
        faces = geometry.getFaces().tolist()
        return f"PolygonMesh({vertices!r}, np.array({faces!r}, dtype=np.int32))"
    raise NoChildSourceError(f"{kind.name}: add its source form to _geometry_source")


class _Recorder:
    """Stands in for a manager and records the calls made on it, poses as nested lists."""

    def __init__(self):
        self.calls = []

    def __getattr__(self, method):
        def record(*args):
            self.calls.append((method, [_encode(arg) for arg in args]))

        return record


def _encode(arg):
    if isinstance(arg, Isometry3d):
        return {"pose": np.asarray(arg.matrix).tolist()}
    return arg


def _child_script(row, manager_name, role):
    """The cell's scene: the geometry added, the probe penetrating it, a check at MARGIN.

    FCL's plane crashes only while the probe penetrates it or lies within about half the margin
    of it (measured on macOS arm64: 0.01 m crashes at a 0.05 m margin, 0.03 m returns no contact),
    so the probe penetrates rather than sit at NEAR_GAP.
    """
    scene = table.SCENES[row]
    recorder = _Recorder()
    table._activate(recorder, role)
    table._place(recorder, scene, role, table.OVERLAP_GAP)
    kind = "Continuous" if manager_name in CONTINUOUS_MANAGERS else "Discrete"
    return _CHILD.format(
        error_mode=WINDOWS_NO_ERROR_DIALOGS,
        config=BACKENDS_YAML,
        create=f"create{kind}ContactManager",
        name=manager_name,
        geometry=_geometry_source(scene.make()),
        probe_radius=table.PROBE_RADIUS,
        calls=recorder.calls,
        margin=table.MARGIN,
        crash_call=table.crash_for(row, manager_name).call,
        calling=CALLING,
        returned=RETURNED,
    )


_CRASHING = {table.Outcome.CRASHES, table.Outcome.ZERO_MARGIN_ONLY}
CASES = [
    pytest.param(row, name, role, id=f"{name}-{table._row_id(row)}-{role.name}")
    for row, cells in table.SUPPORT.items()
    for name in MANAGERS
    for role in table._roles(name)
    if table._cell(row, name, role) in _CRASHING
]


@pytest.mark.parametrize(("row", "manager_name", "role"), CASES)
def test_crashing_cell_still_crashes(row, manager_name, role):
    """The call `CRASHES_ON` names kills the child; a return or an exception means a fix landed."""
    crash = table.crash_for(row, manager_name)
    proc = subprocess.run(
        [sys.executable, "-c", _child_script(row, manager_name, role)],
        capture_output=True,
        text=True,
        timeout=CHILD_TIMEOUT_S,
        check=False,
    )
    cell = f"SUPPORT[{table._row_id(row)}][{manager_name}] ({role.value})"
    tail = proc.stderr[-800:]
    assert CALLING in proc.stdout, (
        f"{cell}: the child died before reaching {crash.call} (rc={proc.returncode}): {tail}"
    )
    assert RETURNED not in proc.stdout, (
        f"{cell}: {crash.call} now returns; the crash is fixed, change the cell to what the "
        f"manager does now and drop its CRASHES_ON entry if no cell uses it (rc={proc.returncode})"
    )
    assert "Traceback" not in proc.stderr, (
        f"{cell}: {crash.call} now raises a Python exception instead of crashing; change the cell "
        f"to the outcome that raise is: {tail}"
    )
    assert proc.returncode in CRASH_STATUSES, (
        f"{cell}: {crash.call} did not return, but the child exited with {proc.returncode}, not a "
        f"memory fault ({sorted(CRASH_STATUSES)}): {tail}"
    )


def test_every_crashing_cell_has_a_case():
    """Each cell the table marks as crashing is a case here, so a table edit changes the cases."""
    crashing = sum(
        1
        for cells in table.SUPPORT.values()
        for name, cell in cells.items()
        for outcome in (cell if isinstance(cell, table.Cast) else (cell,))
        if outcome in _CRASHING
    )
    assert crashing == len(CASES) > 0
