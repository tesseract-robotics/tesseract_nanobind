"""An executor returned by a server owns its pool independently of the server (#604)."""

import subprocess
import sys

import pytest

from .test_task_composer_lifetime import _GATED, _PREAMBLE, TIMEOUT_S

# Reserve half the child deadline for completing the run and joining both pools.
ENTRY_TIMEOUT_S = TIMEOUT_S // 2

# Taskflow workers are native threads, invisible to threading.enumerate(). Sample the
# interpreter while it waits for the OS query, including before the first pool exists.
_PROBE = """
import gc
import subprocess
import sys
from os import getpid

from tesseract_robotics.task_composer import (
    TaskComposerServer,
    TaskflowTaskComposerExecutor,
)


def threads() -> int:
    if sys.platform == "win32":
        command = f"(Get-Process -Id {getpid()}).Threads.Count"
        return int(subprocess.check_output(["powershell", "-NoProfile", "-Command", command]))
    flag = "-M" if sys.platform == "darwin" else "-L"
    lines = subprocess.check_output(["ps", flag, "-p", str(getpid())]).splitlines()
    return len(lines) - 1  # header
"""


def _run(script: str) -> list[int]:
    proc = subprocess.run(
        [sys.executable, "-c", _PROBE + script],
        capture_output=True,
        text=True,
        timeout=TIMEOUT_S,
        check=False,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "nanobind: leaked" not in proc.stderr, proc.stdout + proc.stderr
    return [
        int(line.removeprefix("WORKERS "))
        for line in proc.stdout.splitlines()
        if line.startswith("WORKERS ")
    ]


@pytest.mark.parametrize("lookup", [False, True], ids=["add-only", "lookup"])
def test_idle_workers_released(lookup: bool) -> None:
    counts = _run(f"""
baseline = threads()
for _ in range(3):
    server = TaskComposerServer()
    executor = TaskflowTaskComposerExecutor("pool", 1)
    server.addExecutor(executor)
    if {lookup}:
        assert server.getExecutor("pool") is executor
    print("WORKERS", threads() - baseline)
    del executor, server
    gc.collect()
    print("WORKERS", threads() - baseline)
""")
    assert counts == [1, 0] * 3


@pytest.mark.parametrize("origin", ["python", "factory", "server"])
@pytest.mark.parametrize("replace", [False, True], ids=["destroy", "replace"])
def test_retained_executor(origin: str, replace: bool) -> None:
    counts = _run(f"""
from tesseract_robotics import get_task_composer_config_path, get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.task_composer import (
    TaskComposerDataStorage, TaskComposerGraph, TaskComposerPluginFactory,
)

name = "TaskflowExecutor"
origin = {origin!r}
config = get_task_composer_config_path()
locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
baseline = threads()
server = TaskComposerServer()
if origin == "server":
    server.loadConfig(config, locator)
elif origin == "factory":
    factory = TaskComposerPluginFactory(config, locator)
    server.addExecutor(factory.createTaskComposerExecutor(name))
    del factory
else:
    server.addExecutor(TaskflowTaskComposerExecutor(name, 1))
workers = server.getWorkerCount(name)
handle = server.getExecutor(name)
if {replace}:
    replacement_workers = 2
    server.addExecutor(TaskflowTaskComposerExecutor(name, replacement_workers))
    assert server.getWorkerCount(name) == replacement_workers
    active = threads() - baseline
    assert active == workers + replacement_workers, (active, workers, replacement_workers)
del server
gc.collect()
assert handle.getName() == name
assert handle.getWorkerCount() == workers
active = threads() - baseline
assert active == workers, (active, workers)
future = handle.run(TaskComposerGraph("retained"), TaskComposerDataStorage())
future.wait()
assert future.context.isSuccessful()
assert [info.name for info in future.context.task_infos.getInfoMap().values()] == ["retained"]
del handle
gc.collect()
print("WORKERS", threads() - baseline)
""")
    assert counts == [0]


def test_replaced_executor_finishes_in_flight_run() -> None:
    counts = _run(
        _PREAMBLE
        + _GATED
        + f"""
node = factory.createTaskComposerNode(GATED)
baseline = threads()
server = TaskComposerServer()
server.addExecutor(TaskflowTaskComposerExecutor("pool", 1))
handle = server.getExecutor("pool")
future = server.run(node, gated_storage(node), False, "pool")
try:
    assert entered.wait({ENTRY_TIMEOUT_S}), "worker did not enter the profile"
    server.addExecutor(TaskflowTaskComposerExecutor("pool", 1))
    del server
    gc.collect()
    print("WORKERS", threads() - baseline)
finally:
    release.set()
future.wait()
assert future.context.isSuccessful()
del future
gc.collect()
print("WORKERS", threads() - baseline)
del handle
gc.collect()
print("WORKERS", threads() - baseline)
"""
    )
    # The run owns both the server (replacement pool) and its original executor.
    # After wait(), the caller alone holds the original executor.
    assert counts == [2, 1, 0]
