"""An OMPL objective created during shutdown still needs its worker's identity."""

import pytest

from .test_task_composer_lifetime import _GATED, _run


def test_worker_stays_discoverable_during_exit() -> None:
    out = _run(
        _GATED
        + """
import atexit
from tesseract_robotics.task_composer import _current_worker_executor


class InspectPool(Gate):
    def create(self, *args):
        entered.set()
        release.wait()
        # This is the lookup made by OMPL's wrapper when creating a Python objective.
        print("POOL VISIBLE", _current_worker_executor() is executor, flush=True)
        return super().create(*args)


for name in STANDARD_PROFILE_NAMES:
    gated_profiles.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, name, InspectPool())
executor = factory.createTaskComposerExecutor("TaskflowExecutor")
node = factory.createTaskComposerNode(GATED)
future = executor.run(node, gated_storage(node))
entered.wait()
# The binding's exit handler runs next and releases the GIL to join the worker.
atexit.register(release.set)
"""
    )
    assert "POOL VISIBLE True" in out, out


@pytest.mark.parametrize("by_name", [True, False], ids=["name", "getTask"])
def test_exit_drain_preserves_replacement_of_completed_server_tasks(by_name: bool) -> None:
    out = _run(
        _GATED
        + f"\nby_name = {by_name!r}\n"
        + """
import atexit

server = TaskComposerServer()
server.loadConfig(config_path, GeneralResourceLocator(paths=[get_tesseract_resource_path()]))
pool_b = server.getExecutor("TaskflowExecutor")
task_b = "TrajOptPipeline"


class ReplaceCompleted(Gate):
    def create(self, *args):
        entered.set()
        release.wait()
        other.wait()
        pool_b.waitForIdle()
        assert other.context.isSuccessful()
        server.addTask(factory.createTaskComposerNode(task_b))
        print("COMPLETED TASK REPLACED", flush=True)
        return super().create(*args)


for name in STANDARD_PROFILE_NAMES:
    gated_profiles.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, name, ReplaceCompleted())
pool_a = factory.createTaskComposerExecutor("TaskflowExecutor")
node = factory.createTaskComposerNode(GATED)
held = pool_a.run(node, gated_storage(node))
entered.wait()
# The exit handler sees both futures. Pool A is waiting for independent pool B.
argument = task_b if by_name else server.getTask(task_b)
other = server.run(argument, make_storage(factory.createTaskComposerNode(task_b)), False, "TaskflowExecutor")
del argument
atexit.register(release.set)
"""
    )
    assert "COMPLETED TASK REPLACED" in out, out
