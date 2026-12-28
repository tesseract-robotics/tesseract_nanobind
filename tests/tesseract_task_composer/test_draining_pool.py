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


def test_exit_drain_drops_completed_views_before_reentrant_cleanup() -> None:
    """A destructor can re-enter addTask during another worker's waitForIdle."""
    out = _run(
        _GATED
        + """
import atexit

server = TaskComposerServer()
server.loadConfig(config_path, GeneralResourceLocator(paths=[get_tesseract_resource_path()]))
pool_b = server.getExecutor("TaskflowExecutor")
exit_started = threading.Event()
worker_ready = threading.Event()


class ReentrantOwner(TaskComposerServer):
    def __del__(self):
        # The completed run no longer has a user-owned getTask() view.
        server.addTask(factory.createTaskComposerNode(GATED))
        print("REPLACED ON REENTRY", flush=True)


class WaitForBoth(Gate):
    def create(self, *args):
        worker_ready.set()
        exit_started.wait()
        # The exit handler has claimed the original two runs. Submit a third
        # on B during shutdown, while the server's borrowed node is still busy.
        owner = ReentrantOwner()
        owner.addExecutor(pool_b)
        independent = factory.createTaskComposerNode("TrajOptPipeline")
        third = owner.run(independent, make_storage(independent), False, pool_b.getName())
        del owner
        release.set()
        # Cleanup will drop the third run's last owner. Its destructor must be
        # able to replace the first B task before this call returns.
        pool_b.waitForIdle()
        assert third.context.isSuccessful()
        return self.inner.create(*args)


profiles_a = create_trajopt_ifopt_default_profiles()
for name in STANDARD_PROFILE_NAMES:
    profiles_a.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, name, WaitForBoth())
pool_a = factory.createTaskComposerExecutor("TaskflowExecutor")
node = factory.createTaskComposerNode(GATED)
storage_a = make_storage(node)
storage_a.setData("profiles", AnyPoly_wrap_ProfileDictionary(profiles_a))
held = pool_a.run(node, storage_a)
worker_ready.wait()
task = server.getTask(GATED)
other = server.run(task, gated_storage(task), False, pool_b.getName())
del task
entered.wait()
atexit.register(exit_started.set)
"""
    )
    assert "REPLACED ON REENTRY" in out, out


@pytest.mark.parametrize("at_exit", [False, True], ids=["idle", "exit"])
def test_completed_views_go_before_owner_destructors(at_exit: bool) -> None:
    """An earlier owner's destructor may replace a later run's completed task."""
    out = _run(
        _GATED
        + f"\nat_exit = {at_exit!r}\n"
        + """
import atexit

server = TaskComposerServer()
server.loadConfig(config_path, GeneralResourceLocator(paths=[get_tesseract_resource_path()]))
pool = server.getExecutor("TaskflowExecutor")
task_name = "TrajOptPipeline"


class ReentrantOwner(TaskComposerServer):
    def __del__(self):
        server.addTask(factory.createTaskComposerNode(task_name))
        print("REPLACED ON REENTRY", flush=True)


# Keep the first run active across the second submission so both references
# are released by the same drain. Only the registry holds the first owner.
owner = ReentrantOwner()
owner.addExecutor(pool)
node = factory.createTaskComposerNode(GATED)
first = owner.run(node, gated_storage(node), False, pool.getName())
del owner
entered.wait()
task = server.getTask(task_name)
second = server.run(task, make_storage(task), False, pool.getName())
del task

if at_exit:
    atexit.register(release.set)
else:
    release.set()
    pool.waitForIdle()
    assert first.context.isSuccessful() and second.context.isSuccessful()
    print("WAIT RETURNED", flush=True)
"""
    )
    assert "REPLACED ON REENTRY" in out, out
    if not at_exit:
        assert out.index("REPLACED ON REENTRY") < out.index("WAIT RETURNED"), out
