"""Exercise blocking batches on real Taskflow workers, including Python profile callbacks."""

import gc
import threading
import weakref

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.motion_planners_trajopt_ifopt import (
    TrajOptIfoptCompositeProfile,
    TrajOptIfoptDefaultCompositeProfile,
)
from tesseract_robotics.planning import (
    EmptyProgramError,
    JointTarget,
    MotionProgram,
    Robot,
    StateTarget,
    TaskComposer,
)
from tesseract_robotics.planning.errors import PlanEachFromWorkerError
from tesseract_robotics.planning.profiles import (
    TRAJOPT_IFOPT_DEFAULT_NAMESPACE,
    create_trajopt_ifopt_default_profiles,
)
from tesseract_robotics.task_composer import TaskflowTaskComposerExecutor

from ..planning_validity import JointGoal, assert_trajectory_valid

# These are deadlock guards, never evidence of overlap. Allow a cold plugin load on CI.
CALLBACK_DEADLINE_S = 20
pytestmark = pytest.mark.timeout(3 * CALLBACK_DEADLINE_S)
PIPELINE = "TrajOptIfoptPipeline"


@pytest.fixture(scope="module")
def robot():
    return Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )


def _candidate(name, shoulder_rad):
    return (
        MotionProgram("manipulator", "tool0", "base_link", profile=name)
        .move_to(StateTarget(np.zeros(6)))
        .move_to(JointTarget([shoulder_rad, 0, 0, 0, 0, 0]))
    )


class _Profile(TrajOptIfoptCompositeProfile):
    """Run a synchronization point inside a native task, then use the real cost terms."""

    def __init__(self, callback):
        super().__init__()
        self.callback = callback
        self.inner = TrajOptIfoptDefaultCompositeProfile()

    def create(self, composite_manip_info, env, nodes, fixed_indices):
        self.callback()
        return self.inner.create(composite_manip_info, env, nodes, fixed_indices)


class _ObservedExecutor(TaskflowTaskComposerExecutor):
    """Observe outstanding *runs*, including tasks waiting for an executor worker."""

    def __init__(self, workers):
        super().__init__("supplied", workers)
        self.runs = []
        self.ready_at_submit = []

    def run(self, node, data_storage):
        self.ready_at_submit.append([future.ready() for future in self.runs])
        future = super().run(node, data_storage)
        self.runs.append(future)
        return future


@pytest.mark.parametrize(("workers", "limit"), [(2, None), (3, 2)])
def test_third_runs_while_first_is_waiting(robot, workers, limit):
    executor = _ObservedExecutor(workers)
    composer = TaskComposer.from_config(executor=executor)
    first_entered, third_entered = threading.Event(), threading.Event()

    def first():
        first_entered.set()
        assert third_entered.wait(CALLBACK_DEADLINE_S), "batch waited for its oldest request"

    def second():
        assert first_entered.wait(CALLBACK_DEADLINE_S), "requests did not overlap"

    callbacks = {"first": first, "second": second, "third": third_entered.set}
    profiles = create_trajopt_ifopt_default_profiles(list(callbacks))
    for name, callback in callbacks.items():
        profiles.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, name, _Profile(callback))
    goals = [0.3, -0.2, 0.1]
    programs = [_candidate(name, goal) for name, goal in zip(callbacks, goals, strict=True)]
    results = composer.plan_each(
        robot, programs, pipeline=PIPELINE, profiles=profiles, max_in_flight=limit
    )

    assert executor.ready_at_submit == [[], [False], [False, True]]
    for result, goal in zip(results, goals, strict=True):
        assert_trajectory_valid(robot, result, JointGoal.build([goal, 0, 0, 0, 0, 0]))


@pytest.mark.parametrize(("workers", "limit"), [(1, None), (1, 3), (3, 1)])
def test_one_slot_uses_supplied_executor_without_queueing_more(robot, workers, limit):
    executor = _ObservedExecutor(workers)
    composer = TaskComposer.from_config(executor=executor)
    program = _candidate("DEFAULT", 0.3)
    results = composer.plan_each(robot, [program] * 3, max_in_flight=limit)
    assert executor.ready_at_submit == [[], [True], [True, True]]
    for result in results:
        assert_trajectory_valid(robot, result, JointGoal.build([0.3, 0, 0, 0, 0, 0]))


@pytest.mark.timeout(3 * CALLBACK_DEADLINE_S, method="thread")
def test_callbacks_cannot_queue_a_batch_behind_themselves(robot):
    workers = 2
    executor = _ObservedExecutor(workers)
    outer = TaskComposer.from_config(executor=executor)
    same_pool = TaskComposer.from_config(executor=executor)
    independent = TaskComposer.from_config(num_threads=1)
    entered = threading.Barrier(workers, timeout=CALLBACK_DEADLINE_S)
    finished = []

    def callback():
        entered.wait()
        # A third request would make both workers poll for a free slot.
        programs = [_candidate("DEFAULT", 0.1)] * (workers + 1)
        with pytest.raises(PlanEachFromWorkerError, match="own executor"):
            same_pool.plan_each(robot, programs)
        finished.append(independent.plan_each(robot, programs[:1])[0])

    profiles = create_trajopt_ifopt_default_profiles(["outer"])
    profile = _Profile(callback)
    reference = weakref.ref(profile)
    profiles.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, "outer", profile)
    results = outer.plan_each(robot, [_candidate("outer", 0.3)] * workers, PIPELINE, profiles)
    assert len(executor.runs) == len(finished) == workers
    for result in results:
        assert_trajectory_valid(robot, result, JointGoal.build([0.3, 0, 0, 0, 0, 0]))
    for result in finished:
        assert_trajectory_valid(robot, result, JointGoal.build([0.1, 0, 0, 0, 0, 0]))
    # The observer alone retains completed futures. Their profiles capture same_pool.
    executor.runs.clear()
    del profiles, profile, results, result
    gc.collect()
    assert reference() is None


def test_error_drains_started_run_and_releases_profiles_before_reuse(robot):
    executor = _ObservedExecutor(2)
    composer = TaskComposer.from_config(executor=executor)
    called = threading.Event()
    profile = _Profile(called.set)
    reference = weakref.ref(profile)
    profiles = create_trajopt_ifopt_default_profiles()
    profiles.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, "DEFAULT", profile)
    valid = _candidate("DEFAULT", 0.3)
    empty = MotionProgram("manipulator", "tool0", "base_link")
    with pytest.raises(EmptyProgramError, match=r"programs\[1\]"):
        composer.plan_each(robot, [valid, empty, valid], pipeline=PIPELINE, profiles=profiles)

    assert len(executor.runs) == 1
    assert called.is_set()
    assert executor.runs[0].ready()
    executor.runs.clear()
    del profiles, profile
    gc.collect()
    assert reference() is None
    (result,) = composer.plan_each(robot, [valid])
    assert_trajectory_valid(robot, result, JointGoal.build([0.3, 0, 0, 0, 0, 0]))


@pytest.mark.parametrize("limit", [0, -1, True, 1.5])
def test_bad_limit_rejected_before_submission(robot, limit):
    executor = _ObservedExecutor(2)
    composer = TaskComposer.from_config(executor=executor)
    with pytest.raises(ValueError, match="max_in_flight"):
        composer.plan_each(robot, [_candidate("DEFAULT", 0.3)], max_in_flight=limit)
    assert not executor.runs
