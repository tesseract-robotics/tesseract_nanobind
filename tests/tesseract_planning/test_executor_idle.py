"""A Taskflow pool must drain without starving Python or waiting on itself (#633)."""

import sys
from collections.abc import Callable
from threading import Event

import pytest

from tesseract_robotics import get_tesseract_resource_path, task_composer
from tesseract_robotics import motion_planners_ompl as ompl
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import MotionProgram, Robot, TaskComposer
from tesseract_robotics.planning.composer import _PendingPlan
from tesseract_robotics.planning.profiles import (
    TRAJOPT_IFOPT_DEFAULT_NAMESPACE,
    create_trajopt_ifopt_default_profiles,
)
from tesseract_robotics.planning.profiles.names import OMPL_DEFAULT_NAMESPACE
from tesseract_robotics.task_composer import (
    TaskComposerDataStorage,
    TaskComposerGraph,
    TaskflowTaskComposerExecutor,
)

from ..conftest import OMPL_RNG_SEED
from ..tesseract_motion_planners.ompl_helpers import (
    OMPL_NAMESPACE,
    _configure,
    _request,
    run_child,
    sphere_scene,
)
from ..tesseract_motion_planners.test_ompl_objective import StateCostProfile
from .test_plan_each_executor import CALLBACK_DEADLINE_S, PIPELINE, _candidate, _Profile
from .test_plan_each_motion import WAIST
from .test_plan_each_ompl_worker import SEARCH_BUDGET_S, _run_graph

# Allow for cold plugin loading, the callback gates and interpreter shutdown.
WATCHDOG_S = 3 * CALLBACK_DEADLINE_S
PLANNERS = {"RRTstar": ompl.RRTstarConfigurator, "EITstar": ompl.EITstarConfigurator}

# The shared planning fixtures predate type annotations.
candidate: Callable[[str, float], MotionProgram] = _candidate
worker_profile: Callable[[Callable[[], None]], _Profile] = _Profile
cost_profile: Callable[[type[ompl.StateCostIntegralObjective]], StateCostProfile] = StateCostProfile


def _robot() -> Robot:
    return Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )


def _start(composer: TaskComposer, robot: Robot, callback: Callable[[], None]) -> _PendingPlan:
    profiles = create_trajopt_ifopt_default_profiles()
    profiles.addProfile(TRAJOPT_IFOPT_DEFAULT_NAMESPACE, "DEFAULT", worker_profile(callback))
    return composer._start_plan(
        robot, candidate("DEFAULT", WAIST), PIPELINE, profiles, auto_seed=True
    )


def _idle_and_reuse() -> None:
    pool = TaskflowTaskComposerExecutor(1)
    pool.waitForIdle()
    future = pool.run(TaskComposerGraph("after idle"), TaskComposerDataStorage())
    pool.waitForIdle()
    assert future.ready() and future.context.isSuccessful()


def _drain_after_one_result() -> None:
    pool = TaskflowTaskComposerExecutor(2)
    composer = TaskComposer.from_config(executor=pool)
    robot = _robot()
    entered, release = Event(), Event()
    waiting, returned = Event(), Event()

    def hold() -> None:
        entered.set()
        assert release.wait(CALLBACK_DEADLINE_S), "the second worker never released the first"

    def release_held() -> None:
        assert waiting.wait(CALLBACK_DEADLINE_S)
        assert pool.isWorkerThread() and not returned.is_set()
        assert not held.future.ready()
        release.set()

    previous = sys.getswitchinterval()
    held = _start(composer, robot, hold)
    try:
        assert entered.wait(CALLBACK_DEADLINE_S), "the first worker never entered the profile"
        short = pool.run(TaskComposerGraph("short"), TaskComposerDataStorage())
        short.wait()
        assert short.context.isSuccessful()
        assert not held.future.ready()

        other = _start(composer, robot, release_held)
        # Prevent a periodic GIL handoff between signalling and entering the native wait.
        sys.setswitchinterval(WATCHDOG_S)
        waiting.set()
        pool.waitForIdle()
        returned.set()
        assert release.is_set(), "waitForIdle returned before the Python callback ran"
        assert pool.getTaskCount() == 0
        for pending in (held, other):
            assert pending.future.ready()
            assert pending.future.context.isSuccessful()
    finally:
        sys.setswitchinterval(previous)
        waiting.set()
        release.set()


def _check_self_wait(pool: TaskflowTaskComposerExecutor, checked: Event) -> None:
    with pytest.raises(task_composer.ExecutorSelfWaitError):
        pool.waitForIdle()
    if not checked.is_set():
        assert issubclass(task_composer.ExecutorSelfWaitError, RuntimeError)
        _idle_and_reuse()  # A different pool, even with the same default name.
        checked.set()


def _reject_worker() -> None:
    pool = TaskflowTaskComposerExecutor(1)
    checked = Event()

    def callback() -> None:
        assert pool.isWorkerThread()
        _check_self_wait(pool, checked)

    composer = TaskComposer.from_config(executor=pool)
    pending = _start(composer, _robot(), callback)
    pending.future.wait()
    assert checked.is_set(), "the worker did not reject its own pool and drain the other"
    assert pending.future.context.isSuccessful()


@pytest.mark.parametrize("probe", ["_idle_and_reuse", "_drain_after_one_result", "_reject_worker"])
def test_wait_for_idle(probe: str) -> None:
    run_child(__name__, probe, timeout_s=WATCHDOG_S)


def _nested_solve(pool: TaskflowTaskComposerExecutor) -> None:
    """A synchronous solve started by an objective still holds up its outer pool."""
    seen = Event()

    class Inner(ompl.StateCostIntegralObjective):
        def stateCost(self, values: object) -> float:
            assert ompl.isObjectiveCallbackFor(pool), "lost the outer pool in the inner solve"
            if not seen.is_set():
                with pytest.raises(task_composer.ExecutorSelfWaitError):
                    pool.waitForIdle()
                seen.set()
            return 1.0

    robot, names = sphere_scene()
    profile = cost_profile(Inner)
    _configure(profile, SEARCH_BUDGET_S)
    response = ompl.OMPLMotionPlanner(OMPL_NAMESPACE).solve(_request(robot.env, names, profile))
    assert response.successful, response.message
    assert seen.is_set()


def _objective(planner: str, direct_graph: bool, nested: bool = False) -> None:
    ompl.RNG_setSeed(OMPL_RNG_SEED)
    pool = TaskflowTaskComposerExecutor(1)
    checked = Event()

    class Objective(ompl.StateCostIntegralObjective):
        def stateCost(self, values: object) -> float:
            if not pool.isWorkerThread():
                # EIT* calls through both motion costs and estimates. Check every route.
                assert ompl.isObjectiveCallbackFor(pool)
                if nested and not checked.is_set():
                    _nested_solve(pool)
                    assert ompl.isObjectiveCallbackFor(pool)
                _check_self_wait(pool, checked)
            return 1.0

    profile = cost_profile(Objective)
    profile.solver_config.planners = [PLANNERS[planner]()]
    profile.solver_config.optimize = True
    profile.solver_config.planning_time = SEARCH_BUDGET_S
    profiles = ProfileDictionary()
    profiles.addProfile(OMPL_DEFAULT_NAMESPACE, "DEFAULT", profile)
    composer = TaskComposer.from_config(executor=pool)
    robot, program = _robot(), candidate("DEFAULT", WAIST)
    if direct_graph:
        _run_graph(composer, robot, program, profiles)
    else:
        (plan,) = composer.plan_each(robot, [program], pipeline="OMPLPipeline", profiles=profiles)
        assert plan.successful, plan.message
    assert checked.is_set(), "no objective ran off the Taskflow worker"


@pytest.mark.ompl
@pytest.mark.parametrize("planner", list(PLANNERS))
@pytest.mark.parametrize("direct_graph", [False, True], ids=["plan_each", "graph.run"])
def test_objective_cannot_drain_its_waiting_pool(planner: str, direct_graph: bool) -> None:
    run_child(__name__, "_objective", planner, direct_graph, timeout_s=WATCHDOG_S)


@pytest.mark.ompl
def test_nested_solve_keeps_outer_pool() -> None:
    run_child(__name__, "_objective", "RRTstar", False, True, timeout_s=WATCHDOG_S)
