"""A failed measured solve remains visible when later solves succeed."""

from collections.abc import Callable, Iterator
from typing import ClassVar

import pytest

from tesseract_robotics.collision import CollisionEvaluatorType
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.planning import (
    CartesianTarget,
    JointTarget,
    MotionProgram,
    Pose,
    Robot,
    TaskComposer,
)
from tesseract_robotics.planning.composer import PlanningResult, TrajectoryPoint

from .benchmarks import planning_measurements, planning_requests
from .benchmarks import test_collision_backend_benchmarks as glass
from .benchmarks import test_parallel_scaling as scaling
from .benchmarks.conftest import BenchmarkRow, pytest_benchmark_group_stats
from .benchmarks.freespace_problems import GOAL, JOINT_END, JOINT_START, freespace_problem
from .benchmarks.planning_measurements import (
    PlanningBenchmarkError,
    PlanningRound,
    benchmark_plans,
    solve_timer,
)
from .benchmarks.planning_requests import check_plans
from .contact_manager_backends import DISCRETE_MANAGERS
from .planning_validity import CartesianGoal, JointGoal, assert_trajectory_valid


class _Benchmark:
    """The pedantic fixture's round interface, without xdist's benchmark disablement."""

    name: ClassVar[str] = "iiwa probe"
    enabled: ClassVar[bool] = True

    def __init__(self) -> None:
        self.group: str | None = None
        self.extra_info: dict[str, object] = {}
        self.durations: list[float] = []

    def pedantic(
        self,
        target: Callable[[], None],
        *,
        teardown: Callable[[], None],
        rounds: int,
        warmup_rounds: int,
    ) -> None:
        for index in range(warmup_rounds + rounds):
            before = solve_timer()
            target()
            if index >= warmup_rounds:
                duration = solve_timer() - before
                self.durations.append(duration)
            teardown()


def test_invalid_middle_round_records_its_cost_and_motion_check(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    robot, _ = freespace_problem()
    names = robot.get_joint_names("manipulator")
    program = (
        MotionProgram("manipulator", "tool0", "base_link")
        .set_joint_names(names[::-1])
        .move_to(JointTarget(JOINT_START[::-1]))
        .move_to(JointTarget(JOINT_START[::-1]))
    )
    composer = TaskComposer.from_config()
    valid = PlanningResult(True, trajectory=[TrajectoryPoint(names, JOINT_START)])
    invalid = PlanningResult(True, trajectory=[TrajectoryPoint(names, JOINT_END)])
    calls = iter([valid, valid, invalid, valid])  # warm-up, then three measured rounds
    seen: list[PlanningResult] = []
    time_ns = 0

    def solve(*_args: object) -> PlanningResult:
        nonlocal time_ns
        result = next(calls)
        robot.set_joints(result.trajectory[0].positions, joint_names=names)
        time_ns += 500_000_000 if result is invalid else 1_000_000_000
        return result

    def run(round_: PlanningRound) -> None:
        with check_plans(composer, round_):
            composer.plan(robot, program)

    def check(
        scene: Robot,
        result: PlanningResult,
        goal: JointGoal | CartesianGoal | None,
        *,
        group: str,
        check_collision: bool,
        start: dict[str, float] | None,
    ) -> None:
        nonlocal time_ns
        time_ns += 10_000_000_000  # Validation must not be included in the solve time.
        seen.append(result)
        assert_trajectory_valid(
            scene, result, goal, group=group, check_collision=check_collision, start=start
        )

    monkeypatch.setattr(composer, "plan", solve)
    monkeypatch.setattr(planning_requests, "assert_trajectory_valid", check)
    monkeypatch.setattr(planning_measurements, "perf_counter_ns", lambda: time_ns)
    benchmark = _Benchmark()
    with pytest.raises(PlanningBenchmarkError, match=r"iiwa probe.*round 2.*first state"):
        benchmark_plans(benchmark, run, rounds=3)
    assert len(seen) == 4
    assert all(
        actual is expected
        for actual, expected in zip(seen, [valid, valid, invalid, valid], strict=True)
    )
    assert benchmark.durations == [1.0, 0.5, 1.0]
    valid_row: BenchmarkRow = {"extra_info": {"plans_verified": True}}
    unrelated: BenchmarkRow = {"extra_info": {"kind": "query"}}
    rows: list[BenchmarkRow] = [{"extra_info": benchmark.extra_info}, valid_row, unrelated]
    pytest_benchmark_group_stats(rows)
    assert rows == [valid_row, unrelated]
    assert benchmark.extra_info["attempts"] == 3
    assert benchmark.extra_info["valid_plans"] == 2
    assert benchmark.extra_info["failures"] == 1
    assert benchmark.extra_info["timeouts"] == 0
    assert benchmark.extra_info["elapsed_solve_s"] == 2.5
    assert benchmark.extra_info["valid_plans_per_second"] == 0.8


@pytest.mark.parametrize(
    ("timeout", "diagnostic", "checked"),
    [(False, "first state", [0, 1, 2]), (True, "Timed out", [0, 2])],
)
def test_batch_checks_ordered_requests_after_a_failed_middle_result(
    timeout: bool, diagnostic: str, checked: list[int]
) -> None:
    robot, _ = freespace_problem()
    names = robot.get_joint_names("manipulator")
    start = dict(zip(names, map(float, JOINT_START), strict=True))
    goal_start = dict(zip(names, map(float, JOINT_END), strict=True))
    at_goal = PlanningResult(True, trajectory=[TrajectoryPoint(names, JOINT_END)])
    middle = PlanningResult(False, "Timed out") if timeout else at_goal
    seen: list[int] = []

    def check(index: int, result: PlanningResult) -> None:
        seen.append(index)
        assert_trajectory_valid(
            robot, result, GOAL if index != 1 else None, start=start if index == 1 else goal_start
        )

    def run(round_: PlanningRound) -> None:
        round_.solve_batch(
            lambda: [at_goal, middle, at_goal],
            [lambda result, index=index: check(index, result) for index in range(3)],
        )

    benchmark = _Benchmark()
    with pytest.raises(PlanningBenchmarkError, match=rf"round 1.*request 2.*{diagnostic}"):
        benchmark_plans(benchmark, run, rounds=1, warmup_rounds=0)
    assert seen == checked
    assert benchmark.extra_info["attempts"] == 3
    assert benchmark.extra_info["valid_plans"] == 2
    assert benchmark.extra_info["failures"] == int(not timeout)
    assert benchmark.extra_info["timeouts"] == int(timeout)


def test_standalone_batch_counts_all_rounds_including_failed_calls(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    result = PlanningResult(True, trajectory=[])
    seen: list[PlanningResult] = []
    events: Iterator[PlanningResult | TimeoutError] = iter([result, TimeoutError("late"), result])
    ticks = iter([0, 100, 100, 300, 300, 400])
    monkeypatch.setattr(planning_measurements, "perf_counter_ns", lambda: next(ticks))

    def batch() -> list[PlanningResult]:
        event = next(events)
        if isinstance(event, TimeoutError):
            raise event
        return [event, event]

    def run(round_: PlanningRound) -> None:
        round_.solve_batch(batch, [seen.append, seen.append])

    totals = planning_measurements.SolveTotals()
    for index in range(1, 4):
        totals.measure(f"batch, round {index}", run)
    assert seen == [result] * 4
    assert totals.attempts == 6 and totals.valid_plans == 4
    assert totals.elapsed_ns == 400
    assert totals.timeouts == 2 and totals.failures == 0
    assert totals.summary()["valid_plans_per_second"] == 10_000_000
    with pytest.raises(PlanningBenchmarkError, match="batch, round 2.*TimeoutError"):
        totals.require_valid()


def test_validation_releases_the_previous_plan_before_the_next_round() -> None:
    import weakref

    references: list[weakref.ReferenceType[PlanningResult]] = []

    def solve() -> PlanningResult:
        assert all(previous() is None for previous in references)
        result = PlanningResult(True, trajectory=[])
        references.append(weakref.ref(result))
        return result

    def run(round_: PlanningRound) -> None:
        round_.solve(solve, lambda plan: None)

    benchmark = _Benchmark()
    benchmark_plans(benchmark, run, rounds=2)
    assert benchmark.extra_info["attempts"] == 2
    assert benchmark.extra_info["plans_verified"]
    assert len(references) == 3
    assert all(previous() is None for previous in references)


def test_missing_joint_start_cannot_count_as_a_valid_solve(monkeypatch: pytest.MonkeyPatch) -> None:
    robot, _ = freespace_problem()
    names = robot.get_joint_names("manipulator")
    program = (
        MotionProgram("manipulator", "tool0", "base_link")
        .set_joint_names(names)
        .move_to(CartesianTarget(Pose.from_xyz(0.5, 0.0, 0.7)))
        .move_to(JointTarget(JOINT_END))
    )
    composer = TaskComposer.from_config()
    returned = PlanningResult(True, trajectory=[TrajectoryPoint(names, JOINT_END)])
    monkeypatch.setattr(composer, "plan", lambda *_args: returned)

    def run(round_: PlanningRound) -> None:
        with check_plans(composer, round_):
            composer.plan(robot, program)

    benchmark = _Benchmark()
    with pytest.raises(PlanningBenchmarkError, match="no independent named joint start"):
        benchmark_plans(benchmark, run, rounds=1, warmup_rounds=0)
    assert benchmark.extra_info["unchecked"] == ["solve 1: no independent named joint start"]
    assert benchmark.extra_info["attempts"] == benchmark.extra_info["failures"] == 1
    assert benchmark.extra_info["valid_plans"] == 0


def test_failed_warmup_is_diagnostic_and_does_not_change_measured_counts() -> None:
    valid = PlanningResult(True, trajectory=[])
    results = iter([PlanningResult(False, "Timed out"), valid, valid])

    def run(round_: PlanningRound) -> None:
        round_.solve(lambda: next(results), lambda plan: None)

    benchmark = _Benchmark()
    with pytest.raises(PlanningBenchmarkError, match="warm-up 1.*Timed out"):
        benchmark_plans(benchmark, run, rounds=2)
    assert benchmark.extra_info["attempts"] == benchmark.extra_info["valid_plans"] == 2
    assert benchmark.extra_info["timeouts"] == benchmark.extra_info["failures"] == 0
    assert not benchmark.extra_info["plans_verified"]


@pytest.mark.parametrize("case", ["glass", pytest.param("scaling", marks=pytest.mark.ompl)])
def test_direct_benchmark_checks_every_measured_plan(
    case: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    composer = TaskComposer.from_config(num_threads=2)
    plan = composer.plan
    good: PlanningResult | None = None
    calls = 0

    def solve(
        robot: Robot, program: MotionProgram, *, pipeline: str, profiles: ProfileDictionary
    ) -> PlanningResult:
        nonlocal calls, good
        if good is None:
            good = plan(robot, program, pipeline=pipeline, profiles=profiles)
            assert good.successful, good.message
        calls += 1
        if calls == 3:  # After warm-up and round 1, return only the correct endpoint.
            return PlanningResult(True, trajectory=[good.trajectory[-1]])
        return good

    monkeypatch.setattr(composer, "plan", solve)
    benchmark = _Benchmark()
    with pytest.raises(PlanningBenchmarkError, match=r"round 2.*first state"):
        if case == "glass":
            glass.test_glass_upright_plan(
                benchmark, composer, CollisionEvaluatorType.DISCRETE, DISCRETE_MANAGERS[0]
            )
        else:
            scaling.TestFirstSolutionScaling().test_optimize_false(benchmark, composer, 1)
    rounds = glass.PLAN_ROUNDS if case == "glass" else planning_measurements.DEFAULT_ROUNDS
    assert calls == rounds + 1
    assert benchmark.extra_info["attempts"] == rounds
    assert benchmark.extra_info["valid_plans"] == rounds - 1
    assert benchmark.extra_info["failures"] == 1
