"""The fixed ABB planning report must account for every scalar and batch request."""

import csv
from collections.abc import Callable
from io import StringIO

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics.planning import PlanningResult, Robot, TaskComposer
from tesseract_robotics.planning.composer import TrajectoryPoint

from .benchmarks import plan_each_cases, plan_each_rows, planning_measurements
from .benchmarks import test_planning_benchmarks as cases
from .benchmarks.plan_each_cases import CLEAR, make_scene, validate_path
from .benchmarks.planning_measurements import (
    DEFAULT_ROUNDS,
    NANOSECONDS_PER_SECOND,
    PlanningBenchmarkError,
)
from .planning_validity import TrajectoryInvalidError
from .test_planning_measurements import _Benchmark as _PedanticBenchmark

REQUESTS = 3  # Keep a good slot on either side of the corrupted one.
DETOUR_RAD = 0.1


class _Benchmark(_PedanticBenchmark):
    """The old callable interface returns one extra untimed result."""

    def __call__(self, target: Callable[[], list[PlanningResult]]) -> list[PlanningResult]:
        for _ in range(DEFAULT_ROUNDS):
            target()
        return target()


@pytest.fixture(scope="module")
def robot() -> Robot:
    return make_scene()


def _result(robot: Robot, *positions: NDArray[np.float64]) -> PlanningResult:
    names = robot.get_joint_names("manipulator")
    return PlanningResult(
        True, trajectory=[TrajectoryPoint(names, row.copy()) for row in positions]
    )


def test_ordered_batch_paths_use_the_requested_start(robot: Robot) -> None:
    start, goal = CLEAR[1]
    elbow = start.positions.copy()
    elbow[2] += DETOUR_RAD
    wrong = start.positions.copy()
    wrong[0] += DETOUR_RAD
    validate_path(robot, _result(robot, start.positions, elbow, goal.positions), (start, goal))
    validate_path(robot, _result(robot, goal.positions), (goal, goal))
    for states in (
        (wrong, elbow, goal.positions),
        (elbow, goal.positions),
        (goal.positions, goal.positions),
    ):
        with pytest.raises(
            TrajectoryInvalidError, match=r"first state.*joint_[13].*rad.*tolerance .*rad"
        ):
            validate_path(robot, _result(robot, *states), (start, goal))


@pytest.fixture(params=[False, True], ids=["plan", "plan_each"])
def batched(request: pytest.FixtureRequest) -> bool:
    return bool(request.param)


def _inject(monkeypatch: pytest.MonkeyPatch, robot: Robot, fault: str) -> list[int]:
    """Break request two only on the third call, after warm-up and a valid call."""
    clock = 0
    seen: list[int] = []
    calls = 0

    def solve(*_args: object) -> PlanningResult:
        nonlocal clock, calls
        clock += NANOSECONDS_PER_SECOND
        call, index = divmod(calls, REQUESTS)
        calls += 1
        seen.append(index)
        start, goal = CLEAR[index]
        if (call, index) == (2, 1):
            if fault == "timeout":
                return PlanningResult(False, "Timed out")
            if fault == "exception":
                raise TimeoutError("late response")
            return _result(robot, goal.positions)
        return _result(robot, start.positions, goal.positions)

    def batch(*_args: object) -> list[PlanningResult]:
        return [solve() for _ in range(REQUESTS)]

    validate = plan_each_cases.validate_path

    def check(scene: Robot, result: PlanningResult, request: plan_each_cases.Request) -> None:
        nonlocal clock
        clock += 2 * NANOSECONDS_PER_SECOND  # Exclude validation from both clocks.
        validate(scene, result, request)

    monkeypatch.setattr(planning_measurements, "perf_counter_ns", lambda: clock)
    monkeypatch.setattr(TaskComposer, "plan", solve)
    monkeypatch.setattr(TaskComposer, "plan_each", batch)
    monkeypatch.setattr(plan_each_cases, "validate_path", check)
    return seen


@pytest.mark.parametrize("fault", ["wrong start", "timeout"])
def test_failed_middle_request_is_in_the_report(
    robot: Robot,
    batched: bool,
    monkeypatch: pytest.MonkeyPatch,
    fault: str,
) -> None:
    seen = _inject(monkeypatch, robot, fault)
    output = StringIO()
    reason = "Timed out" if fault == "timeout" else "first state"
    with pytest.raises(PlanningBenchmarkError, match=f"repeated.*round 2.*request 2.*{reason}"):
        plan_each_rows.write_rows("TrajOptPipeline", REQUESTS, batched, output, lambda: 10.0)
    rows = csv.DictReader(output.getvalue().splitlines(), fieldnames=plan_each_rows.COLUMNS)
    first, repeated = rows
    assert (first["phase"], first["valid"]) == ("first", str(REQUESTS))
    assert repeated["phase"] == "repeated"
    attempts = REQUESTS * plan_each_rows.REPEATS
    assert int(repeated["attempted"]) == attempts
    assert int(repeated["valid"]) == attempts - 1
    assert int(repeated["failures"]) == int(fault != "timeout")
    assert int(repeated["timeouts"]) == int(fault == "timeout")
    assert float(repeated["elapsed_solve_s"]) == attempts
    assert repeated["valid_per_s"] == f"{(attempts - 1) / attempts:.2f}"
    assert seen == list(range(REQUESTS)) * (plan_each_rows.REPEATS + 1)


def test_failed_middle_request_is_in_the_benchmark(
    robot: Robot, batched: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    seen = _inject(monkeypatch, robot, "wrong start")
    benchmark = _Benchmark()
    with pytest.raises(PlanningBenchmarkError, match=r"round 2.*request 2.*first state"):
        cases.test_independent_plans(benchmark, "TrajOptPipeline", REQUESTS, batched)
    assert seen == list(range(REQUESTS)) * (DEFAULT_ROUNDS + 1)
    assert benchmark.durations == [float(REQUESTS)] * DEFAULT_ROUNDS
    assert benchmark.extra_info["valid_plans"] == DEFAULT_ROUNDS * REQUESTS - 1
    assert benchmark.extra_info["failures"] == 1
    assert not benchmark.extra_info["plans_verified"]


def test_scalar_transport_error_does_not_invent_failed_siblings(
    robot: Robot, monkeypatch: pytest.MonkeyPatch
) -> None:
    seen = _inject(monkeypatch, robot, "exception")
    benchmark = _Benchmark()
    with pytest.raises(PlanningBenchmarkError, match=r"round 2.*TimeoutError"):
        cases.test_independent_plans(benchmark, "TrajOptPipeline", REQUESTS, False)
    assert seen == list(range(REQUESTS)) * (DEFAULT_ROUNDS + 1)
    assert benchmark.extra_info["attempts"] == DEFAULT_ROUNDS * REQUESTS
    assert benchmark.extra_info["valid_plans"] == DEFAULT_ROUNDS * REQUESTS - 1
    assert benchmark.extra_info["timeouts"] == 1
