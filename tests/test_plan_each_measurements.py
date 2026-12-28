"""The fixed ABB planning report must account for every scalar and batch request."""

import csv
from collections import deque
from collections.abc import Callable, Iterable
from io import StringIO

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics.planning import PlanningResult, Robot, TaskComposer
from tesseract_robotics.planning.composer import TrajectoryPoint

from .benchmarks import plan_each_cases, plan_each_rows, planning_measurements
from .benchmarks.plan_each_cases import (
    CLEAR,
    benchmark_independent_plans,
    make_scene,
    validate_path,
)
from .benchmarks.planning_measurements import (
    DEFAULT_ROUNDS,
    NANOSECONDS_PER_SECOND,
    PlanningBenchmarkError,
)
from .planning_validity import TrajectoryInvalidError
from .test_planning_measurements import _Benchmark as _PedanticBenchmark

REQUESTS = 3  # Keep a good slot on either side of the corrupted one.
DETOUR_RAD = 0.1
COLLECTION_SECONDS = 4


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

    def collect[Result](results: Iterable[Result]) -> deque[Result]:
        nonlocal clock
        collected = deque(results)
        clock += COLLECTION_SECONDS * NANOSECONDS_PER_SECOND
        return collected

    validate = plan_each_cases.validate_path

    def check(scene: Robot, result: PlanningResult, request: plan_each_cases.Request) -> None:
        nonlocal clock
        clock += 2 * NANOSECONDS_PER_SECOND  # Exclude validation from both clocks.
        validate(scene, result, request)

    monkeypatch.setattr(planning_measurements, "perf_counter_ns", lambda: clock)
    monkeypatch.setattr(planning_measurements, "deque", collect)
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
    wall_s = REQUESTS + COLLECTION_SECONDS
    assert float(first["mean_wall_s"]) == float(repeated["mean_wall_s"]) == wall_s
    assert float(repeated["elapsed_wall_s"]) == wall_s * plan_each_rows.REPEATS
    assert float(repeated["elapsed_solve_s"]) == attempts
    assert repeated["valid_per_s"] == f"{(attempts - 1) / (wall_s * plan_each_rows.REPEATS):.2f}"
    assert seen == list(range(REQUESTS)) * (plan_each_rows.REPEATS + 1)


def test_failed_middle_request_is_in_the_benchmark(
    robot: Robot, batched: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    seen = _inject(monkeypatch, robot, "wrong start")
    benchmark = _Benchmark()
    with pytest.raises(PlanningBenchmarkError, match=r"round 2.*request 2.*first state"):
        benchmark_independent_plans(benchmark, "TrajOptPipeline", REQUESTS, batched)
    assert seen == list(range(REQUESTS)) * (DEFAULT_ROUNDS + 1)
    wall_s = REQUESTS + COLLECTION_SECONDS
    assert benchmark.durations == [float(wall_s)] * DEFAULT_ROUNDS
    valid = DEFAULT_ROUNDS * REQUESTS - 1
    assert benchmark.extra_info["valid_plans"] == valid
    assert benchmark.extra_info["elapsed_solve_s"] == DEFAULT_ROUNDS * REQUESTS
    assert benchmark.extra_info["elapsed_wall_s"] == DEFAULT_ROUNDS * wall_s
    assert benchmark.extra_info["requests"] == DEFAULT_ROUNDS * REQUESTS
    assert benchmark.extra_info["requests_per_call"] == REQUESTS
    assert benchmark.extra_info["valid_plans_per_second"] == valid / (wall_s * DEFAULT_ROUNDS)
    assert benchmark.extra_info["failures"] == 1
    assert not benchmark.extra_info["plans_verified"]


def test_scalar_transport_error_does_not_invent_failed_siblings(
    robot: Robot, monkeypatch: pytest.MonkeyPatch
) -> None:
    seen = _inject(monkeypatch, robot, "exception")
    benchmark = _Benchmark()
    with pytest.raises(PlanningBenchmarkError, match=r"round 2.*TimeoutError"):
        benchmark_independent_plans(benchmark, "TrajOptPipeline", REQUESTS, False)
    assert seen == list(range(REQUESTS)) * (DEFAULT_ROUNDS + 1)
    assert benchmark.extra_info["attempts"] == DEFAULT_ROUNDS * REQUESTS
    assert benchmark.extra_info["valid_plans"] == DEFAULT_ROUNDS * REQUESTS - 1
    assert benchmark.extra_info["timeouts"] == 1


def test_batch_timeout_preserves_both_csv_phases_without_inventing_slot_outcomes(
    robot: Robot, monkeypatch: pytest.MonkeyPatch
) -> None:
    calls = 0

    def batch(*_args: object) -> list[PlanningResult]:
        nonlocal calls
        calls += 1
        # Abort the cold call and the second measured repeat, each before any return.
        if calls in (1, 3):
            raise TimeoutError("request 2")
        return [_result(robot, start.positions, goal.positions) for start, goal in CLEAR[:REQUESTS]]

    monkeypatch.setattr(
        planning_measurements, "perf_counter_ns", lambda: calls * NANOSECONDS_PER_SECOND
    )
    monkeypatch.setattr(TaskComposer, "plan_each", batch)
    output = StringIO()
    with pytest.raises(PlanningBenchmarkError, match="first, round 1.*TimeoutError") as caught:
        plan_each_rows.write_rows("TrajOptPipeline", REQUESTS, True, output, lambda: 10.0)
    assert "repeated, round 2" in str(caught.value)
    first, repeated = csv.DictReader(
        output.getvalue().splitlines(), fieldnames=plan_each_rows.COLUMNS
    )
    for row in (first, repeated):
        assert int(row["batch_exceptions"]) == int(row["batch_timeouts"]) == 1
        assert int(row["unobserved_batch_slots"]) == REQUESTS
        assert int(row["failures"]) == int(row["timeouts"]) == 0
        assert float(row["mean_wall_s"]) == 1.0
    assert int(first["requested"]) == REQUESTS
    assert int(first["valid"]) == int(first["attempted"]) == 0
    assert first["success_fraction"] == ""
    observed = REQUESTS * (plan_each_rows.REPEATS - 1)
    assert int(repeated["requested"]) == REQUESTS * plan_each_rows.REPEATS
    assert int(repeated["attempted"]) == int(repeated["valid"]) == observed
    assert float(repeated["success_fraction"]) == 1.0
    assert repeated["valid_per_s"] == f"{observed / plan_each_rows.REPEATS:.2f}"
