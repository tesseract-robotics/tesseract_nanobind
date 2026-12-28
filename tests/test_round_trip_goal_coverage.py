"""Round-trip planning benchmarks must check the work between the matching endpoints."""

from functools import partial

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import (
    CartesianTarget,
    MotionProgram,
    PlanningResult,
    Robot,
    StateTarget,
    TaskComposer,
)
from tesseract_robotics.planning.composer import TrajectoryPoint

from .benchmarks.planning_cases import EXAMPLES
from .benchmarks.planning_measurements import PlanningBenchmarkError, PlanningRound, SolveTotals
from .benchmarks.planning_requests import check_plans
from .planning_validity import JOINT_GOAL_TOL_RAD


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    return TaskComposer.from_config(num_threads=2)


@pytest.mark.parametrize("example", ["chain_example", "raster_example"])
def test_round_trip_rejects_stationary_result(
    composer: TaskComposer, example: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    def stationary(robot: Robot, *_args: object) -> PlanningResult:
        names = robot.get_joint_names("manipulator")
        home = robot.env.getCurrentJointValues(names)
        return PlanningResult(True, trajectory=[TrajectoryPoint(names, home)])

    monkeypatch.setattr(composer, "plan", stationary)
    case = next(case for case in EXAMPLES if str(case) == example)
    totals = SolveTotals()
    totals.measure(example, partial(case.run_checked, composer))
    with pytest.raises(PlanningBenchmarkError, match=r"intermediate goal at move 2"):
        totals.require_valid()
    assert (totals.attempts, totals.valid_plans, totals.failures) == (1, 0, 1)


def test_round_trip_cartesian_goals_match_an_ordered_subsequence(
    composer: TaskComposer, monkeypatch: pytest.MonkeyPatch
) -> None:
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    group = "manipulator"
    names = robot.get_joint_names(group)

    def state(angle: float) -> NDArray[np.float64]:
        positions = np.zeros(len(names))
        positions[0] = angle
        return positions

    program = MotionProgram(group, "tool0", "base_link").move_to(StateTarget(state(0)))
    for angle in (-0.2, -0.4):
        program.linear_to(CartesianTarget(robot.fk(group, state(angle), "tool0")))
    program.move_to(StateTarget(state(0)))

    def measure(*angles: float) -> SolveTotals:
        result = PlanningResult(
            True, trajectory=[TrajectoryPoint(names, state(angle)) for angle in angles]
        )
        monkeypatch.setattr(composer, "plan", lambda *_args: result)

        def run(round_: PlanningRound) -> None:
            with check_plans(composer, round_):
                composer.plan(robot, program)

        totals = SolveTotals()
        totals.measure("round trip", run)
        return totals

    valid = measure(0, -0.1, -0.2, -0.3, -0.4, -0.1, 0)
    valid.require_valid()
    assert valid.valid_plans == 1

    reversed_goals = measure(0, -0.4, -0.2, 0)
    with pytest.raises(PlanningBenchmarkError, match=r"intermediate goal at move 3"):
        reversed_goals.require_valid()

    outside_tolerance = measure(0, -0.19, -0.4, 0)
    with pytest.raises(PlanningBenchmarkError, match=r"intermediate goal at move 2"):
        outside_tolerance.require_valid()


@pytest.mark.parametrize("final", [0.0, -0.1], ids=["round-trip", "different-endpoint"])
def test_joint_excursion_requires_the_intermediate_move(
    composer: TaskComposer, monkeypatch: pytest.MonkeyPatch, final: float
) -> None:
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    group = "manipulator"
    names = robot.get_joint_names(group)

    def joints(angle: float) -> NDArray[np.float64]:
        values = np.zeros(len(names))
        values[0] = angle
        return values

    peak = -0.4
    program = MotionProgram(group, "tool0", "base_link")
    for angle in (0.0, peak, final):
        program.move_to(StateTarget(joints(angle)))

    def run(round_: PlanningRound) -> None:
        with check_plans(composer, round_):
            composer.plan(robot, program)

    def measure(*angles: float) -> SolveTotals:
        result = PlanningResult(
            True, trajectory=[TrajectoryPoint(names, joints(angle)) for angle in angles]
        )
        monkeypatch.setattr(composer, "plan", lambda *_args: result)
        totals = SolveTotals()
        totals.measure("excursion", run)
        return totals

    measure(0, peak + JOINT_GOAL_TOL_RAD / 2, final).require_valid()
    for invalid in (measure(0, final), measure(0, peak + 2 * JOINT_GOAL_TOL_RAD, final)):
        with pytest.raises(PlanningBenchmarkError, match=r"intermediate goal at move 2"):
            invalid.require_valid()
        assert invalid.valid_plans == 0
        assert not invalid.summary()["plans_verified"]
