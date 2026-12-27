"""Request endpoints are independent of the planner's returned path."""

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.examples.online_planning_scene import START_JOINTS
from tesseract_robotics.planning import Robot
from tesseract_robotics.planning.composer import PlanningResult, TrajectoryPoint

from .benchmarks.freespace_problems import GOAL, JOINT_END, JOINT_START, freespace_problem
from .planning_validity import JointGoal, TrajectoryInvalidError, assert_trajectory_valid

RETRACTED_SHOULDER_RAD = -0.7
WRONG_START_OFFSET_RAD = 0.1
RAIL_SHIFT_M = 0.001  # The observed 1 mm inset at the lower rail limit.


@pytest.fixture(params=[1, 5])
def robot(request: pytest.FixtureRequest) -> Robot:
    return freespace_problem(request.param)[0]


def _result(robot: Robot, *positions: NDArray[np.float64]) -> PlanningResult:
    names = robot.get_joint_names("manipulator")
    return PlanningResult(
        successful=True, trajectory=[TrajectoryPoint(names, point) for point in positions]
    )


def _detour() -> tuple[NDArray[np.float64], ...]:
    retracted_start, retracted_end = JOINT_START.copy(), JOINT_END.copy()
    retracted_start[1] = retracted_end[1] = RETRACTED_SHOULDER_RAD
    return JOINT_START, retracted_start, retracted_end, JOINT_END


def _named(robot: Robot, positions: NDArray[np.float64]) -> dict[str, float]:
    names = robot.get_joint_names("manipulator")
    return dict(zip(reversed(names), map(float, reversed(positions)), strict=True))


@pytest.mark.parametrize("mutation", ["wrong first point", "missing prefix", "goal only"])
def test_wrong_request_start_is_rejected(robot: Robot, mutation: str) -> None:
    detour = _detour()
    wrong = JOINT_START.copy()
    wrong[0] += WRONG_START_OFFSET_RAD
    positions, error_joint, error = {
        "wrong first point": ((wrong, *detour[1:]), 0, "1.00e-01"),
        "missing prefix": (detour[1:], 1, "9.76e-01"),
        "goal only": ((JOINT_END, JOINT_END), 0, "8.00e-01"),
    }[mutation]
    names = robot.get_joint_names("manipulator")
    start = _named(robot, JOINT_START)
    # A post-solve scene at the returned first point must not hide a missing prefix.
    robot.set_joints(positions[0], joint_names=names)
    with pytest.raises(
        TrajectoryInvalidError,
        match=rf"first state.*{names[error_joint]}.*{error} rad.*tolerance .* rad",
    ):
        assert_trajectory_valid(robot, _result(robot, *positions), GOAL, start=start)


def test_request_start_retains_valid_detour_and_stationary_request(robot: Robot) -> None:
    assert_trajectory_valid(
        robot, _result(robot, *_detour()), GOAL, start=_named(robot, JOINT_START)
    )
    assert_trajectory_valid(robot, _result(robot, JOINT_END), GOAL, start=_named(robot, JOINT_END))


def test_request_start_retains_collision_and_goal_checks(robot: Robot) -> None:
    start = _named(robot, JOINT_START)
    with pytest.raises(TrajectoryInvalidError, match="cast reported contact"):
        assert_trajectory_valid(robot, _result(robot, JOINT_START, JOINT_END), GOAL, start=start)
    colliding = (JOINT_START + JOINT_END) / 2
    with pytest.raises(TrajectoryInvalidError, match="cast reported contact"):
        assert_trajectory_valid(robot, _result(robot, colliding), start=_named(robot, colliding))
    with pytest.raises(TrajectoryInvalidError, match="last state misses"):
        assert_trajectory_valid(
            robot,
            _result(robot, JOINT_START, JOINT_START),
            JointGoal.build(JOINT_END),
            start=start,
        )


def test_shifted_rail_start_reports_metres() -> None:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("online_planning_example", locator)
    requested = np.asarray(START_JOINTS)
    shifted = requested.copy()
    shifted[0] += RAIL_SHIFT_M
    with pytest.raises(
        TrajectoryInvalidError, match=r"gantry_axis_1 by 1.00e-03 m .*tolerance 1e-04 m"
    ):
        assert_trajectory_valid(robot, _result(robot, shifted), start=_named(robot, requested))


def test_incomplete_or_nonfinite_start_cannot_satisfy_a_stationary_request(robot: Robot) -> None:
    start = _named(robot, JOINT_END)
    result = _result(robot, JOINT_END)
    axis = next(iter(start))
    del start[axis]
    with pytest.raises(TrajectoryInvalidError, match=f"missing joints.*{axis}"):
        assert_trajectory_valid(robot, result, GOAL, start=start)
    start[axis] = float("nan")
    with pytest.raises(TrajectoryInvalidError, match=f"non-finite.*{axis}"):
        assert_trajectory_valid(robot, result, GOAL, start=start)
