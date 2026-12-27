"""A successful graph may miss a hard goal without invalidating its neighbours."""

import numpy as np
import pytest

from tesseract_robotics.planning import JointTarget, MotionProgram, Robot, TaskComposer

from .test_plan_each_motion import GROUP, WAIST
from .test_plan_each_motion import composer as composer
from .test_plan_each_motion import robot as robot

# Exceeds the ABB waist travel by more than half a radian. Both endpoints remain reachable.
UNREACHABLE_RAD = 3.8


def _round_trip(robot: Robot, angle_rad: float) -> MotionProgram:
    names = robot.get_joint_names(GROUP)
    home = np.zeros(len(names))
    turn = home.copy()
    turn[names.index("joint_1")] = angle_rad
    return (
        MotionProgram(GROUP, "tool0", "base_link")
        .set_joint_names(names)
        .add_targets([JointTarget(home), JointTarget(turn), JointTarget(home)])
    )


@pytest.mark.parametrize("as_native", [True, False])
def test_validate_each_original_middle_goal(
    robot: Robot, composer: TaskComposer, as_native: bool
) -> None:
    left = _round_trip(robot, WAIST)
    right = _round_trip(robot, -WAIST)
    impossible = _round_trip(robot, UNREACHABLE_RAD)
    middle = impossible.to_composite_instruction() if as_native else impossible
    first, missed, last = composer.plan_each(robot, [left, middle, right])
    assert first and first.successful, first.message
    assert last and last.successful, last.message
    assert not missed and not missed.successful
    assert not missed.trajectory and missed.raw_results is None and missed.data_storage is None
    assert "move 2" in missed.message and "joint_1" in missed.message
    assert "requested 3.8" in missed.message and "rad" in missed.message
    assert any(info.name == "TrajOptMotionPlannerTask" for info in missed.task_infos)
    robot.check_goals(left, first)
    robot.check_goals(right, last)
    assert max(p.as_dict()["joint_1"] for p in first) == pytest.approx(WAIST)
    assert min(p.as_dict()["joint_1"] for p in last) == pytest.approx(-WAIST)
