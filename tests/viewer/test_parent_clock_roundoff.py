"""An adjacent elapsed second can represent the same parent/child boundary."""

from math import inf, nextafter

import numpy as np
import pytest

from tesseract_robotics.command_language import (
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionType,
    StateWaypoint,
    StateWaypointPoly,
)
from tesseract_robotics.viewer.errors import TrajectoryShapeError
from tesseract_robotics.viewer.trajectory import Trajectory


def _move(position_rad: float, time_s: float) -> MoveInstruction:
    point = StateWaypoint(["wrist"], [position_rad], [0.0], [0.0], time_s)
    return MoveInstruction(StateWaypointPoly(point), MoveInstructionType.FREESPACE)


def _nested(return_s: float, pose_rad: float, *, restart: bool = True) -> CompositeInstruction:
    parent = CompositeInstruction()
    parent.push_back(_move(0.0, 0.1))
    child = CompositeInstruction()
    child.push_back(_move(0.0, 0.0 if restart else 0.1))
    child.push_back(_move(0.5, 0.2 if restart else 0.1 + 0.2))
    parent.push_back(child)
    parent.push_back(_move(pose_rad, return_s))
    return parent


def test_repeated_parent_boundary_survives_one_rounding_step() -> None:
    end_s = 0.1 + 0.2
    assert end_s == nextafter(0.3, inf)
    program = _nested(0.3, 0.5)
    program.push_back(_move(1.0, 0.4))
    playback = Trajectory.from_composite(program)
    np.testing.assert_array_equal(playback.times_s, [0.1, 0.1, end_s, end_s, 0.4])
    np.testing.assert_array_equal(playback.positions[:, 0], [0.0, 0.0, 0.5, 0.5, 1.0])


@pytest.mark.parametrize("pose_rad", [0.5, 1.0])
def test_parent_forward_ulp_remains_distinct(pose_rad: float) -> None:
    end_s = 0.1 + 0.2
    later_s = nextafter(end_s, inf)
    result = Trajectory.from_composite(_nested(later_s, pose_rad))
    np.testing.assert_array_equal(result.times_s[-2:], [end_s, later_s])


@pytest.mark.parametrize(
    ("time_s", "pose_rad", "restart"),
    [(nextafter(0.3, 0.0), 0.5, True), (0.3, 1.0, True), (0.3, 0.5, False)],
    ids=["two-steps-early", "changed-pose", "no-restart"],
)
def test_invalid_parent_return(time_s: float, pose_rad: float, restart: bool) -> None:
    with pytest.raises(TrajectoryShapeError, match=r"move 3.*decreases"):
        Trajectory.from_composite(_nested(time_s, pose_rad, restart=restart))


def test_one_clock_still_rejects_an_adjacent_reversal() -> None:
    program = CompositeInstruction()
    program.push_back(_move(0.5, 0.1 + 0.2))
    program.push_back(_move(0.5, 0.3))
    with pytest.raises(TrajectoryShapeError, match=r"move 1 time decreases"):
        Trajectory.from_composite(program)


def test_parent_can_repeat_its_unchanged_boundary() -> None:
    program = _nested(0.3, 0.5)
    program.push_back(_move(0.5, 0.3))
    result = Trajectory.from_composite(program)
    np.testing.assert_array_equal(result.times_s[-3:], [0.1 + 0.2] * 3)
