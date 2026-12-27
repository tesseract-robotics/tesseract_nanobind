"""Regression coverage for composite playback clocks and zero-time motion."""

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


def _move(q: float, time_s: float) -> MoveInstruction:
    waypoint = StateWaypoint(["j"], [q], [0.0], [0.0], time_s)
    return MoveInstruction(StateWaypointPoly(waypoint), MoveInstructionType.FREESPACE)


def _program(*rows: tuple[float, float]) -> CompositeInstruction:
    program = CompositeInstruction()
    for q, time_s in rows:
        program.push_back(_move(q, time_s))
    return program


def test_restarted_child_cannot_hide_a_pose_excursion() -> None:
    program = _program((0.0, 0.0), (0.2, 1.0))
    program.push_back(_program((0.2, 0.0), (0.5, 0.0), (0.2, 0.0)))

    with pytest.raises(TrajectoryShapeError, match=r"move 3.*pose.*1\.0 s"):
        Trajectory.from_composite(program)


@pytest.mark.parametrize("untimed_step_s", [None, 0.25], ids=["no-step", "explicit-step"])
def test_moving_states_with_zero_times_and_derivatives_raise(untimed_step_s: float | None) -> None:
    program = _program((0.2, 0.0), (0.5, 0.0))

    with pytest.raises(TrajectoryShapeError, match=r"move 1.*pose.*0\.0 s"):
        Trajectory.from_composite(program, untimed_step_s=untimed_step_s)


def test_same_pose_at_restarted_boundary_and_during_dwell() -> None:
    program = _program((0.0, 0.0), (0.2, 1.0))
    program.push_back(_program((0.2, 0.0), (0.2, 0.5)))

    trajectory = Trajectory.from_composite(program)
    np.testing.assert_array_equal(trajectory.times_s, [0.0, 1.0, 1.0, 1.5])
    np.testing.assert_array_equal(trajectory.positions[:, 0], [0.0, 0.2, 0.2, 0.2])
    np.testing.assert_array_equal(trajectory.sample(1.25), [0.2])


def test_single_state_at_zero_time_can_be_sampled() -> None:
    trajectory = Trajectory.from_composite(_program((0.2, 0.0)))
    assert trajectory.duration_s == 0.0
    np.testing.assert_array_equal(trajectory.sample(0.0), [0.2])


def test_parent_clock_resumes_after_a_restarted_child() -> None:
    program = _program((0.0, 0.0), (0.2, 1.0))
    program.push_back(_program((0.2, 0.0), (0.5, 1.0)))
    program.push_back(_move(0.3, 3.0))

    trajectory = Trajectory.from_composite(program)
    np.testing.assert_array_equal(trajectory.times_s, [0.0, 1.0, 1.0, 2.0, 3.0])
    np.testing.assert_array_equal(trajectory.positions[:, 0], [0.0, 0.2, 0.2, 0.5, 0.3])
    np.testing.assert_array_equal(trajectory.sample(2.0), [0.5])


def test_nested_restarts_restore_each_enclosing_clock() -> None:
    program = _program((0.0, 0.0), (0.2, 1.0))
    child = _program((0.2, 0.0), (0.4, 1.0))
    child.push_back(_program((0.4, 0.0), (0.7, 0.5)))
    child.push_back(_move(0.3, 2.0))
    program.push_back(child)
    program.push_back(_move(0.1, 4.0))

    trajectory = Trajectory.from_composite(program)
    np.testing.assert_array_equal(trajectory.times_s, [0.0, 1.0, 1.0, 2.0, 2.0, 2.5, 3.0, 4.0])
    np.testing.assert_array_equal(
        trajectory.positions[:, 0], [0.0, 0.2, 0.2, 0.4, 0.4, 0.7, 0.3, 0.1]
    )
    np.testing.assert_array_equal(trajectory.sample(2.5), [0.7])


@pytest.mark.parametrize(
    ("child_end_s", "parent_return_s", "message"),
    [
        (0.25, 0.5, r"move 4 time decreases from 1\.0 s to 0\.5 s"),
        (1.0, 1.5, r"move 4 elapsed time decreases from 2\.0 s to 1\.5 s"),
    ],
    ids=["before-parent-clock", "before-child-elapsed-end"],
)
def test_parent_return_cannot_go_back_in_time(
    child_end_s: float, parent_return_s: float, message: str
) -> None:
    program = _program((0.0, 0.0), (0.2, 1.0))
    program.push_back(_program((0.2, 0.0), (0.5, child_end_s)))
    program.push_back(_move(0.3, parent_return_s))

    with pytest.raises(TrajectoryShapeError, match=message):
        Trajectory.from_composite(program)
