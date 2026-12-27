"""Headless coverage of the planned composite playback clock (#600)."""

from __future__ import annotations

import numpy as np
import pytest

from tesseract_robotics.command_language import (
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionType,
    StateWaypoint,
    StateWaypointPoly,
    WaitInstruction,
    toJointTrajectory,
)
from tesseract_robotics.viewer.errors import TrajectoryShapeError, UntimedTrajectoryError
from tesseract_robotics.viewer.trajectory import Trajectory

JOINTS = ("wrist", "base")
POSITIONS_RAD = (
    ((0.0, 0.1), (0.2, 0.3), (0.4, -0.1)),
    ((0.4, -0.1), (0.1, -0.4), (-0.2, -0.2)),
    ((-0.2, -0.2), (0.0, 0.4), (0.6, 0.2)),
)
LOCAL_TIMES_S = ((0.0, 0.12, 0.37), (0.0, 0.18, 0.29), (0.0, 0.17, 0.60))
ELAPSED_TIMES_S = ((0.0, 0.12, 0.37), (0.37, 0.55, 0.66), (0.66, 0.83, 1.26))
FREESPACE = MoveInstructionType.FREESPACE
LINEAR = MoveInstructionType.LINEAR
MOVE_TYPES = ((FREESPACE, LINEAR, LINEAR), (FREESPACE, FREESPACE, LINEAR), (LINEAR,) * 3)
TIME_ATOL_S = 1e-12
POSITION_ATOL_RAD = 1e-12


def _append(
    program: CompositeInstruction,
    state: StateWaypoint,
    move_type: MoveInstructionType = FREESPACE,
) -> None:
    program.push_back(MoveInstruction(StateWaypointPoly(state), move_type))


def _program(
    clock_s: tuple[tuple[float, ...], ...], *, reverse_middle: bool = False
) -> CompositeInstruction:
    program = CompositeInstruction()
    for index, (positions, times_s, move_types) in enumerate(
        zip(POSITIONS_RAD, clock_s, MOVE_TYPES, strict=True)
    ):
        child = CompositeInstruction()
        child.push_back(WaitInstruction(0.1))
        reverse = reverse_middle and index == 1
        names = JOINTS[::-1] if reverse else JOINTS
        for q, time_s, move_type in zip(positions, times_s, move_types, strict=True):
            position = q[::-1] if reverse else q
            state = StateWaypoint(list(names), list(position), [0.0, 0.0], [0.0, 0.0], time_s)
            _append(child, state, move_type)
        program.push_back(child)
    return program


@pytest.mark.parametrize("clock_s", [LOCAL_TIMES_S, ELAPSED_TIMES_S], ids=["local", "global"])
def test_composite_clock_preserves_named_motion(clock_s: tuple[tuple[float, ...], ...]) -> None:
    program = _program(clock_s)
    original = Trajectory.from_composite(program)
    permuted = Trajectory.from_composite(_program(clock_s, reverse_middle=True))
    expected_times_s = np.array(ELAPSED_TIMES_S).ravel()
    native_times_s = [state.time for state in toJointTrajectory(program)]

    np.testing.assert_allclose(native_times_s, expected_times_s, rtol=0.0, atol=TIME_ATOL_S)
    for trajectory in (original, permuted):
        assert trajectory.joint_names == JOINTS
        np.testing.assert_array_equal(trajectory.positions, np.reshape(POSITIONS_RAD, (9, 2)))
        assert trajectory.move_types == tuple(move for segment in MOVE_TYPES for move in segment)
        np.testing.assert_allclose(trajectory.times_s, expected_times_s, rtol=0.0, atol=TIME_ATOL_S)
        for previous, following in ((2, 3), (5, 6)):
            assert trajectory.times_s[previous] == trajectory.times_s[following]
        assert trajectory.duration_s == pytest.approx(1.26, rel=0.0, abs=TIME_ATOL_S)

    for time_s, expected_rad in (
        (0.06, (0.1, 0.2)),
        (0.245, (0.3, 0.1)),
        (0.46, (0.25, -0.25)),
        (0.605, (-0.05, -0.3)),
        (0.745, (-0.1, 0.1)),
        (1.045, (0.3, 0.3)),
    ):
        sample = original.sample(time_s)
        np.testing.assert_allclose(sample, expected_rad, rtol=0.0, atol=POSITION_ATOL_RAD)
        np.testing.assert_allclose(
            permuted.sample(time_s), sample, rtol=0.0, atol=POSITION_ATOL_RAD
        )


def test_raw_times_do_not_restart() -> None:
    with pytest.raises(TrajectoryShapeError, match="waypoint times decrease"):
        Trajectory.build(JOINTS, np.reshape(POSITIONS_RAD, (9, 2)), np.ravel(LOCAL_TIMES_S))


@pytest.mark.parametrize("bad_time_s", [-0.1, float("inf"), float("-inf"), float("nan")])
def test_invalid_time_identifies_the_move(bad_time_s: float) -> None:
    program = CompositeInstruction()
    _append(program, StateWaypoint(list(JOINTS), [0.0, 0.1]))
    child = CompositeInstruction()
    bad = StateWaypoint(list(JOINTS), [0.0, 0.1])
    bad.setTime(bad_time_s)
    _append(child, bad)
    program.push_back(child)
    with pytest.raises(TrajectoryShapeError, match=r"move 1.*time"):
        Trajectory.from_composite(program, untimed_step_s=0.5)


@pytest.mark.parametrize("at_child_start", [False, True], ids=["inside-child", "nonzero-restart"])
def test_decrease_must_start_a_child_at_zero(at_child_start: bool) -> None:
    program = CompositeInstruction()
    child = CompositeInstruction()
    end = StateWaypoint(list(JOINTS), [0.0, 0.1])
    end.setTime(0.37)
    _append(program if at_child_start else child, end)
    restart = StateWaypoint(list(JOINTS), [0.0, 0.1])
    restart.setTime(0.12 if at_child_start else 0.0)
    _append(child, restart)
    program.push_back(child)
    with pytest.raises(TrajectoryShapeError, match=r"move 1.*time"):
        Trajectory.from_composite(program, untimed_step_s=0.5)


def test_clock_restart_requires_the_same_physical_pose() -> None:
    program = CompositeInstruction()
    end = StateWaypoint(list(JOINTS), [0.2, 0.3])
    end.setTime(0.37)
    _append(program, end)
    child = CompositeInstruction()
    _append(child, StateWaypoint(list(JOINTS[::-1]), [0.3, 0.4]))
    program.push_back(child)
    with pytest.raises(TrajectoryShapeError, match=r"move 1.*boundary pose"):
        Trajectory.from_composite(program, untimed_step_s=0.5)


@pytest.mark.parametrize(
    "names, positions_rad, message",
    [
        (["wrist", "wrist"], [0.2, 0.3], "occurs more than once"),
        (["wrist", "slide"], [0.2, 0.3], "Unexpected joints"),
        (["wrist"], [0.2, 0.3], "Missing joints"),
        (["wrist", "base"], [0.2, 0.3, 0.4], "one value per joint"),
    ],
)
def test_invalid_named_state_is_reported_at_the_boundary(
    names: list[str], positions_rad: list[float], message: str
) -> None:
    program = CompositeInstruction()
    end = StateWaypoint(list(JOINTS), [0.2, 0.3])
    end.setTime(0.37)
    _append(program, end)
    child = CompositeInstruction()
    state = StateWaypoint(list(JOINTS), [0.2, 0.3])
    state.setJointIds(names)
    state.setPosition(positions_rad)
    _append(child, state)
    program.push_back(child)
    with pytest.raises(TrajectoryShapeError, match=rf"move 1.*{message}"):
        Trajectory.from_composite(program, untimed_step_s=0.5)


def test_untimed_states_still_require_a_step() -> None:
    program = CompositeInstruction()
    _append(program, StateWaypoint(list(JOINTS), [0.2, 0.3]))
    _append(program, StateWaypoint(list(JOINTS), [0.4, 0.6]))
    with pytest.raises(UntimedTrajectoryError, match="untimed_step_s"):
        Trajectory.from_composite(program)
    with pytest.raises(TrajectoryShapeError, match="untimed_step_s"):
        Trajectory.from_composite(program, untimed_step_s=float("inf"))
    np.testing.assert_array_equal(
        Trajectory.from_composite(program, untimed_step_s=0.5).times_s, [0.0, 0.5]
    )


def test_zero_duration_timed_states_keep_their_clock() -> None:
    program = CompositeInstruction()
    for _ in range(2):
        _append(program, StateWaypoint(list(JOINTS), [0.2, 0.3], [0.0, 0.0], [0.0, 0.0], 0.0))
    np.testing.assert_array_equal(
        Trajectory.from_composite(program, untimed_step_s=0.5).times_s, [0.0, 0.0]
    )
