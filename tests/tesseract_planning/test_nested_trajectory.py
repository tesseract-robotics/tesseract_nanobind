"""A successful plan must expose every state in execution order, including nested moves (#579)."""

from __future__ import annotations

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import (
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionType,
    StateWaypoint,
    StateWaypointPoly,
    WaitInstruction,
    toJointTrajectory,
)
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import (
    CartesianTarget,
    JointTarget,
    MotionProgram,
    PlanningResult,
    Pose,
    Robot,
    TaskComposer,
    errors,
)

from ..planning_validity import JOINT_GOAL_TOL_RAD, JointGoal, assert_trajectory_valid

# Independent base and shoulder motions make the intermediate goal lie off the endpoint chord.
EXCURSION_RAD = 0.20


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    return TaskComposer.from_config(num_threads=2)


@pytest.mark.parametrize("layout", ["flat", "child", "mixed"])
def test_plan_preserves_native_states(composer: TaskComposer, layout: str) -> None:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    names = robot.get_joint_names("manipulator")
    home = np.zeros(len(names))
    end, middle = np.eye(len(names))[:2] * EXCURSION_RAD

    def moves(*rows: NDArray[np.float64]) -> CompositeInstruction:
        program = MotionProgram("manipulator", "tool0", "base_link").set_joint_names(names)
        return program.add_targets([JointTarget(q) for q in rows]).to_composite_instruction()

    flat = moves(home, end)
    request = CompositeInstruction()
    request.setManipulatorInfo(flat.getManipulatorInfo())
    if layout == "flat":
        request = flat
    elif layout == "child":
        request.push_back(flat)
    else:
        request.push_back(flat[0])
        request.push_back(moves(middle))
        request.push_back(flat[1])

    result = composer.plan(robot, request)
    assert result.successful, result.message
    assert result.raw_results is not None
    native = toJointTrajectory(result.raw_results)
    assert len(result.trajectory) == len(native)
    for point, state in zip(result.trajectory, native, strict=True):
        assert point.joint_names == [joint.name() for joint in state.joint_ids]
        np.testing.assert_array_equal(point.positions, state.position)
        np.testing.assert_array_equal(point.velocities, state.velocity)
        np.testing.assert_array_equal(point.accelerations, state.acceleration)
        assert point.time == state.time
    assert_trajectory_valid(robot, result, goal=JointGoal.build(end))
    if layout == "mixed":
        assert any(np.max(np.abs(p.positions - middle)) <= JOINT_GOAL_TOL_RAD for p in result)


def _move(state: StateWaypoint) -> MoveInstruction:
    return MoveInstruction(StateWaypointPoly(state), MoveInstructionType.FREESPACE)


def test_nested_repeats_keep_distinct_derivatives_and_timing(composer: TaskComposer) -> None:
    names = ["wrist", "base"]
    position = [0.25, -0.5]
    start = StateWaypoint(names, position, [0.1, 0.2], [-0.3, 0.4], 0.0)
    repeat = StateWaypoint(names, position, [-0.1, -0.2], [0.3, -0.4], 0.5)
    timestamped = StateWaypoint(names, [0.5, 0.25])
    timestamped.setTime(0.75)
    untimed = StateWaypoint(names, [0.0, 0.0])

    grandchild = CompositeInstruction()
    grandchild.push_back(WaitInstruction(0.1))
    grandchild.push_back(_move(repeat))
    child = CompositeInstruction()
    child.push_back(grandchild)
    child.push_back(_move(timestamped))
    program = CompositeInstruction()
    program.push_back(_move(start))
    program.push_back(child)
    program.push_back(_move(untimed))

    points = composer._extract_trajectory(program)
    expected = [start, repeat, timestamped, untimed]
    assert [point.time for point in points] == [0.0, 0.5, 0.75, None]
    for point, source in zip(points, expected, strict=True):
        assert point.joint_names == names
        np.testing.assert_array_equal(point.positions, source.getPosition())
        if source.getVelocity().size:
            np.testing.assert_array_equal(point.velocities, source.getVelocity())
            np.testing.assert_array_equal(point.accelerations, source.getAcceleration())
        else:
            assert point.velocities is None
            assert point.accelerations is None


def test_segment_clocks_restart_at_zero_on_one_trajectory(composer: TaskComposer) -> None:
    # (wrist angle in rad, local time in s). Each boundary occurs in both adjacent segments.
    segments = (
        ((0.0, 0.0), (0.1, 0.12), (0.2, 0.37)),
        ((0.2, 0.0), (0.3, 0.18), (0.4, 0.29)),
        ((0.4, 0.0), (0.5, 0.17), (0.6, 0.60)),
    )
    program = CompositeInstruction()
    for segment in segments:
        child = CompositeInstruction()
        for angle_rad, time_s in segment:
            state = StateWaypoint(["wrist"], [angle_rad], [0.0], [0.0], time_s)
            child.push_back(_move(state))
        program.push_back(child)

    native = toJointTrajectory(program)
    points = composer._extract_trajectory(program)
    assert [point.time for point in points] == [state.time for state in native]


@pytest.mark.parametrize(
    "target",
    [CartesianTarget(Pose()), JointTarget([0.3], names=["wrist"])],
    ids=["cartesian", "joint"],
)
def test_nested_unplanned_move_cannot_disappear(
    composer: TaskComposer, target: CartesianTarget | JointTarget
) -> None:
    child = MotionProgram("manipulator", "tool0", "base_link").move_to(target)
    program = CompositeInstruction()
    program.push_back(_move(StateWaypoint(["wrist"], [0.0])))
    program.push_back(child.to_composite_instruction())
    with pytest.raises(errors.UnsupportedTrajectoryWaypointError, match="StateWaypoint"):
        composer._extract_trajectory(program)


@pytest.mark.parametrize(
    "defect",
    [
        "empty",
        "duplicate",
        "positions",
        "velocities",
        "accelerations",
        "nonfinite",
        "time",
        "negative",
    ],
)
def test_invalid_state_identifies_the_nested_move(composer: TaskComposer, defect: str) -> None:
    state = StateWaypoint(["wrist", "base"], [0.2, 0.3])
    if defect == "empty":
        state = StateWaypoint()
    elif defect == "duplicate":
        state.setJointIds(["base", "base"])
    elif defect == "positions":
        state.setJointIds(["base"])
    elif defect == "velocities":
        state.setVelocity([0.1])
    elif defect == "accelerations":
        state.setAcceleration([0.1])
    elif defect == "nonfinite":
        state.setPosition([np.nan, 0.0])
    elif defect == "time":
        state.setTime(np.inf)
    elif defect == "negative":
        state.setTime(-1.0)

    child = CompositeInstruction()
    child.push_back(_move(state))
    program = CompositeInstruction()
    program.push_back(_move(StateWaypoint(["wrist", "base"], [0.0, 0.0])))
    program.push_back(child)
    with pytest.raises(errors.UnsupportedTrajectoryWaypointError, match="move 1"):
        composer._extract_trajectory(program)


def test_numpy_columns_follow_the_first_state_without_changing_leaves(
    composer: TaskComposer,
) -> None:
    program = CompositeInstruction()
    program.push_back(_move(StateWaypoint(["wrist", "base"], [0.0, 0.1])))
    program.push_back(_move(StateWaypoint(["base", "wrist"], [0.3, 0.2])))
    result = PlanningResult(True, trajectory=composer._extract_trajectory(program))
    np.testing.assert_array_equal(result.to_numpy(), [[0.0, 0.1], [0.2, 0.3]])
    assert result[1].joint_names == ["base", "wrist"]
    assert result[1].as_dict() == {"base": 0.3, "wrist": 0.2}


def test_numpy_refuses_unrelated_axes_with_the_same_width(composer: TaskComposer) -> None:
    program = CompositeInstruction()
    program.push_back(_move(StateWaypoint(["wrist"], [0.0])))
    program.push_back(_move(StateWaypoint(["slide"], [0.3])))
    result = PlanningResult(True, trajectory=composer._extract_trajectory(program))
    with pytest.raises(errors.JointNotFoundError, match="slide"):
        result.to_numpy()
