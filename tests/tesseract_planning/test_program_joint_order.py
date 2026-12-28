"""Joint labels travel with their coordinates across the planning boundary (#578)."""

from __future__ import annotations

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import JointTarget, MotionProgram, Robot, StateTarget, TaskComposer
from tesseract_robotics.planning.errors import (
    DuplicateJointError,
    InvalidTargetError,
    JointCountMismatchError,
    JointNamesRequiredError,
    JointNamesTypeError,
    JointNotFoundError,
    JointValueTypeError,
    NonFiniteJointValueError,
)
from tests.planning_validity import JOINT_GOAL_TOL_RAD, CartesianGoal, assert_trajectory_valid

GROUP = "manipulator"
FLANGE = "tool0"
# A waist turn with a distinct flange position from a wrist roll of the same magnitude.
WAIST_TURN_RAD = 0.30


@pytest.fixture(scope="module")
def robot() -> Robot:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    return Robot.from_tesseract_support("abb_irb2400", locator)


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    return TaskComposer.from_config(num_threads=2)


@pytest.mark.parametrize("target", [JointTarget, StateTarget])
@pytest.mark.parametrize("as_composite", [False, True], ids=["program", "composite"])
def test_permuted_program_reaches_the_named_flange_pose(
    robot: Robot,
    composer: TaskComposer,
    target: type[JointTarget] | type[StateTarget],
    as_composite: bool,
) -> None:
    names = robot.get_joint_names(GROUP)
    goal = dict.fromkeys(names, 0.0)
    goal["joint_1"] = WAIST_TURN_RAD
    # Compute the expected pose directly from the requested mapping, before any conversion.
    flange = robot.env.getState(goal).link_transforms[FLANGE]
    order = names[::-1]
    program = (
        MotionProgram(GROUP, FLANGE, "base_link")
        .set_joint_names(order)
        .move_to(target([0.0] * len(order)))
        .move_to(target([goal[name] for name in order]))
    )

    result = composer.plan(robot, program.to_composite_instruction() if as_composite else program)

    assert_trajectory_valid(robot, result, CartesianGoal(flange, FLANGE))
    assert result.trajectory[-1].as_dict() == pytest.approx(goal, abs=JOINT_GOAL_TOL_RAD)


def test_target_overrides_program_without_detaching_derivatives_from_axes() -> None:
    """The gantry translates in metres and the arm rotates in radians."""
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    gantry = Robot.from_tesseract_support("online_planning_example", locator)
    names = gantry.get_joint_names(GROUP)
    assert names[:2] == ["gantry_axis_1", "gantry_axis_2"]
    # Distinct coordinates and a non-self-inverse permutation expose reversed indexing.
    positions = [1.5, 0.6, 0.3, -0.2, 0.1, -0.4, 0.5, -0.7]
    velocities = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7, -0.8]
    accelerations = [-0.05, 0.14, 0.17, 0.19, 0.22, 0.25, 0.28, 0.31]
    time_s = 2.5
    target = StateTarget(
        positions[1:] + positions[:1],
        names=names[1:] + names[:1],
        velocities=velocities[1:] + velocities[:1],
        accelerations=accelerations[1:] + accelerations[:1],
        time=time_s,
    )
    program = (
        MotionProgram(GROUP, FLANGE, "world")
        .set_joint_names(names[::-1])
        .move_to(JointTarget(positions[::-1]))
        .move_to(target)
    )

    composite = program.to_composite_instruction(names)

    joint = composite[0].asMoveInstruction().getWaypoint().asJointWaypoint()
    state = composite[1].asMoveInstruction().getWaypoint().asStateWaypoint()
    for waypoint in (joint, state):
        assert [axis.name() for axis in waypoint.getJointIds()] == names
        np.testing.assert_array_equal(waypoint.getPosition(), positions)
    np.testing.assert_array_equal(state.getVelocity(), velocities)
    np.testing.assert_array_equal(state.getAcceleration(), accelerations)
    assert state.getTime() == time_s
    assert target.names == names[1:] + names[:1]
    np.testing.assert_array_equal(target.positions, positions[1:] + positions[:1])


@pytest.mark.parametrize("target", [JointTarget, StateTarget])
def test_masked_position(target: type[JointTarget] | type[StateTarget]) -> None:
    q = np.ma.array([WAIST_TURN_RAD], mask=False)
    np.testing.assert_array_equal(target(q).to_waypoint(["waist"]).getPosition(), q.data)
    q.mask = True
    with pytest.raises(JointValueTypeError, match="masked"):
        target(q)


@pytest.mark.parametrize("field", ["velocities", "accelerations"])
def test_masked_derivative(field: str) -> None:
    sample = np.ma.array([-1.5], mask=False)
    target = StateTarget([WAIST_TURN_RAD], **{field: sample})
    waypoint = target.to_waypoint(["waist"])
    actual = waypoint.getVelocity() if field == "velocities" else waypoint.getAcceleration()
    np.testing.assert_array_equal(actual, sample.data)
    sample.mask = True
    with pytest.raises(JointValueTypeError, match="masked"):
        StateTarget([WAIST_TURN_RAD], **{field: sample})


def test_masked_kinematics_inputs(robot: Robot) -> None:
    q = np.ma.array(np.zeros(len(robot.get_joint_names(GROUP))), mask=False)
    pose = robot.fk(GROUP, q, FLANGE)
    assert robot.ik(GROUP, pose, FLANGE, seed=q).shape == q.shape
    q[0] = np.ma.masked
    with pytest.raises(JointValueTypeError, match="masked"):
        robot.fk(GROUP, q, FLANGE)
    with pytest.raises(JointValueTypeError, match="masked"):
        robot.ik(GROUP, pose, FLANGE, seed=q)


def test_unnamed_target_inherits_group_order() -> None:
    names = ["wrist", "slide"]
    positions = [0.4, 0.2]
    program = MotionProgram("cell", "tool", "base").move_to(JointTarget(positions))
    composite = program.to_composite_instruction(names)
    joint = composite[0].asMoveInstruction().getWaypoint().asJointWaypoint()
    assert [axis.name() for axis in joint.getJointIds()] == names
    np.testing.assert_array_equal(joint.getPosition(), positions)


@pytest.mark.parametrize(
    ("names", "error", "offending_axis"),
    [
        (["slide", "slide"], DuplicateJointError, "slide"),
        (["slide", "typo"], JointNotFoundError, "typo"),
        (["slide"], JointCountMismatchError, "wrist"),
    ],
)
def test_wrong_target_axes_rejected_before_planning(
    names: list[str], error: type[Exception], offending_axis: str
) -> None:
    with pytest.raises(error, match=offending_axis):
        program = MotionProgram("cell", "tool", "base")
        program.move_to(JointTarget([0.0] * len(names), names=names))
        program.to_composite_instruction(["slide", "wrist"])


def test_duplicate_program_axis_cannot_be_hidden_by_group_defaults() -> None:
    with pytest.raises(DuplicateJointError, match="wrist"):
        program = MotionProgram("cell", "tool", "base").set_joint_names(["wrist", "wrist"])
        program.move_to(StateTarget([0.2, 0.1])).to_composite_instruction(["slide", "wrist"])


@pytest.mark.parametrize(
    ("target", "error"),
    [
        (JointTarget([0.2, 0.1], names=[]), JointNamesRequiredError),
        (JointTarget([0.2, 0.1, 0.3], names=["wrist", "slide"]), JointCountMismatchError),
        (StateTarget([0.2, np.inf]), NonFiniteJointValueError),
        (StateTarget([0.2, 0.1], velocities=[np.nan, 0.0]), NonFiniteJointValueError),
        (StateTarget([0.2, 0.1], time=-1.0), InvalidTargetError),
    ],
)
def test_invalid_target_cannot_gain_valid_group_labels(
    target: JointTarget | StateTarget, error: type[Exception]
) -> None:
    with pytest.raises(error):
        MotionProgram("cell", "tool", "base").move_to(target).to_composite_instruction(
            ["slide", "wrist"]
        )


def test_bare_string_is_not_a_sequence_of_axis_names() -> None:
    with pytest.raises(JointNamesTypeError):
        program = MotionProgram("cell", "tool", "base").set_joint_names("xy")  # type: ignore[arg-type]
        program.move_to(JointTarget([0.2, 0.1])).to_composite_instruction(["x", "y"])


@pytest.mark.parametrize(
    ("velocities", "accelerations", "field"),
    [([0.0], None, "velocit"), (None, [0.0], "accelerat")],
)
def test_derivative_count_must_match_axes(
    velocities: list[float] | None, accelerations: list[float] | None, field: str
) -> None:
    with pytest.raises(JointCountMismatchError, match=field):
        target = StateTarget([0.2, 0.1], velocities=velocities, accelerations=accelerations)
        MotionProgram("cell", "tool", "base").move_to(target).to_composite_instruction(
            ["slide", "wrist"]
        )
