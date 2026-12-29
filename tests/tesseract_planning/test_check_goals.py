"""Hard goal checks on the ABB task graph, including its pre-seed move UUIDs."""

from __future__ import annotations

from copy import deepcopy

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import CompositeInstruction, ProfileDictionary
from tesseract_robotics.common import GeneralResourceLocator, JointState
from tesseract_robotics.motion_planners_trajopt import TrajOptDefaultMoveProfile, TrajOptMoveProfile
from tesseract_robotics.planning import (
    CartesianTarget,
    JointTarget,
    MotionProgram,
    PlanningResult,
    Pose,
    Robot,
    StateTarget,
    TaskComposer,
    create_trajopt_default_profiles,
    create_trajopt_upright_profiles,
    errors,
)
from tesseract_robotics.planning.profiles.names import TRAJOPT_DEFAULT_NAMESPACE as NS

GROUP = "manipulator"
TURN_RAD = 0.2
INSIDE_RAD = 0.000099
OUTSIDE_RAD = 0.000101
# The old one-way plan stopped 1 mrad below the ABB upper bound of 3.1416 rad.
CLIPPED_RAD = 3.1406


@pytest.fixture(scope="module")
def robot() -> Robot:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    return Robot.from_tesseract_support("abb_irb2400", locator)


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    return TaskComposer.from_config(num_threads=2)


def _q(turn: float) -> NDArray[np.float64]:
    return np.array([turn, 0.0, 0.0, 0.0, 0.0, 0.0])


def _program(robot: Robot, *turns: float) -> MotionProgram:
    names = robot.get_joint_names(GROUP)
    return (
        MotionProgram(GROUP, "tool0", "base_link")
        .set_joint_names(names)
        .add_targets([JointTarget(_q(turn)) for turn in turns])
    )


def _set_state(result: PlanningResult, index: int, q: NDArray[np.float64]) -> None:
    """Change both views of the solution, keeping the planner's correspondence intact."""
    assert result.raw_results is not None
    move = result.raw_results.flatten()[index].asMoveInstruction()
    move.getWaypoint().asStateWaypoint().setPosition(q)
    result[index].positions = q.copy()


@pytest.mark.parametrize("turn", [3.1000, 3.1415, 3.8000])
@pytest.mark.parametrize("round_trip", [False, True])
def test_abb_clipping(robot: Robot, composer: TaskComposer, turn: float, round_trip: bool) -> None:
    program = _program(robot, 0, turn)
    if round_trip:
        program.move_to(JointTarget(_q(0)))
    result = composer.plan(robot, program)
    if turn in (3.1, 3.1415):
        assert result.successful and result, result.message
        robot.check_goals(program, result)
        if turn == 3.1415 and not round_trip:
            # Exercise the original rejection even when the solver reaches the goal.
            _set_state(result, -1, _q(CLIPPED_RAD))
            with pytest.raises(
                errors.GoalValidationError, match=r"move 2.*joint_1.*residual.*rad.*limit"
            ):
                robot.check_goals(program, result)
    else:
        assert not result.successful and not result
        assert not result.trajectory and result.raw_results is None
        with pytest.raises(
            errors.GoalValidationError, match=r"move 2.*joint_1.*residual.*rad.*limit"
        ):
            robot.check_goals(program, result)


@pytest.mark.parametrize("native", [False, True])
def test_named_columns(robot: Robot, composer: TaskComposer, native: bool) -> None:
    names = robot.get_joint_names(GROUP)[::-1]
    program = MotionProgram(GROUP, "tool0", "base_link").set_joint_names(names)
    program.add_targets([JointTarget(_q(0)), JointTarget(_q(TURN_RAD)[::-1])])
    request = program.to_composite_instruction() if native else program
    result = composer.plan(robot, request)
    assert result.successful
    result[-1].positions = result[-1].positions[::-1]
    result[-1].joint_names = result[-1].joint_names[::-1]
    robot.check_goals(request, result)


@pytest.mark.parametrize("damage", ["delete", "reorder", "duplicate"])
def test_nested_repeats(robot: Robot, composer: TaskComposer, damage: str) -> None:
    flat = _program(robot, 0, TURN_RAD, TURN_RAD, 0).to_composite_instruction()
    child = CompositeInstruction()
    child.push_back(flat[1])
    child.push_back(flat[2])
    request = CompositeInstruction()
    request.setManipulatorInfo(flat.getManipulatorInfo())
    request.push_back(flat[0])
    request.push_back(child)
    request.push_back(flat[3])
    result = composer.plan(robot, request)
    assert result.raw_results is not None
    robot.check_goals(request, result)
    moves = result.raw_results.flatten()
    ids = [move.getUUID() for move in moves]
    a, b = (ids.index(flat[i].getUUID()) for i in (1, 2))
    assert b > a + 1
    _set_state(result, a + 1, _q(TURN_RAD))
    if damage == "delete":
        survivors = [deepcopy(m) for i, m in enumerate(moves) if i != a]
        del moves
        result.raw_results.setInstructions(survivors)
        result.trajectory.pop(a)
    elif damage == "reorder":
        moves[a].setUUID(ids[b])
        moves[b].setUUID(ids[a])
    else:
        moves[a + 1].setUUID(ids[a])
    with pytest.raises(errors.GoalValidationError):
        robot.check_goals(request, result)


def test_stale_or_incomplete(robot: Robot, composer: TaskComposer) -> None:
    program = _program(robot, 0, TURN_RAD)
    result = composer.plan(robot, program)
    assert result.raw_results is not None
    with pytest.raises(errors.GoalConfigurationError):
        robot.check_goals(_program(robot, 0, -TURN_RAD), result)
    with pytest.raises(errors.GoalConfigurationError):
        robot.check_goals(
            program,
            PlanningResult(True, trajectory=result.trajectory, raw_results=result.raw_results),
        )
    with pytest.raises(errors.GoalValidationError):
        robot.check_goals(program, PlanningResult(False, "no solution"))
    saved = result[1].positions.copy()
    result[1].positions[0] += TURN_RAD
    with pytest.raises(errors.GoalValidationError):
        robot.check_goals(program, result)
    result[1].positions = saved
    result.trajectory.pop()
    with pytest.raises(errors.GoalValidationError):
        robot.check_goals(program, result)
    result.trajectory.clear()
    with pytest.raises(errors.GoalValidationError):
        robot.check_goals(program, result)


# A ±10 nrad request is narrower than the native optimizer's exact-target classification.
TIGHT_RAD = 1e-8
# A 0.1 microradian change falls below native waypoint equality at 0.2 rad.
REQUEST_CHANGE_RAD = 1e-7


def test_subthreshold_interval_still_binds(robot: Robot, composer: TaskComposer) -> None:
    # The old 50 microradian error is within the default but outside this interval.
    request = _program(robot, 0, 3.14065).to_composite_instruction()
    joint = request[1].asMoveInstruction().getWaypoint().asJointWaypoint()
    joint.setLowerTolerance([-TIGHT_RAD] * 6)
    joint.setUpperTolerance([TIGHT_RAD] * 6)
    result = composer.plan(robot, request)
    assert result.successful and result, result.message
    robot.check_goals(request, result)
    _set_state(result, -1, _q(CLIPPED_RAD))
    with pytest.raises(errors.GoalValidationError, match=r"move 2.*joint_1") as exc:
        robot.check_goals(request, result)
    assert "limit [-1e-08, 1e-08] rad" in str(exc.value)


@pytest.mark.parametrize("change", ["position", "lower", "upper", "builder"])
def test_similar_request_is_not_the_same_goal(
    robot: Robot, composer: TaskComposer, change: str
) -> None:
    program = _program(robot, 0, TURN_RAD, 0)
    if change == "builder":
        result = composer.plan(robot, program)
        assert result, result.message
        with pytest.raises(errors.GoalConfigurationError, match="differs"):
            robot.check_goals(_program(robot, 0, TURN_RAD + REQUEST_CHANGE_RAD, 0), result)
        return
    request = program.to_composite_instruction()
    joint = request[1].asMoveInstruction().getWaypoint().asJointWaypoint()
    joint.setLowerTolerance([-0.01] * 6)
    joint.setUpperTolerance([0.03] * 6)
    result = composer.plan(robot, request)
    assert result, result.message
    robot.check_goals(request, result)
    if change == "position":
        joint.setPosition(_q(TURN_RAD + REQUEST_CHANGE_RAD))
    elif change == "lower":
        joint.setLowerTolerance([-0.01 + REQUEST_CHANGE_RAD] * 6)
    else:
        joint.setUpperTolerance([0.03 - REQUEST_CHANGE_RAD] * 6)
    with pytest.raises(errors.GoalConfigurationError, match="differs"):
        robot.check_goals(request, result)


def _profile(profiles: ProfileDictionary, name: str) -> TrajOptDefaultMoveProfile:
    profile = profiles.getProfile(TrajOptMoveProfile.createKey(), NS, name)
    assert isinstance(profile, TrajOptDefaultMoveProfile)
    return profile


@pytest.mark.parametrize("change", ["lower", "upper", "coefficient", "cartesian"])
def test_recheck_uses_the_submitted_hard_profile(
    robot: Robot, composer: TaskComposer, change: str
) -> None:
    request = _program(robot, 0, TURN_RAD, 0).to_composite_instruction()
    move = request[1].asMoveInstruction()
    move.setProfileOverrides({NS: "CUSTOM"})
    joint = move.getWaypoint().asJointWaypoint()
    joint.setLowerTolerance([-0.02] * 6)
    joint.setUpperTolerance([0.03] * 6)
    profiles = create_trajopt_default_profiles(["DEFAULT", "CUSTOM"])
    profile = _profile(profiles, "CUSTOM")
    config = profile.joint_constraint_config
    config.use_tolerance_override = True
    config.lower_tolerance = [-0.01] * 6
    config.upper_tolerance = [0.04] * 6
    result = composer.plan(robot, request, profiles=profiles)
    assert result, result.message
    robot.check_goals(request, result, profiles=profiles)
    if change == "lower":
        config.lower_tolerance = [-0.01 + REQUEST_CHANGE_RAD] * 6
    elif change == "upper":
        config.upper_tolerance = [0.04 - REQUEST_CHANGE_RAD] * 6
    elif change == "coefficient":
        config.coeff = np.nextafter(config.coeff, np.inf)
    else:
        cartesian = profile.cartesian_constraint_config
        cartesian.coeff = np.nextafter(cartesian.coeff, np.inf)
    with pytest.raises(errors.GoalConfigurationError, match="CUSTOM.*differs"):
        robot.check_goals(request, result, profiles=profiles)
    # The recorded intent must survive later edits to the caller's dictionary.
    robot.check_goals(request, result)


@pytest.mark.parametrize("soft", [True, False])
def test_toleranced_joint(robot: Robot, composer: TaskComposer, soft: bool) -> None:
    request = _program(robot, 0, TURN_RAD, 0).to_composite_instruction()
    move = request[1].asMoveInstruction()
    move.setProfileOverrides({NS: "CUSTOM"})
    joint = move.getWaypoint().asJointWaypoint()
    joint.setLowerTolerance([-0.02] * 6)
    joint.setUpperTolerance([0.03] * 6)
    profiles = create_trajopt_default_profiles(["DEFAULT", "CUSTOM"])
    profile = _profile(profiles, "CUSTOM")
    profile.joint_cost_config.enabled = True
    config = profile.joint_constraint_config
    config.enabled = not soft
    config.use_tolerance_override = True
    config.lower_tolerance = [-0.01] * 6
    config.upper_tolerance = [0.04] * 6
    config.coeff = [5, 0, 5, 5, 5, 5]
    result = composer.plan(robot, request, profiles=profiles)
    assert result.raw_results is not None
    i = [m.getUUID() for m in result.raw_results.flatten()].index(move.getUUID())
    inside = _q(TURN_RAD + 0.03999)
    inside[1] = TURN_RAD
    _set_state(result, i, inside)
    robot.check_goals(request, result, profiles=profiles)
    _set_state(result, i, _q(TURN_RAD - 0.015))
    if soft:
        robot.check_goals(request, result)
    else:
        config.enabled = False
        with pytest.raises(errors.GoalValidationError, match="joint_1"):
            robot.check_goals(request, result)
        with pytest.raises(errors.GoalConfigurationError):
            robot.check_goals(request, result, profiles=profiles)


def test_fixed_and_seed(robot: Robot, composer: TaskComposer) -> None:
    program = _program(robot, 0, TURN_RAD).move_to(StateTarget(_q(0)))
    request = program.to_composite_instruction()
    request[1].asMoveInstruction().getWaypoint().asJointWaypoint().setIsConstrained(False)
    profiles = create_trajopt_default_profiles()
    profile = _profile(profiles, "DEFAULT")
    profile.joint_constraint_config.enabled = False
    profile.joint_cost_config.enabled = True
    result = composer.plan(robot, request, profiles=profiles)
    assert result.successful
    assert result.raw_results is not None
    ids = [m.getUUID() for m in result.raw_results.flatten()]
    _set_state(result, ids.index(request[1].getUUID()), _q(-TURN_RAD))
    _set_state(result, 0, _q(INSIDE_RAD))
    robot.check_goals(request, result)
    for i in (0, -1):
        _set_state(result, i, _q(OUTSIDE_RAD))
        with pytest.raises(errors.GoalValidationError, match="joint_1"):
            robot.check_goals(request, result)
        _set_state(result, i, _q(0))


def test_unregistered_profile(robot: Robot, composer: TaskComposer) -> None:
    request = _program(robot, 0, TURN_RAD).to_composite_instruction()
    request.getLastMoveInstruction().setProfile("UNKNOWN")
    with pytest.raises(errors.GoalConfigurationError, match="UNKNOWN"):
        composer.plan(robot, request)


@pytest.mark.parametrize("upright", [True, False])
def test_moving_tcp(robot: Robot, composer: TaskComposer, upright: bool) -> None:
    names = robot.get_joint_names(GROUP)
    q = _q(0.35)
    q[1] = TURN_RAD
    offset = Pose.from_xyz(0, 0, 0.12)
    links = robot.env.getState(names, q).link_transforms
    goal = np.linalg.solve(links["link_1"].matrix, links["tool0"].matrix @ offset.matrix)
    program = MotionProgram(GROUP, "tool0", "link_1", "UPRIGHT", tcp_offset=offset)
    program.add_targets([StateTarget(q), CartesianTarget(Pose(goal)), StateTarget(q)])
    request = program.to_composite_instruction(names)
    cart = request[1].asMoveInstruction().getWaypoint().asCartesianWaypoint()
    cart.setSeed(JointState(names, q))
    profiles = create_trajopt_upright_profiles() if upright else create_trajopt_default_profiles()
    result = composer.plan(robot, request, profiles=profiles, auto_seed=False)
    assert result.raw_results is not None
    i = [m.getUUID() for m in result.raw_results.flatten()].index(request[1].getUUID())
    q[0] += TURN_RAD  # working frame and tool rotate together
    _set_state(result, i, q)
    robot.check_goals(request, result)
    q[1] += TURN_RAD
    q[2] -= TURN_RAD  # translate without rotating
    _set_state(result, i, q)
    if upright:
        robot.check_goals(request, result)
    else:
        with pytest.raises(errors.GoalValidationError, match="link_1.*tool0.*residual.* m"):
            robot.check_goals(request, result)
    if upright:
        q[5] = INSIDE_RAD
        _set_state(result, i, q)
        robot.check_goals(request, result)
    q[5] = OUTSIDE_RAD
    _set_state(result, i, q)
    with pytest.raises(errors.GoalValidationError):
        robot.check_goals(request, result)


def test_altered_end_and_request(robot: Robot, composer: TaskComposer) -> None:
    request = _program(robot, 0, TURN_RAD).to_composite_instruction()
    result = composer.plan(robot, request)
    assert result.raw_results is not None
    original = deepcopy(request)
    request.getLastMoveInstruction().getWaypoint().asJointWaypoint().setPosition(_q(0))
    with pytest.raises(errors.GoalConfigurationError):
        robot.check_goals(request, result)
    extra = result.raw_results.getLastMoveInstruction().createChild()
    result.raw_results.push_back(extra)
    result.trajectory.append(deepcopy(result[-1]))
    _set_state(result, -1, _q(0))
    with pytest.raises(errors.GoalValidationError):
        robot.check_goals(original, result)


def test_prismatic_units(composer: TaskComposer) -> None:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400_on_positioner", locator)
    program = MotionProgram("full_manipulator", "tool0", "positioner_base_link")
    # Provide the whole seed because this group has no IK plugin for MinLengthTask.
    end = np.zeros(7)
    end[0] = 0.1
    program.add_targets([JointTarget(q) for q in np.linspace(np.zeros(7), end, 11)])
    result = composer.plan(robot, program)
    robot.check_goals(program, result)
    _set_state(result, -1, np.zeros(7))
    with pytest.raises(
        errors.GoalValidationError, match=r"positioner_joint_1.*residual.* m, limit"
    ):
        robot.check_goals(program, result)


def test_cartesian_band(robot: Robot, composer: TaskComposer) -> None:
    names = robot.get_joint_names(GROUP)
    goal = robot.env.getState(names, _q(0)).link_transforms["tool0"]
    program = MotionProgram(GROUP, "tool0", "base_link")
    program.add_targets([StateTarget(_q(0)), CartesianTarget(Pose(goal)), StateTarget(_q(0))])
    request = program.to_composite_instruction(names)
    cart = request[1].asMoveInstruction().getWaypoint().asCartesianWaypoint()
    cart.setLowerTolerance([0, 0, 0, 0, 0, -0.01])
    cart.setUpperTolerance([0, 0, 0, 0, 0, 0.03])
    result = composer.plan(robot, request)
    assert result.raw_results is not None
    i = [m.getUUID() for m in result.raw_results.flatten()].index(request[1].getUUID())
    _set_state(result, i, _q(0.02999)[::-1].copy())
    robot.check_goals(request, result)
    _set_state(result, i, _q(-0.01001)[::-1].copy())
    with pytest.raises(errors.GoalValidationError, match=r"rotation z.*rad"):
        robot.check_goals(request, result)


@pytest.mark.parametrize(
    "pipeline", ["OMPLPipeline", "DescartesDPipeline", "DescartesFPipeline", "TrajOptIfoptPipeline"]
)
def test_other_planner(robot: Robot, composer: TaskComposer, pipeline: str) -> None:
    program = _program(robot, 0, TURN_RAD)
    result = composer.plan(robot, program, pipeline=pipeline)
    assert result.successful, result.message
    robot.check_goals(program, result)
    missed = composer.plan(robot, _program(robot, 0, 3.8, 0), pipeline=pipeline)
    assert not missed and not missed.trajectory and missed.raw_results is None
    assert "move 2" in missed.message and "joint_1" in missed.message
