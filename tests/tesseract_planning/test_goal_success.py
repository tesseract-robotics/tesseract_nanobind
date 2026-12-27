"""Task graph success requires that the original hard goals survived planning (#594)."""

from __future__ import annotations

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.motion_planners_trajopt import TrajOptDefaultMoveProfile, TrajOptMoveProfile
from tesseract_robotics.motion_planners_trajopt_ifopt import (
    TrajOptIfoptDefaultMoveProfile,
    TrajOptIfoptMoveProfile,
)
from tesseract_robotics.planning import (
    CartesianTarget,
    GoalConfigurationError,
    JointTarget,
    MotionProgram,
    PlanningResult,
    Pose,
    Robot,
    StateTarget,
    TaskComposer,
    create_trajopt_default_profiles,
    create_trajopt_ifopt_default_profiles,
    create_trajopt_upright_profiles,
    plan_freespace,
)
from tesseract_robotics.planning.profiles.names import (
    TRAJOPT_DEFAULT_NAMESPACE,
    TRAJOPT_IFOPT_DEFAULT_NAMESPACE,
)

GROUP = "manipulator"
REACHABLE_RAD = 3.1
IMPOSSIBLE_RAD = 3.8
OFFSET_M = 0.06
JOINT_TOL_RAD = 1e-4
POSITION_TOL_M = 1e-4


@pytest.fixture(scope="module")
def robot() -> Robot:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    return Robot.from_tesseract_support("abb_irb2400", locator)


@pytest.fixture(scope="module", params=[1, 2])
def composer(request: pytest.FixtureRequest) -> TaskComposer:
    return TaskComposer.from_config(num_threads=request.param)


def _turn(robot: Robot, angle: float) -> MotionProgram:
    names = robot.get_joint_names(GROUP)
    home = np.zeros(len(names))
    turn = home.copy()
    turn[names.index("joint_1")] = angle
    return (
        MotionProgram(GROUP, "tool0", "base_link")
        .set_joint_names(names)
        .add_targets([JointTarget(home), JointTarget(turn), JointTarget(home)])
    )


@pytest.mark.parametrize("route", ["builder", "native", "method", "function"])
def test_failed_middle_request(robot: Robot, composer: TaskComposer, route: str) -> None:
    def plan(program: MotionProgram) -> PlanningResult:
        if route == "builder":
            return composer.plan(robot, program)
        if route == "native":
            return composer.plan(robot, program.to_composite_instruction())
        if route == "method":
            return composer.plan_freespace(robot, program)
        return plan_freespace(robot, program, composer=composer)

    valid = _turn(robot, REACHABLE_RAD)
    impossible = _turn(robot, IMPOSSIBLE_RAD)
    before = robot.get_state().joint_positions.copy()
    first, missed, last = [plan(p) for p in (valid, impossible, valid)]
    for result in (first, last):
        assert result.successful is True and bool(result) is True, result.message
        assert result.raw_results is not None
        reached = max(point.as_dict()["joint_1"] for point in result)
        assert abs(reached - REACHABLE_RAD) <= JOINT_TOL_RAD
    assert missed.successful is False and bool(missed) is False
    assert missed.trajectory == [] and missed.raw_results is None
    for part in (
        "move 2",
        "joint_1",
        "requested 3.8",
        "reached 3.1416",
        "residual",
        "limit",
        "rad",
    ):
        assert part in missed.message, missed.message
    for result in (first, last):
        assert result.data_storage is not None
        assert result.data_storage.hasKey("output_data")
    # A nested task store may also expose the rejected program. Only node diagnostics survive.
    assert missed.data_storage is None
    for result in (first, missed, last):
        assert any(info.name == "TrajOptMotionPlannerTask" for info in result.task_infos)
    assert first.data_storage is not missed.data_storage
    assert last.data_storage is not missed.data_storage
    assert first.raw_results is not last.raw_results
    np.testing.assert_array_equal(robot.get_state().joint_positions, before)


@pytest.mark.parametrize("upright", [False, True])
def test_upright_registration(robot: Robot, composer: TaskComposer, upright: bool) -> None:
    q = np.zeros(6)
    q[0] = 0.1
    target = robot.fk(GROUP, q, "tool0") * Pose.from_xyz(0, 0, OFFSET_M)
    program = MotionProgram(GROUP, "tool0", "base_link", "UPRIGHT")
    program.add_targets([StateTarget(q), CartesianTarget(Pose(target)), StateTarget(q)])
    profiles = create_trajopt_upright_profiles() if upright else None
    result = composer.plan(robot, program, profiles=profiles)
    assert result.successful and result, result.message
    pose = robot.fk(GROUP, result[len(result) // 2].positions, "tool0")
    error = np.linalg.norm(target.translation - pose.translation)
    assert error > OFFSET_M / 2 if upright else error <= POSITION_TOL_M


@pytest.mark.parametrize("kind", ["seed", "cost", "free_axis", "ifopt_cost", "hard"])
def test_joint_obligations(robot: Robot, composer: TaskComposer, kind: str) -> None:
    request = _turn(robot, IMPOSSIBLE_RAD).to_composite_instruction()
    move = request[1].asMoveInstruction()
    joint = move.getWaypoint().asJointWaypoint()
    if kind == "ifopt_cost":
        pipeline = "TrajOptIfoptPipeline"
        ns = TRAJOPT_IFOPT_DEFAULT_NAMESPACE
        profiles = create_trajopt_ifopt_default_profiles(["DEFAULT", "TURN"])
        profile = profiles.getProfile(TrajOptIfoptMoveProfile.createKey(), ns, "TURN")
        assert isinstance(profile, TrajOptIfoptDefaultMoveProfile)
    else:
        pipeline = "TrajOptPipeline"
        ns = TRAJOPT_DEFAULT_NAMESPACE
        profiles = create_trajopt_default_profiles(["DEFAULT", "TURN"])
        profile = profiles.getProfile(TrajOptMoveProfile.createKey(), ns, "TURN")
        assert isinstance(profile, TrajOptDefaultMoveProfile)
    move.setProfileOverrides({ns: "TURN"})
    if kind == "seed":
        joint.setIsConstrained(False)
    elif kind != "ifopt_cost":
        joint.setLowerTolerance([-0.01] * 6)
        joint.setUpperTolerance([0.04] * 6)
    if kind in ("cost", "ifopt_cost"):
        profile.joint_constraint_config.enabled = False
        profile.joint_cost_config.enabled = True
    elif kind == "free_axis":
        profile.joint_constraint_config.coeff = [0, 5, 5, 5, 5, 5]
    result = composer.plan(robot, request, pipeline=pipeline, profiles=profiles)
    if kind == "hard":
        assert not result and "limit [-0.01, 0.04] rad" in result.message
    else:
        assert result.successful and result, result.message
        assert max(p.as_dict()["joint_1"] for p in result) < IMPOSSIBLE_RAD - JOINT_TOL_RAD


def test_wrong_profile_family(robot: Robot, composer: TaskComposer) -> None:
    profiles = create_trajopt_ifopt_default_profiles()
    with pytest.raises(GoalConfigurationError, match="TrajOptMotionPlannerTask"):
        composer.plan(robot, _turn(robot, REACHABLE_RAD), profiles=profiles)
