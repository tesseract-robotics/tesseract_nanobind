"""Descartes plans the same problem on every collision backend (#485).

An ABB IRB2400 carries a stick tool along a tool-down line beside a ledge. Descartes samples the
tool's heading about its z axis in quarter turns; with the stick pointing straight ahead (heading
0, the heading of the start state) it lies in the ledge at every point of the line. Descartes
takes the path of least joint motion, so without collision checking it keeps heading 0 and the
plan hits the ledge. A plan that clears it was steered by the environment's active manager.

The default move profile checks collisions in two places
(tesseract_planning motion_planners/descartes):

- Vertices (`enable_collision`): `DescartesCollision` checks each IK sample on the active
  discrete manager (src/descartes_collision.cpp). It reads only the contact request of
  `vertex_collision_check_config`, never its evaluator type.
- Edges (`enable_edge_collision`): `DescartesCollisionEdgeEvaluator` runs `checkTrajectory` over
  the edge with `edge_collision_check_config`, on the active continuous manager for
  `CONTINUOUS` and `LVS_CONTINUOUS`, on the active discrete manager for `DISCRETE` and
  `LVS_DISCRETE` (include/.../impl/descartes_collision_edge_evaluator.hpp, `evaluate`).

The vertex check therefore runs once per discrete manager, the edge check once per evaluator and
manager of its kind. In the edge cases the vertex check stays on (a profile that disallows
collisions needs it) but has the stick's contact with the ledge allowed, so only the edge check
sees the ledge.
"""

import math

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import (
    ACMOverrideType,
    CollisionCheckConfig,
    CollisionEvaluatorType,
    ContactManagerConfig,
    ContactRequest,
    ContactTestType,
)
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.common import AllowedCollisionMatrix, GeneralResourceLocator
from tesseract_robotics.environment import checkTrajectory
from tesseract_robotics.motion_planners_descartes import DescartesDefaultMoveProfileD
from tesseract_robotics.planning import (
    CartesianTarget,
    MotionProgram,
    MoveType,
    Pose,
    Robot,
    StateTarget,
    TaskComposer,
    box,
    create_descartes_default_profiles,
    create_obstacle,
)

from ..contact_manager_backends import (
    EVALUATOR_MANAGERS,
    ContactManager,
    activate_manager,
    evaluator_cases,
)
from ..planning_validity import (
    COLLISION_CHECK_RESOLUTION_RAD,
    CartesianGoal,
    PlannedPath,
    assert_trajectory_valid,
)

GROUP = "manipulator"
TCP_FRAME = "tool0"
PIPELINE = "DescartesFPipeline"
# The task of the pipeline that checks the planned path on the active discrete manager.
CONTACT_CHECK_TASK = "DiscreteContactCheckTask"

# The tool path: tool0 pointing down along a 0.4 m line in y at x = 0.8 m, z = 0.8 m, the
# reachable tool-down line of tests/tesseract_planning/test_descartes_profile_types.py.
LINE_X_M = 0.8
LINE_Z_M = 0.8
LINE_Y_M = (-0.2, 0.0, 0.2)
TOOL_DOWN_XYZW = (0.0, -1.0, 0.0, 0.0)
# m; the start state holds tool0 this far above the line's first point, heading 0. Descending
# 0.2 m to the line gives a turning tool room to point away before it reaches the ledge's height.
START_HEIGHT_M = 0.2

# The stick: a 0.3 m bar along tool0's -x, from 0.15 m to 0.45 m off the flange axis, so it sweeps
# nowhere near the wrist links. Tool down, heading 0 points it along world +x, away from the arm.
STICK = "stick"
STICK_SIZE_M = (0.3, 0.02, 0.02)
STICK_CENTER_IN_TCP_M = (-0.3, 0.0, 0.0)

# The ledge: x 1.05..1.15 m, y -0.4..0.4 m, z 0.4..0.81 m. At heading 0 on the line the stick
# (x 0.95..1.25 m, z 0.79..0.81 m) lies 20 mm deep in its top; a quarter turn either way points
# the stick along y, 0.24 m short of it.
LEDGE = "ledge"
LEDGE_SIZE_M = (0.1, 0.8, 0.41)
LEDGE_CENTER_M = (1.1, 0.0, 0.605)

# Headings Descartes samples about tool0's z axis: quarter turns from -pi to pi/2 (the profile's
# default range; pi would repeat -pi). Heading 0 is the start state's.
SAMPLE_AXIS = (0.0, 0.0, 1.0)
SAMPLE_RESOLUTION_RAD = math.pi / 2
HEADINGS_RAD = (-math.pi, -math.pi / 2, 0.0, math.pi / 2)
START_HEADING_RAD = 0.0


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    """One composer for the module: each `from_config()` loads the task plugins again."""
    return TaskComposer.from_config()


def _tool_down(y: float, z: float) -> Pose:
    return Pose.from_xyz_quat([LINE_X_M, y, z], list(TOOL_DOWN_XYZW))


def _scene(manager_name: str) -> tuple[Robot, np.ndarray, ContactManager]:
    """The IRB2400 with the stick and the ledge, at the start state, on `manager_name`."""
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    create_obstacle(
        robot,
        name=STICK,
        geometry=box(*STICK_SIZE_M),
        transform=Pose.from_xyz(*STICK_CENTER_IN_TCP_M),
        parent_link=TCP_FRAME,
    )
    create_obstacle(
        robot, name=LEDGE, geometry=box(*LEDGE_SIZE_M), transform=Pose.from_xyz(*LEDGE_CENTER_M)
    )
    start = robot.ik(GROUP, _tool_down(LINE_Y_M[0], LINE_Z_M + START_HEIGHT_M), TCP_FRAME)
    robot.set_joints(start, joint_names=robot.get_joint_names(GROUP))
    return robot, start, activate_manager(robot.env, manager_name)


def _program(robot: Robot, start: np.ndarray) -> MotionProgram:
    names = robot.get_joint_names(GROUP)
    program = (
        MotionProgram(GROUP, tcp_frame=TCP_FRAME, working_frame="base_link")
        .set_joint_names(names)
        .move_to(StateTarget(start, names=names))
    )
    for y in LINE_Y_M:
        program.move_to(CartesianTarget(_tool_down(y, LINE_Z_M), move_type=MoveType.LINEAR))
    return program


def _ledge_allowed() -> ContactManagerConfig:
    """A contact manager config that allows the stick's contact with the ledge."""
    acm = AllowedCollisionMatrix()
    acm.addAllowedCollision(STICK, LEDGE, "the vertex check must not see the ledge")
    config = ContactManagerConfig()
    config.acm = acm
    config.acm_override_type = ACMOverrideType.OR
    return config


def _profiles(
    *, vertex_sees_ledge: bool, edge_evaluator: CollisionEvaluatorType | None
) -> ProfileDictionary:
    """Heading-sampling profiles; the vertex check sees the ledge or not, the edge check runs
    `edge_evaluator` or is off (None)."""
    move = DescartesDefaultMoveProfileD()
    move.target_pose_fixed = False
    move.target_pose_sample_axis = np.array(SAMPLE_AXIS)
    move.target_pose_sample_resolution = SAMPLE_RESOLUTION_RAD
    move.target_pose_sample_min = HEADINGS_RAD[0]
    move.target_pose_sample_max = HEADINGS_RAD[-1]
    if not vertex_sees_ledge:
        move.vertex_contact_manager_config = _ledge_allowed()
    if edge_evaluator is not None:
        move.enable_edge_collision = True
        move.edge_collision_check_config.type = edge_evaluator
    return create_descartes_default_profiles(move_profile=move)


def _heading_goal(robot: Robot, result: PlannedPath) -> tuple[float, CartesianGoal]:
    """The sampled heading nearest the plan's last tool0 pose, and the line's end at it.

    The end pose is only fixed up to the heading, so the goal is the end pose turned by the
    heading the plan took; `assert_trajectory_valid` then checks the turn is a sampled one.
    """
    end = _tool_down(LINE_Y_M[-1], LINE_Z_M)
    reached = np.asarray(robot.fk(GROUP, result.trajectory[-1].positions, TCP_FRAME).linear)
    turned = {h: end * Pose.from_xyz_rpy(0.0, 0.0, 0.0, 0.0, 0.0, h) for h in HEADINGS_RAD}
    heading = min(turned, key=lambda h: np.linalg.norm(np.asarray(turned[h].linear) - reached))
    return heading, CartesianGoal(turned[heading], TCP_FRAME)


def _assert_plan_clears_the_ledge(
    robot: Robot, result: PlannedPath, manager: ContactManager, evaluator: CollisionEvaluatorType
) -> None:
    assert result.successful, result.message
    heading, goal = _heading_goal(robot, result)
    assert heading != START_HEADING_RAD, "the plan kept the stick pointing at the ledge"
    assert_trajectory_valid(robot, result, goal, group=GROUP)
    # The manager that steered the solve finds no contact either, with the check's evaluator.
    check = CollisionCheckConfig()
    check.type = evaluator
    check.longest_valid_segment_length = COLLISION_CHECK_RESOLUTION_RAD
    check.contact_request = ContactRequest(ContactTestType.FIRST)
    positions = np.array([point.positions for point in result.trajectory])
    contacts, _ = checkTrajectory(manager, robot.env.getJointGroup(GROUP), positions, check)
    assert not contacts, contacts.condensedSummary()


def test_vertex_check_clears_the_ledge(composer, discrete_manager_name):
    robot, start, manager = _scene(discrete_manager_name)

    result = composer.plan(
        robot,
        _program(robot, start),
        pipeline=PIPELINE,
        profiles=_profiles(vertex_sees_ledge=True, edge_evaluator=None),
    )

    _assert_plan_clears_the_ledge(robot, result, manager, CollisionEvaluatorType.DISCRETE)


@pytest.mark.parametrize(("evaluator", "manager_name"), evaluator_cases(*EVALUATOR_MANAGERS))
def test_edge_check_clears_the_ledge(composer, evaluator, manager_name):
    robot, start, manager = _scene(manager_name)

    result = composer.plan(
        robot,
        _program(robot, start),
        pipeline=PIPELINE,
        profiles=_profiles(vertex_sees_ledge=False, edge_evaluator=evaluator),
    )

    _assert_plan_clears_the_ledge(robot, result, manager, evaluator)


def test_without_collision_checks_the_plan_hits_the_ledge(composer, discrete_manager_name):
    """The control: the collision checks are what turn the stick away from the ledge.

    The vertex check has the ledge allowed and the edge check is off. The pipeline checks the
    planned path on the active discrete manager, so every discrete manager has to find the
    contact.
    """
    robot, start, _ = _scene(discrete_manager_name)

    result = composer.plan(
        robot,
        _program(robot, start),
        pipeline=PIPELINE,
        profiles=_profiles(vertex_sees_ledge=False, edge_evaluator=None),
    )

    assert not result.successful
    assert CONTACT_CHECK_TASK in result.message
    assert STICK in result.message
    assert LEDGE in result.message
