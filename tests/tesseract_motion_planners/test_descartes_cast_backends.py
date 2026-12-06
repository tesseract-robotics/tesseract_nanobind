"""One cast of two moving robot links: the cast managers disagree, and Descartes with it (#485).

An ABB IRB2400 carries a 0.3 m stick on `tool0`. Over a segment the stick and the wrist links
(`link_4`, `link_5`, `link_6`) all move. Sampled densely, the stick stays clear of every wrist
link, yet one cast of the segment reports a contact on some managers:

- The descent: tool0 drops 0.2 m with the stick 0.1 m below it. Bullet's cast managers report
  stick-to-wrist contacts; Coal's does not.
- The wrist flip: joint_4 turns half a turn and joint_5 changes sign while tool0 moves 0.2 m
  along y, with the stick 0.03 m below it. No cast manager reports a contact; Coal's did until
  its relative turn was split (below).

Why, from the sources (read, not instrumented):

- Bullet sweeps each moving link on its own: `CastHullShape::localGetSupportingVertex` returns
  the support of the hull of the shape at its two poses (tesseract collision/bullet/src/
  bullet_utils.cpp), and two such hulls are tested against each other with no time. Links that
  pass through the same space at different moments are reported.
- Coal, under its default relative cast, holds one shape of a pair as it stands and sweeps the
  other by its motion relative to the first (tesseract_collision_coal coal_cast_managers.h,
  `CoalCastBVHManager`; coal_utils.h, `kDefaultRelativeCast`). The descent moves the stick and the
  wrist nearly rigidly together, so their relative sweep is short. The header states the
  relative hull reads "too near where the held shape lies in the space the hull fills between
  the swept shape's two orientations". The flip turns the stick by joint_5's 1.6 rad relative to
  link_4; a relative turn that large is split into parts along its screw motion
  (`pairSweepParts`, coal_utils.cpp), so the hull's chord no longer reads it too near.

The descent reaches planning: a Descartes edge check of type `CONTINUOUS` casts each edge once,
so on Bullet's cast managers every edge from the start state is rejected and no plan exists,
while Coal's plans. `LVS_CONTINUOUS` splits the edge into short casts and plans on all three.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import (
    CollisionEvaluatorType,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
)
from tesseract_robotics.common import GeneralResourceLocator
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
    BULLET_CAST_BVH,
    BULLET_CAST_SIMPLE,
    COAL_CAST_BVH,
    CONTINUOUS_MANAGERS,
    activate_manager,
)
from ..planning_validity import CartesianGoal, assert_trajectory_valid

GROUP = "manipulator"
TCP_FRAME = "tool0"
PIPELINE = "DescartesFPipeline"
STICK = "stick"
WRIST_LINKS = ("link_4", "link_5", "link_6")

# Tool-down poses along a line in y at x = 0.8 m, z = 0.8 m, reachable for the IRB2400 (the line
# of tests/tesseract_planning/test_descartes_profile_types.py).
LINE_X_M = 0.8
LINE_Z_M = 0.8
LINE_Y_M = (-0.2, 0.0, 0.2)
TOOL_DOWN_XYZW = (0.0, -1.0, 0.0, 0.0)
# m; the descent's start holds tool0 this far above the line's first point.
DESCENT_M = 0.2

# The stick: a 0.3 m bar along tool0's -x, 0.03 m to 0.33 m off the flange axis, hanging below
# tool0 by the scene's drop (along tool0's z).
STICK_SIZE_M = (0.3, 0.02, 0.02)
STICK_CENTER_X_IN_TCP_M = -0.18
DESCENT_STICK_DROP_M = 0.1
FLIP_STICK_DROP_M = 0.03

# States sampled along a segment for the ground truth: every 1/200 of the segment, under 1 mm of
# tool travel on these 0.2 m segments.
TRUTH_SAMPLES = 201
# m; the stick's smallest distance to a wrist link along the segment is above this bound on
# every discrete manager. Measured on macOS arm64: 0.090 m (link_6) on the descent, 0.020 m
# (link_6, held rigidly to the stick; link_4 comes no closer than 0.035 m) on the flip. Each
# bound is about half of its measurement.
TRUTH_CLEARANCE_M = {"descent": 0.05, "wrist_flip": 0.01}


@dataclass(frozen=True)
class Segment:
    """A robot with the stick and the two joint states one cast goes between."""

    robot: Robot
    start: np.ndarray
    end: np.ndarray


def _tool_down(y: float, z: float) -> Pose:
    return Pose.from_xyz_quat([LINE_X_M, y, z], list(TOOL_DOWN_XYZW))


def _robot(stick_drop_m: float) -> Robot:
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    create_obstacle(
        robot,
        name=STICK,
        geometry=box(*STICK_SIZE_M),
        transform=Pose.from_xyz(STICK_CENTER_X_IN_TCP_M, 0.0, stick_drop_m),
        parent_link=TCP_FRAME,
    )
    return robot


def _descent() -> Segment:
    """tool0 drops `DESCENT_M` onto the line's first point, tool down, no turn."""
    robot = _robot(DESCENT_STICK_DROP_M)
    start = robot.ik(GROUP, _tool_down(LINE_Y_M[0], LINE_Z_M + DESCENT_M), TCP_FRAME)
    end = robot.ik(GROUP, _tool_down(LINE_Y_M[0], LINE_Z_M), TCP_FRAME, seed=start)
    robot.set_joints(start, joint_names=robot.get_joint_names(GROUP))
    return Segment(robot, start, end)


def _wrist_flip() -> Segment:
    """From the flipped wrist (joint_4 near -pi) at the line's first point, tool turned half a
    turn, to the unflipped wrist (joint_4 near 0) at its second point, tool unturned."""
    robot = _robot(FLIP_STICK_DROP_M)
    turned = _tool_down(LINE_Y_M[0], LINE_Z_M) * Pose.from_xyz_rpy(
        0.0, 0.0, 0.0, 0.0, 0.0, -math.pi
    )
    flipped = [q for q in robot.ik(GROUP, turned, TCP_FRAME, all_solutions=True) if q[3] < -1.0]
    unflipped = [
        q
        for q in robot.ik(GROUP, _tool_down(LINE_Y_M[1], LINE_Z_M), TCP_FRAME, all_solutions=True)
        if abs(q[3]) < 1.0
    ]
    assert len(flipped) == 1 and len(unflipped) == 1, (flipped, unflipped)
    robot.set_joints(flipped[0], joint_names=robot.get_joint_names(GROUP))
    return Segment(robot, flipped[0], unflipped[0])


SEGMENTS: dict[str, Callable[[], Segment]] = {"descent": _descent, "wrist_flip": _wrist_flip}

# Whether one cast of the segment reports a contact between the stick and a wrist link, per
# continuous manager (measured; the ground truth below has none).
CAST_REPORTS_WRIST_CONTACT = {
    "descent": {
        # Each link's own swept hull, tested hull against hull without time: the stick's hull
        # reaches where the wrist was at the start. Measured on macOS arm64: link_4 -0.045 m,
        # link_5 -0.023 m, link_6 -0.002 m.
        BULLET_CAST_BVH: True,
        BULLET_CAST_SIMPLE: True,
        # The stick swept relative to the wrist: they move nearly rigidly together.
        COAL_CAST_BVH: False,
    },
    "wrist_flip": {
        # Each hull is near its link: neither link sweeps far through space on its own.
        BULLET_CAST_BVH: False,
        BULLET_CAST_SIMPLE: False,
        # The stick turns relative to link_4 by joint_5's 1.6 rad. One hull of that turn reads its
        # chord, which cuts toward link_4; the turn is split into parts whose hulls each bend from
        # the arc by at most 7.6% of the stick's bound radius. Measured on macOS arm64: link_4
        # 0.034 m at a 0.1 m margin (dense discrete: 0.035 m); before the split, -0.026 m.
        COAL_CAST_BVH: False,
    },
}

# Whether Descartes plans the descent with a `CONTINUOUS` edge check, per continuous manager:
# the same cast as the descent row above decides every edge from the start state.
DESCENT_PLANS_WITH_ONE_CAST = {
    BULLET_CAST_BVH: False,
    BULLET_CAST_SIMPLE: False,
    COAL_CAST_BVH: True,
}


def _link_names(result) -> set[str]:
    return {link.name() for link in result.link_ids}


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    """One composer for the module: each `from_config()` loads the task plugins again."""
    return TaskComposer.from_config()


def test_the_tables_name_every_continuous_manager():
    for table in (*CAST_REPORTS_WRIST_CONTACT.values(), DESCENT_PLANS_WITH_ONE_CAST):
        assert set(table) == set(CONTINUOUS_MANAGERS)


@pytest.mark.parametrize("segment_name", SEGMENTS)
def test_one_cast_of_the_segment(segment_name, continuous_manager_name):
    segment = SEGMENTS[segment_name]()
    manager = activate_manager(segment.robot.env, continuous_manager_name)
    group = segment.robot.env.getJointGroup(GROUP)
    poses0, poses1 = group.calcFwdKin(segment.start), group.calcFwdKin(segment.end)
    for link in poses0:
        manager.setCollisionObjectsTransform(link, poses0[link], poses1[link])

    contacts = ContactResultMap()
    manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))

    pairs = [_link_names(result) for result in contacts.flattenCopyResults()]
    expected = CAST_REPORTS_WRIST_CONTACT[segment_name][continuous_manager_name]
    assert bool(pairs) == expected, pairs
    for pair in pairs:
        assert STICK in pair and pair - {STICK} <= set(WRIST_LINKS), pair


@pytest.mark.parametrize("segment_name", SEGMENTS)
def test_sampled_densely_the_stick_clears_the_wrist(segment_name, discrete_manager_name):
    """The ground truth: no state along the segment brings the stick within the bound."""
    segment = SEGMENTS[segment_name]()
    manager = activate_manager(segment.robot.env, discrete_manager_name)
    manager.setDefaultCollisionMargin(TRUTH_CLEARANCE_M[segment_name])
    group = segment.robot.env.getJointGroup(GROUP)

    for s in np.linspace(0.0, 1.0, TRUTH_SAMPLES):
        manager.setCollisionObjectsTransform(
            group.calcFwdKin(segment.start + s * (segment.end - segment.start))
        )
        contacts = ContactResultMap()
        manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))
        near = [
            pair
            for pair in (_link_names(result) for result in contacts.flattenCopyResults())
            if STICK in pair
        ]
        assert not near, f"at {s:.3f} of the segment: {near}"


def _descent_program(segment: Segment) -> MotionProgram:
    names = segment.robot.get_joint_names(GROUP)
    program = (
        MotionProgram(GROUP, tcp_frame=TCP_FRAME, working_frame="base_link")
        .set_joint_names(names)
        .move_to(StateTarget(segment.start, names=names))
    )
    for y in LINE_Y_M:
        program.move_to(CartesianTarget(_tool_down(y, LINE_Z_M), move_type=MoveType.LINEAR))
    return program


def _edge_checked(evaluator: CollisionEvaluatorType):
    move = DescartesDefaultMoveProfileD()
    move.enable_edge_collision = True
    move.edge_collision_check_config.type = evaluator
    return create_descartes_default_profiles(move_profile=move)


def test_descartes_with_one_cast_per_edge(composer, continuous_manager_name):
    segment = _descent()
    activate_manager(segment.robot.env, continuous_manager_name)

    result = composer.plan(
        segment.robot,
        _descent_program(segment),
        pipeline=PIPELINE,
        profiles=_edge_checked(CollisionEvaluatorType.CONTINUOUS),
    )

    if DESCENT_PLANS_WITH_ONE_CAST[continuous_manager_name]:
        goal = CartesianGoal(_tool_down(LINE_Y_M[-1], LINE_Z_M), TCP_FRAME)
        assert_trajectory_valid(segment.robot, result, goal, group=GROUP)
    else:
        assert not result.successful
        assert "DescartesMotionPlannerTask" in result.message
        assert "Failed to build graph" in result.message


def test_descartes_with_short_casts_per_edge(composer, continuous_manager_name):
    """`LVS_CONTINUOUS` casts each edge in short pieces, and every manager plans the descent."""
    segment = _descent()
    activate_manager(segment.robot.env, continuous_manager_name)

    result = composer.plan(
        segment.robot,
        _descent_program(segment),
        pipeline=PIPELINE,
        profiles=_edge_checked(CollisionEvaluatorType.LVS_CONTINUOUS),
    )

    goal = CartesianGoal(_tool_down(LINE_Y_M[-1], LINE_Z_M), TCP_FRAME)
    assert_trajectory_valid(segment.robot, result, goal, group=GROUP)
