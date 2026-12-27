"""Connected casts on an arc and on a slide with a rotating tool (#585)."""

from dataclasses import replace
from math import ceil
from typing import Literal, cast

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import (
    CollisionEvaluatorType,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
)
from tesseract_robotics.command_language import (
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionType,
    StateWaypoint,
    StateWaypointPoly,
)
from tesseract_robotics.common import CollisionMarginData, GeneralResourceLocator
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning import Robot, TaskComposer, errors
from tesseract_robotics.planning.collision import Metres, WorldPoint
from tesseract_robotics.planning.composer import TrajectoryPoint
from tesseract_robotics.planning.path_contacts import (
    InvalidPathSettingsError,
    PathContact,
    Radians,
    TrajectoryTooShortError,
)

from ..contact_manager_backends import activate_manager
from ..tesseract_environment.test_revolute_arc import (
    COARSE_STEP,
    DISTANCE_TOL,
    FINE_STEP,
    HALF_SWING,
    RADIUS,
    _arm,
)
from .test_robot_contacts import SRDF_WITHOUT_PLUGINS, spheres_environment

ZERO = Metres(0.0)
GAP = Metres(0.0005)
SLIDE_STEP = Metres(0.25)
TURN_STEP = Radians(0.125)


@pytest.mark.parametrize("inner", [False, True])
def test_arc_and_chord_disagree_in_both_directions(
    continuous_manager_name: str, inner: bool
) -> None:
    # _arm places the stop at lever + 2 radii + offset. Inside the arc, leave
    # a real gap that the inward chord closes. Outside it, do the opposite.
    offset = -4 * RADIUS - GAP if inner else -GAP
    robot = _arm(Metres(1.0), Metres(offset))
    activate_manager(robot.env, continuous_manager_name)
    points = [TrajectoryPoint(["pivot"], np.array([q])) for q in (-HALF_SWING, HALF_SWING)]
    assert all(not robot.contacts(p.as_dict()) for p in points)
    assert bool(robot.contacts({"pivot": 0.0})) == (not inner)

    for step in (COARSE_STEP, FINE_STEP):
        report = robot.contacts_along(
            points, max_revolute_step=Radians(step), max_prismatic_step=SLIDE_STEP, margin=ZERO
        )
        assert report.manager == continuous_manager_name
        assert report.evaluator == CollisionEvaluatorType.CONTINUOUS
        assert report.interpolation == "linear"
        assert report.max_revolute_step == Radians(step)
        assert report.max_prismatic_step == SLIDE_STEP
        assert report.margin == ZERO
        assert report.subdivisions == (ceil(2 * HALF_SWING / step),)
        expect_contact = step == COARSE_STEP if inner else step == FINE_STEP
        assert bool(report.contacts) == expect_contact
        if report.contacts:
            hit = min(report.contacts, key=lambda h: h.contact.distance)
            assert hit.segment == 0 and hit.begin <= 0.5 <= hit.end
            assert (hit.contact.link_a, hit.contact.link_b) == ("ball", "stop")
            assert hit.cast_a is not None and hit.cast_b is None
            if not inner:
                assert hit.contact.distance == pytest.approx(-GAP, rel=0, abs=DISTANCE_TOL)


def _slide() -> Robot:
    urdf = """<robot name="slide" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">
      <link name="world"/><link name="carriage"/>
      <link name="tool"><collision><geometry><sphere radius="0.05"/></geometry></collision></link>
      <link name="anvil"><collision><geometry><sphere radius="0.05"/></geometry></collision></link>
      <joint name="x" type="prismatic">
        <parent link="world"/><child link="carriage"/><origin xyz="2 1 0"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" velocity="1" effort="1"/>
      </joint>
      <joint name="roll" type="continuous">
        <parent link="carriage"/><child link="tool"/><axis xyz="1 0 0"/>
        <limit velocity="1" effort="1"/>
      </joint>
      <joint name="mount" type="fixed">
        <parent link="world"/><child link="anvil"/><origin xyz="1.8125 1.0995 0"/>
      </joint>
    </robot>"""
    srdf = """<robot name="slide">
      <contact_managers_plugin_config filename="package://tesseract/support/urdf/contact_manager_plugins.yaml"/>
    </robot>"""
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    env = Environment()
    assert env.init(urdf, srdf, locator)
    return Robot.build(env, locator)


# Sphere witness budget from test_cast_backends_agree, scaled by the slide
# interval for the dimensionless cast parameter and by radius for the normal.
POINT_TOL_M = Metres(1e-5)
CAST_TOL = POINT_TOL_M / SLIDE_STEP
NORMAL_TOL = POINT_TOL_M / 0.05


def _check_slide(hit: PathContact, robot: Robot) -> None:
    # Independent native cast over the middle of the outward slide.
    assert (hit.segment, hit.begin, hit.end) == (1, 0.5, 0.75)
    env = robot.env
    manager = env.getContinuousContactManager()
    manager.setActiveCollisionObjects(env.getActiveLinkIds())
    manager.setCollisionMarginData(CollisionMarginData(ZERO))
    manager.setCollisionObjectsTransform(
        env.getState(["x", "roll"], [-0.25, 0.5]).link_transforms,
        env.getState(["x", "roll"], [0.0, 0.5625]).link_transforms,
    )
    results = ContactResultMap()
    manager.contactTest(results, ContactRequest(ContactTestType.ALL))
    native_contacts = results.flattenCopyResults()
    assert len(native_contacts) == 1
    raw = native_contacts[0]
    a = [link.name() for link in raw.link_ids].index("anvil")
    b = 1 - a
    contact = hit.contact
    assert (contact.link_a, contact.link_b) == ("anvil", "tool")
    assert contact.distance == pytest.approx(raw.distance, rel=0, abs=DISTANCE_TOL)
    assert contact.distance == pytest.approx(-GAP, rel=0, abs=DISTANCE_TOL)
    assert hit.cast_a is None
    assert hit.cast_b == pytest.approx(raw.cc_time[b], rel=0, abs=CAST_TOL)
    assert hit.cast_b == pytest.approx(0.25, rel=0, abs=CAST_TOL)
    for point, slot, y in ((contact.point_a, a, 1.0495), (contact.point_b, b, 1.05)):
        assert point.flags.owndata
        np.testing.assert_allclose(point, raw.nearest_points[slot], rtol=0, atol=POINT_TOL_M)
        np.testing.assert_allclose(point, [1.8125, y, 0], rtol=0, atol=POINT_TOL_M)
    assert contact.normal.flags.owndata
    np.testing.assert_allclose(contact.normal, [0, -1, 0], rtol=0, atol=NORMAL_TOL)


def test_nested_slide_out_and_back(continuous_manager_name: str) -> None:
    robot = _slide()
    activate_manager(robot.env, continuous_manager_name)

    def move(names: list[str], values: list[float]) -> MoveInstruction:
        waypoint = StateWaypointPoly(StateWaypoint(names, values))
        return MoveInstruction(waypoint, MoveInstructionType.FREESPACE)

    child = CompositeInstruction()
    child.push_back(move(["roll", "x"], [0.625, 0.25]))
    path = CompositeInstruction()
    path.push_back(move(["x", "roll"], [-0.75, 0.0]))
    path.push_back(move(["x", "roll"], [-0.75, 0.375]))
    path.push_back(child)
    path.push_back(move(["x", "roll"], [-0.75, 0.375]))
    points = TaskComposer.from_config(num_threads=1)._extract_trajectory(path)
    original = [p.as_dict() for p in points]
    assert all(not robot.contacts(state) for state in original)
    before = robot.env.getState().joints
    report = robot.contacts_along(
        points, max_revolute_step=TURN_STEP, max_prismatic_step=SLIDE_STEP, margin=ZERO
    )
    assert report.subdivisions == (3, 4, 4)
    outward, back = report.contacts
    _check_slide(outward, robot)
    assert (back.segment, back.begin, back.end) == (2, 0.25, 0.5)
    assert back.cast_b == pytest.approx(0.75, rel=0, abs=CAST_TOL)
    assert robot.env.getState().joints == before
    assert [p.as_dict() for p in points] == original
    assert points[2].joint_names == ["roll", "x"]
    with pytest.raises(AssertionError):
        _check_slide(replace(outward, segment=0), robot)
    with pytest.raises(AssertionError):
        _check_slide(
            replace(outward, contact=replace(outward.contact, point_a=WorldPoint(np.zeros(3)))),
            robot,
        )


def test_explicit_margin_on_stationary_segment(continuous_manager_name: str) -> None:
    robot = _arm(Metres(1.0), GAP)
    activate_manager(robot.env, continuous_manager_name)
    margin = Metres(2 * GAP)
    robot.set_collision_margin(margin)
    point = TrajectoryPoint(["pivot"], np.zeros(1))
    for distance in (ZERO, margin):
        report = robot.contacts_along(
            [point, point],
            max_revolute_step=TURN_STEP,
            max_prismatic_step=SLIDE_STEP,
            margin=distance,
        )
        assert report.subdivisions == (1,)
        assert report.margin == distance
        if distance == ZERO:
            assert report.contacts == ()
        else:
            (hit,) = report.contacts
            assert hit.contact.distance == pytest.approx(GAP, rel=0, abs=DISTANCE_TOL)
    scene = robot.env.getContinuousContactManager().getCollisionMarginData()
    assert scene.getDefaultCollisionMargin() == margin


def test_reject_short_incomplete_or_invalid_paths() -> None:
    robot = _slide()
    p = TrajectoryPoint(["x", "roll"], np.zeros(2))

    def check(points: list[TrajectoryPoint]) -> None:
        robot.contacts_along(
            points, max_revolute_step=TURN_STEP, max_prismatic_step=SLIDE_STEP, margin=ZERO
        )

    for size in (0, 1):
        with pytest.raises(TrajectoryTooShortError):
            check([p] * size)
    with pytest.raises(errors.JointCountMismatchError):
        check([p, TrajectoryPoint(["x"], np.zeros(1))])
    with pytest.raises(errors.DuplicateJointError):
        check([p, TrajectoryPoint(["x", "x"], np.zeros(2))])
    with pytest.raises(errors.JointNotFoundError):
        check([p, TrajectoryPoint(["x", "mount"], np.zeros(2))])
    with pytest.raises(errors.JointCountMismatchError):
        check([p, replace(p, positions=np.zeros((1, 2)))])
    with pytest.raises(errors.NonFiniteJointValueError):
        check([p, TrajectoryPoint(p.joint_names, np.array([0.0, np.nan]))])
    with pytest.raises(errors.JointValueTypeError):
        check([p, TrajectoryPoint(p.joint_names, np.array([True, False]))])
    with pytest.raises(errors.JointValueTypeError, match="masked"):
        check([p, TrajectoryPoint(p.joint_names, np.ma.array([0.0, 0.5], mask=[False, True]))])


def test_missing_manager_cannot_look_clear() -> None:
    env, locator = spheres_environment(SRDF_WITHOUT_PLUGINS)
    p = TrajectoryPoint(["slide"], np.zeros(1))
    with pytest.raises(errors.NoContactManagerError):
        Robot.build(env, locator).contacts_along(
            [p, p], max_revolute_step=TURN_STEP, max_prismatic_step=SLIDE_STEP, margin=ZERO
        )


def test_invalid_settings() -> None:
    robot = _slide()
    p = TrajectoryPoint(["x", "roll"], np.zeros(2))
    with pytest.raises(InvalidPathSettingsError, match="interpolation"):
        robot.contacts_along(
            [p, p],
            max_revolute_step=TURN_STEP,
            max_prismatic_step=SLIDE_STEP,
            margin=ZERO,
            interpolation=cast(Literal["linear"], "cubic"),
        )
    with pytest.raises(InvalidPathSettingsError, match="evaluator"):
        robot.contacts_along(
            [p, p],
            max_revolute_step=TURN_STEP,
            max_prismatic_step=SLIDE_STEP,
            margin=ZERO,
            evaluator=CollisionEvaluatorType.DISCRETE,
        )
    for turn, slide, margin in [(0, 1, 0), (1, np.inf, 0), (1, 1, -1), (1, 1, np.nan)]:
        with pytest.raises(InvalidPathSettingsError):
            robot.contacts_along(
                [p, p],
                max_revolute_step=Radians(turn),
                max_prismatic_step=Metres(slide),
                margin=Metres(margin),
            )
