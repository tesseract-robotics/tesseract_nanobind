"""Independent joint-state contact queries (#584)."""

from __future__ import annotations

from typing import Any, NoReturn

import numpy as np
import pytest

from tesseract_robotics.collision import DiscreteContactManager, ThreadCountError
from tesseract_robotics.common import JointId
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning import (
    Contact,
    Pose,
    Robot,
    create_fixed_joint,
    create_obstacle,
    sphere,
)
from tesseract_robotics.planning.errors import (
    DuplicateJointError,
    JointCountMismatchError,
    JointNamesTypeError,
    JointNotFoundError,
    JointValueTypeError,
    NonFiniteJointValueError,
)

from ..contact_manager_backends import BULLET_DISCRETE_BVH, BULLET_DISCRETE_SIMPLE
from .test_robot_contacts import (
    BULLET_DISTANCE_TOL,
    FCL_DISTANCE_TOL,
    FCL_WITNESS_TOL,
    active_plugin,
)
from .test_robot_contacts import robot as robot
from .test_robot_contacts import spheres as spheres

# Metres along the slide. The sphere at 1 m lies between the two free states.
FREE_BEFORE, HIT, FREE_AFTER = 0.0, 0.7, 1.8
SLIDE = ["slide"]
# The native batch runs inline below 64 rows. This supplies work for four workers.
PARALLEL_REPEATS = 32
WORKERS = 4


def _assert_same_contacts(
    actual: tuple[Contact, ...], expected: tuple[Contact, ...], plugin: str
) -> None:
    bullet = plugin in (BULLET_DISCRETE_BVH, BULLET_DISCRETE_SIMPLE)
    distance_tol = BULLET_DISTANCE_TOL if bullet else FCL_DISTANCE_TOL
    witness_tol = BULLET_DISTANCE_TOL if bullet else FCL_WITNESS_TOL
    for got, want in zip(actual, expected, strict=True):
        assert (got.link_a, got.link_b) == (want.link_a, want.link_b)
        assert got.distance == pytest.approx(want.distance, abs=distance_tol)
        for value, reference in (
            (got.point_a, want.point_a),
            (got.point_b, want.point_b),
            (got.normal, want.normal),
        ):
            np.testing.assert_allclose(value, reference, rtol=0, atol=witness_tol)


def test_independent_rows_against_spheres_and_scalar_contacts(spheres: Robot) -> None:
    spheres.set_collision_margin(0.0)
    q = np.array([[FREE_BEFORE], [HIT], [FREE_AFTER], [HIT]])
    before = spheres.env.getState()
    rows = spheres.contacts_each(q, joint_names=SLIDE)
    assert [len(row) for row in rows] == [0, 1, 0, 1]
    assert spheres.contacts_each(q[[0, 2]], joint_names=SLIDE) == ((), ())
    assert spheres.contacts_each(q[:0], joint_names=SLIDE) == ()
    assert spheres.contacts_each([], joint_names=SLIDE) == ()

    plugin = active_plugin(spheres.env)
    scalar = [spheres.contacts(row, SLIDE) for row in q]
    for got, want in zip(rows, scalar, strict=True):
        _assert_same_contacts(got, want, plugin)
    parallel = spheres.contacts_each(
        np.tile(q, (PARALLEL_REPEATS, 1)), joint_names=SLIDE, threads=WORKERS
    )
    for got, want in zip(parallel, scalar * PARALLEL_REPEATS, strict=True):
        _assert_same_contacts(got, want, plugin)

    # The fixture has radii 0.2 m and 0.3 m.
    for index in (1, 3):
        (hit,) = rows[index]
        assert (hit.link_a, hit.link_b) == ("fixed_ball", "moving_ball")
        assert hit.distance == pytest.approx(-0.2, abs=FCL_DISTANCE_TOL)

    # The separated pair has analytically known world-frame witnesses. In penetration, FCL
    # reports its backend witnesses, as checked against the scalar query above.
    spheres.set_collision_margin(0.2)
    (near,) = spheres.contacts_each([[0.4]], joint_names=SLIDE)[0]
    assert near.distance == pytest.approx(0.1, abs=FCL_DISTANCE_TOL)
    for witness, expected in (
        (near.point_a, [0.8, 0.0, 0.0]),
        (near.point_b, [0.7, 0.0, 0.0]),
        (near.normal, [-1.0, 0.0, 0.0]),
    ):
        np.testing.assert_allclose(witness, expected, rtol=0, atol=FCL_DISTANCE_TOL)

    after = spheres.env.getState()
    assert after.joints == before.joints
    for name in before.link_transforms:
        np.testing.assert_array_equal(
            after.link_transforms[name].matrix, before.link_transforms[name].matrix
        )

    point = rows[3][0].point_a.copy()
    rows[1][0].point_a[:] = 0.0
    np.testing.assert_array_equal(rows[3][0].point_a, point)


def test_columns_follow_names_and_omitted_joints_follow_the_scene(robot: Robot) -> None:
    names = ["joint_1", "joint_2"]
    q = np.array([[0.0, 0.0], [1.5, 0.04], [0.02, -0.07]])
    plugin = active_plugin(robot.env)
    for current in (0.0, 0.03):
        robot.set_joints({"joint_3": current})
        scalar = [robot.contacts(row, names) for row in q]
        assert any(scalar)
        permuted = robot.contacts_each(q[:, ::-1], joint_names=[JointId(n) for n in names[::-1]])
        for rows in (robot.contacts_each(q, joint_names=names), permuted):
            for got, want in zip(rows, scalar, strict=True):
                _assert_same_contacts(got, want, plugin)
        assert robot.get_state()["joint_3"] == current


def test_batch_sees_edits_to_the_scene(spheres: Robot, monkeypatch: pytest.MonkeyPatch) -> None:
    spheres.set_collision_margin(0.0)
    assert len(spheres.contacts_each([[HIT]], joint_names=SLIDE)[0]) == 1
    assert spheres.contacts_each([[0.4]], joint_names=SLIDE) == ((),)

    spheres.set_collision_margin(0.2)
    assert len(spheres.contacts_each([[0.4]], joint_names=SLIDE)[0]) == 1
    spheres.add_allowed_collision("fixed_ball", "moving_ball")
    assert spheres.contacts_each([[HIT]], joint_names=SLIDE) == ((),)

    create_obstacle(spheres, "extra", sphere(0.2), Pose.from_xyz(1, 0, 0), parent_link="world")
    assert spheres.contacts_each([[HIT]], joint_names=SLIDE)[0][0].link_a == "extra"
    spheres.move_link(create_fixed_joint("extra_moved", "world", "extra", Pose.from_xyz(3, 0, 0)))
    assert spheres.contacts_each([[HIT]], joint_names=SLIDE) == ((),)
    spheres.move_link(create_fixed_joint("extra_back", "world", "extra", Pose.from_xyz(1, 0, 0)))
    assert len(spheres.contacts_each([[HIT]], joint_names=SLIDE)[0]) == 1
    spheres.remove_link("extra")
    assert spheres.contacts_each([[HIT]], joint_names=SLIDE) == ((),)
    other = (
        BULLET_DISCRETE_BVH
        if active_plugin(spheres.env) != BULLET_DISCRETE_BVH
        else BULLET_DISCRETE_SIMPLE
    )
    previous = spheres.env.getDiscreteContactManager()
    assert spheres.env.setActiveDiscreteContactManager(other)
    current = spheres.env.getDiscreteContactManager()
    assert previous is not None and current is not None
    assert previous.getName() != current.getName()
    checked: list[str] = []
    native = DiscreteContactManager.contactTest_each

    def observe(manager: DiscreteContactManager, *args: Any, **kwargs: Any) -> Any:
        checked.append(manager.getName())
        return native(manager, *args, **kwargs)

    monkeypatch.setattr(DiscreteContactManager, "contactTest_each", observe)
    assert spheres.contacts_each([[HIT]], joint_names=SLIDE) == ((),)
    assert checked == [current.getName()]


@pytest.mark.parametrize(
    ("q", "names", "error", "match"),
    [
        ([[0.0]], "slide", JointNamesTypeError, "sequence"),
        ([[0.0]], [10], JointNamesTypeError, "10"),
        ([[0.0]], ["missing"], JointNotFoundError, "missing"),
        (np.empty((0, 1)), ["missing"], JointNotFoundError, "missing"),
        ([[0.0, 0.0]], ["slide", JointId("slide")], DuplicateJointError, "slide"),
        ([[0.0, 0.0]], SLIDE, JointCountMismatchError, "shape"),
        ([0.0, 1.0], SLIDE, JointCountMismatchError, "shape"),
        ([[0.0], [0.0, 1.0]], SLIDE, JointCountMismatchError, "shape"),
        ([[0.0], [True]], SLIDE, JointValueTypeError, "row 1.*slide"),
        ([[0.0], [np.bool_(True)]], SLIDE, JointValueTypeError, "row 1.*slide"),
        (np.array([[True]]), SLIDE, JointValueTypeError, "bool"),
        (np.ma.array([[0.0], [HIT]], mask=[[False], [True]]), SLIDE, JointValueTypeError, "masked"),
        ([np.array([0.0]), np.ma.array([HIT], mask=True)], SLIDE, JointValueTypeError, "masked"),
        ([[0.0], [np.ma.array(HIT, mask=True)]], SLIDE, JointValueTypeError, "masked"),
        ([["0.0"]], SLIDE, JointValueTypeError, "row 0.*slide"),
        ([[0.0], [np.inf]], SLIDE, NonFiniteJointValueError, "row 1.*slide"),
        (np.array([[0.0], [np.nan]]), SLIDE, NonFiniteJointValueError, "row 1.*slide"),
    ],
)
def test_bad_batch_is_rejected_before_fk(
    spheres: Robot,
    monkeypatch: pytest.MonkeyPatch,
    q: Any,
    names: Any,
    error: type[Exception],
    match: str,
) -> None:
    def unexpected_fk(*_args: object, **_kwargs: object) -> NoReturn:
        pytest.fail("invalid inputs reached FK")

    monkeypatch.setattr(Environment, "link_transforms_batch", unexpected_fk)
    with pytest.raises(error, match=match):
        spheres.contacts_each(q, joint_names=names)


def test_empty_joint_rows_use_the_current_state(spheres: Robot) -> None:
    spheres.set_joints({"slide": HIT})
    expected = spheres.contacts()
    rows = spheres.contacts_each([[], []], joint_names=[])
    for row, want in zip(rows, (expected, expected), strict=True):
        _assert_same_contacts(row, want, active_plugin(spheres.env))
    with pytest.raises(ThreadCountError, match="threads"):
        spheres.contacts_each([[HIT]], joint_names=SLIDE, threads=0)


def test_nonfinite_current_joint_can_only_be_used_with_an_override(spheres: Robot) -> None:
    spheres.env.setState(SLIDE, [np.nan])
    with pytest.raises(NonFiniteJointValueError, match="slide"):
        spheres.contacts_each([[]], joint_names=[])
    row = spheres.contacts_each([[HIT]], joint_names=SLIDE)[0]
    _assert_same_contacts(row, spheres.contacts({"slide": HIT}), active_plugin(spheres.env))
    assert np.isnan(spheres.get_state()["slide"])
