"""Nonfinite joint coordinates must be rejected before state and FK queries (#596)."""

import re
from collections.abc import Callable

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics import common, get_tesseract_resource_path
from tesseract_robotics.environment import Environment
from tesseract_robotics.kinematics import JointGroup, KinematicsPluginFactory, numericalJacobian
from tesseract_robotics.planning import Robot, errors
from tesseract_robotics.state_solver import StateSolver

from .test_joint_count import KDL_CONFIG

GROUP = "manipulator"
BASE = "base_link"
TIP = "tool0"
POINT = (0.01, -0.02, 0.1)  # m, in the tip link
NONFINITE = (float("nan"), float("inf"), -float("inf"))

type JointValues = NDArray[np.float64]
type EnvironmentQuery = Callable[[Environment, list[str], JointValues], object]
type SolverQuery = Callable[[StateSolver, list[str], JointValues], object]
type KinematicsQuery = Callable[[JointGroup, JointValues], object]


@pytest.fixture(scope="module")
def robot() -> Robot:
    locator = common.GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    return Robot.from_tesseract_support("abb_irb2400", locator)


def _joint_map(names: list[str], q: JointValues) -> dict[str, float]:
    return dict(zip(names, map(float, q), strict=True))


def _batch_with_middle_row(q: JointValues) -> JointValues:
    return np.stack((np.zeros_like(q), q, np.full_like(q, 0.2)))


def _assert_rejected(
    query: Callable[[], object], method: str, joint: str, *, batch: bool = False
) -> None:
    row = "row 1: " if batch else ""
    message = f"{method}: {row}joint '{joint}' must be finite"
    with pytest.raises(common.NonFiniteJointValueError, match=f"^{re.escape(message)}$"):
        query()


@pytest.mark.parametrize("value", NONFINITE)
@pytest.mark.parametrize("axis", range(6))
def test_check_joint_limits_rejects_nonfinite_on_every_axis(
    robot: Robot, axis: int, value: float
) -> None:
    group = robot.env.getJointGroup(GROUP)
    q = np.zeros(group.numJoints())
    assert group.checkJoints(q)
    q[axis] = value
    assert group.checkJoints(q) is False


@pytest.mark.parametrize("waist", (0.0, 0.4))
@pytest.mark.parametrize("value", NONFINITE)
@pytest.mark.parametrize(
    ("method", "query"),
    [
        pytest.param("getState", lambda e, n, q: e.getState(_joint_map(n, q)), id="map"),
        pytest.param("getState", lambda e, n, q: e.getState(n, q), id="named-vector"),
        pytest.param("getLinkTransforms", lambda e, n, q: e.getLinkTransforms(n, q), id="poses"),
        pytest.param(
            "link_transforms_batch",
            lambda e, n, q: e.link_transforms_batch(n, _batch_with_middle_row(q), [TIP]),
            id="batch",
        ),
    ],
)
def test_environment_rejects_complete_nonfinite_row(
    robot: Robot, waist: float, value: float, method: str, query: EnvironmentQuery
) -> None:
    env = robot.env
    names = [joint.name() for joint in env.getJointGroup(GROUP).getJointIds()]
    q = np.zeros(len(names))
    q[0] = waist
    env.setState(names, q)
    before = env.getState()
    q[0] = value
    try:
        _assert_rejected(
            lambda: query(env, names, q), method, names[0], batch=method == "link_transforms_batch"
        )
    finally:
        after = env.getState()
        assert after == before
        np.testing.assert_array_equal(
            after.link_transforms[TIP].matrix, before.link_transforms[TIP].matrix
        )


@pytest.mark.parametrize("value", NONFINITE)
@pytest.mark.parametrize(
    ("method", "query"),
    [
        ("getState", lambda s, n, q: s.getState(_joint_map(n, q))),
        ("getState", lambda s, n, q: s.getState(n, q)),
        ("getState", lambda s, n, q: s.getState(q)),
        ("getLinkTransforms", lambda s, n, q: s.getLinkTransforms(n, q)),
        ("getJacobian", lambda s, n, q: s.getJacobian(n, q, TIP)),
        ("getJacobian", lambda s, n, q: s.getJacobian(q, TIP)),
    ],
    ids=(
        "state-map",
        "state-named",
        "state-ordered",
        "poses",
        "jacobian-named",
        "jacobian-ordered",
    ),
)
def test_state_solver_rejects_nonfinite_queries(
    robot: Robot, method: str, query: SolverQuery, value: float
) -> None:
    solver = robot.env.getStateSolver()
    names = [joint.name() for joint in solver.getActiveJointIds()]
    q = np.zeros(len(names))
    q[-1] = value
    before = solver.getState()
    try:
        _assert_rejected(lambda: query(solver, names, q), method, names[-1])
    finally:
        assert solver.getState() == before


@pytest.mark.parametrize("value", NONFINITE)
@pytest.mark.parametrize(
    ("method", "query"),
    [
        ("calcFwdKin", lambda group, q: group.calcFwdKin(q)),
        ("calcFwdKin_each", lambda group, q: group.calcFwdKin_each(q, [TIP])),
        (
            "numericalJacobian",
            lambda group, q: numericalJacobian(common.Isometry3d(), group, q, TIP, POINT),
        ),
        (
            "numericalJacobian",
            lambda group, q: numericalJacobian(
                group, q, BASE, common.Isometry3d(), TIP, common.Isometry3d()
            ),
        ),
    ],
    ids=("fk", "fk-batch", "numerical", "numerical-relative"),
)
def test_group_rejects_nonfinite_fk_and_numerical_jacobian(
    robot: Robot, method: str, query: KinematicsQuery, value: float
) -> None:
    group = robot.env.getJointGroup(GROUP)
    q = np.zeros(group.numJoints())
    q[-1] = value
    batch = method.endswith("_each")
    values = _batch_with_middle_row(q) if batch else q
    _assert_rejected(
        lambda: query(group, values), method, group.getJointIds()[-1].name(), batch=batch
    )


@pytest.mark.parametrize(
    ("method", "query"),
    [
        ("calcJacobian", lambda g, q: g.calcJacobian(q, TIP)),
        ("calcJacobian", lambda g, q: g.calcJacobian(q, TIP, POINT)),
        ("calcJacobian", lambda g, q: g.calcJacobian(q, BASE, TIP)),
        ("calcJacobian", lambda g, q: g.calcJacobian(q, BASE, TIP, POINT)),
        ("calcJacobian_each", lambda g, q: g.calcJacobian_each(q, TIP)),
        ("calcJacobian_each", lambda g, q: g.calcJacobian_each(q, TIP, POINT)),
        ("calcJacobian_each", lambda g, q: g.calcJacobian_each(q, BASE, TIP)),
        ("calcJacobian_each", lambda g, q: g.calcJacobian_each(q, BASE, TIP, POINT)),
    ],
    ids=(
        "link",
        "point",
        "base",
        "base-point",
        "batch-link",
        "batch-point",
        "batch-base",
        "batch-base-point",
    ),
)
def test_group_jacobian_overloads_reject_nonfinite(
    robot: Robot, method: str, query: KinematicsQuery
) -> None:
    group = robot.env.getJointGroup(GROUP)
    q = np.zeros(group.numJoints())
    q[1] = float("nan")
    batch = method.endswith("_each")
    values = _batch_with_middle_row(q) if batch else q
    _assert_rejected(
        lambda: query(group, values),
        method,
        group.getJointIds()[1].name(),
        batch=batch,
    )


def test_robot_fk_raises_the_public_planning_error(robot: Robot) -> None:
    group = robot.env.getJointGroup(GROUP)
    q = np.zeros(group.numJoints())
    q[0] = float("inf")
    with pytest.raises(errors.NonFiniteJointValueError, match=group.getJointIds()[0].name()):
        robot.fk(GROUP, q, TIP)
    assert errors.NonFiniteJointValueError is common.NonFiniteJointValueError
    assert issubclass(common.NonFiniteJointValueError, ValueError)


@pytest.mark.parametrize("method", ("calcFwdKin", "calcJacobian", "numericalJacobian"))
def test_forward_solver_rejects_nonfinite(robot: Robot, method: str) -> None:
    env = robot.env
    factory = KinematicsPluginFactory(KDL_CONFIG, robot.locator)
    forward = factory.createFwdKin(GROUP, "KDLFwdKinChain", env.getSceneGraph(), env.getState())
    assert forward is not None
    q = np.zeros(forward.numJoints())
    q[0] = float("inf")
    joint = forward.getJointIds()[0].name()
    if method == "calcFwdKin":
        _assert_rejected(lambda: forward.calcFwdKin(q), method, joint)
    elif method == "calcJacobian":
        _assert_rejected(lambda: forward.calcJacobian(q, TIP), method, joint)
    else:
        _assert_rejected(
            lambda: numericalJacobian(common.Isometry3d(), forward, q, TIP, POINT), method, joint
        )


@pytest.mark.parametrize("waist", (0.0, 0.4))
def test_valid_complete_and_partial_environment_queries(robot: Robot, waist: float) -> None:
    env = robot.env
    group = env.getJointGroup(GROUP)
    names = [joint.name() for joint in group.getJointIds()]
    stored = np.zeros(len(names))
    stored[0] = waist
    env.setState(names, stored)
    before = env.getState()
    complete = np.vstack((np.zeros_like(stored), np.linspace(0.1, 0.2, len(names))))
    partial = complete[:, 1:]
    batch = env.link_transforms_batch(names[::-1], complete[:, ::-1], [TIP])
    partial_batch = env.link_transforms_batch(names[1:], partial, [TIP])
    group_batch = group.calcFwdKin_each(complete, [TIP])

    for i, q in enumerate(complete):
        expected = env.getState(names, q).link_transforms[TIP].matrix
        assert np.isfinite(expected).all()
        np.testing.assert_array_equal(batch[i, 0], expected)
        np.testing.assert_array_equal(
            env.getState(_joint_map(names, q)).link_transforms[TIP].matrix, expected
        )
        np.testing.assert_array_equal(env.getLinkTransforms(names, q)[TIP].matrix, expected)
        np.testing.assert_array_equal(group_batch[i, 0], group.calcFwdKin(q)[TIP].matrix)

        filled = q.copy()
        filled[0] = waist
        expected_partial = env.getState(names, filled).link_transforms[TIP].matrix
        assert np.isfinite(expected_partial).all()
        if q[0] != waist:
            assert not np.array_equal(expected_partial, expected)
        np.testing.assert_array_equal(partial_batch[i, 0], expected_partial)
        np.testing.assert_array_equal(
            env.getState(_joint_map(names[1:], partial[i])).link_transforms[TIP].matrix,
            expected_partial,
        )
        np.testing.assert_array_equal(
            env.getState(names[1:], partial[i]).link_transforms[TIP].matrix, expected_partial
        )

    assert env.getState() == before
