"""PyTrajectoryConstraint and the differential-drive rules in trajopt_ifopt.python_constraints.

Each rule's Jacobian is checked against trajopt's own calcNumericalConstraintGradient over the
whole problem, with the base joints in the middle of an arm's, so the column placement is
checked too. The values are checked on motions with a known answer (an arc, a sideways step, a
spin on the spot, a start from rest), and a TrajOpt solve has to drive a base without slipping.
"""

from __future__ import annotations

import numpy as np
import pytest

from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics import trajopt_sqp as tsqp
from tesseract_robotics.trajopt_ifopt.python_constraints import (
    BaseJointNotFoundError,
    DiffDriveAcceleration,
    DiffDriveNoSlip,
    DiffDriveWheelSpeed,
    JacobianShapeError,
    PyTrajectoryConstraint,
    StencilShapeError,
    ValueShapeError,
    VarSizeMismatchError,
    WaypointCountError,
)

# a forward difference of step 1e-7 on smooth functions agrees to about 1e-5; the acceleration
# rows divide by dt^2 = 0.04, so theirs agree to about 1e-3
JAC_ATOL = 1e-3
# the base joints between two arm joints, to check the rules find their columns by name
JOINTS = ["joint_1", "base_x", "joint_2", "base_y", "base_theta"]
BASE = [1, 3, 4]
# time step [s], track width [m], wheel speed [m/s], accelerations [m/s^2, rad/s^2]
DT = 0.2
TRACK = 0.5
WHEEL_SPEED = 1.0
ACCEL = 0.8
YAW_ACCEL = 2.0
# joint bounds wide enough for every test trajectory
LIMIT = 10.0


def _nodes(base_rows, arm=None):
    """Nodes over JOINTS with the base at `base_rows` (x, y, yaw) and the arm at `arm`."""
    base_rows = np.asarray(base_rows, float)
    states = np.zeros((len(base_rows), len(JOINTS)))
    states[:, BASE] = base_rows
    if arm is not None:
        states[:, [0, 2]] = arm
    limits = np.tile([-LIMIT, LIMIT], (len(JOINTS), 1))
    return ti.createNodesVariables("trajectory", JOINTS, list(states), ti.toBounds(limits))


def _vars(nodes):
    return [node.getVar("joints") for node in nodes.getNodes()]


def _rules(vars_):
    return {
        "no_slip": DiffDriveNoSlip(vars_),
        "wheel_speed": DiffDriveWheelSpeed(vars_, TRACK, WHEEL_SPEED, DT),
        "acceleration": DiffDriveAcceleration(vars_, ACCEL, YAW_ACCEL, DT),
        "acceleration_moving": DiffDriveAcceleration(
            vars_, ACCEL, YAW_ACCEL, DT, from_rest=False, to_rest=False
        ),
    }


def _arc(radius, angle, n):
    """`n` base poses on a left arc of `radius` through `angle` from the origin, heading +x."""
    phi = np.linspace(0.0, angle, n)
    return np.column_stack([radius * np.sin(phi), radius * (1 - np.cos(phi)), phi])


RULES = ["no_slip", "wheel_speed", "acceleration", "acceleration_moving"]


@pytest.mark.parametrize("rule", RULES)
def test_jacobian_matches_trajopt_numerical_gradient(rule):
    rng = np.random.default_rng(7)
    base = rng.normal(scale=0.5, size=(6, 3)).cumsum(axis=0)
    nodes = _nodes(base, arm=rng.normal(size=(6, 2)))
    c = _rules(_vars(nodes))[rule]
    c.linkWithVariables(nodes)

    analytic = c.getJacobian().toarray()
    numerical = ti.calcNumericalConstraintGradient(nodes, c, 1e-7).toarray()
    assert analytic.shape == (c.getRows(), 6 * len(JOINTS))
    np.testing.assert_allclose(analytic, numerical, atol=JAC_ATOL)
    # nothing in the arm's columns
    arm_cols = [w * len(JOINTS) + j for w in range(6) for j in (0, 2)]
    assert not analytic[:, arm_cols].any()


@pytest.mark.parametrize("rule", RULES)
def test_sparsity_pattern_does_not_depend_on_the_values(rule):
    # a base standing still zeroes many entries; the pattern holds them as explicit zeros
    still = _nodes(np.zeros((5, 3)))
    moving = _nodes(_arc(1.0, np.pi / 2, 5))
    patterns = []
    for nodes in (still, moving):
        c = _rules(_vars(nodes))[rule]
        c.linkWithVariables(nodes)
        jac = c.getJacobian().tocoo()
        patterns.append(sorted(zip(jac.row.tolist(), jac.col.tolist())))
    assert patterns[0] == patterns[1]


def test_an_arc_does_not_slip():
    nodes = _nodes(_arc(1.5, 2.0, 9))
    c = DiffDriveNoSlip(_vars(nodes))
    c.linkWithVariables(nodes)
    np.testing.assert_allclose(c.getValues(), 0.0, atol=1e-12)


def test_a_sideways_step_slips_by_its_length():
    # heading +x, one step of 0.3 m along +y: slip = dx sin(0) - dy cos(0) = -0.3
    nodes = _nodes([[0.0, 0.0, 0.0], [0.0, 0.3, 0.0]])
    c = DiffDriveNoSlip(_vars(nodes))
    c.linkWithVariables(nodes)
    np.testing.assert_allclose(c.getValues(), [-0.3])


def test_no_slip_rows_are_equalities_unless_toleranced():
    nodes = _nodes(_arc(1.0, 1.0, 4))
    exact = DiffDriveNoSlip(_vars(nodes))
    assert exact.getRows() == 3
    assert all(b.getLower() == 0.0 and b.getUpper() == 0.0 for b in exact.getBounds())
    loose = DiffDriveNoSlip(_vars(nodes), tol=0.01)
    assert loose.getRows() == 6


def test_spinning_on_the_spot_turns_the_wheels_opposite_ways():
    # one step turning 0.2 rad in DT: each rim moves 0.2 * TRACK / 2 in DT, opposite ways
    nodes = _nodes([[1.0, 2.0, 0.5], [1.0, 2.0, 0.7]])
    c = DiffDriveWheelSpeed(_vars(nodes), TRACK, WHEEL_SPEED, DT)
    c.linkWithVariables(nodes)
    rim = 0.2 * TRACK / 2 / DT
    # each value's two one-sided rows: right wheel, then left wheel
    np.testing.assert_allclose(c.getValues(), [rim, rim, -rim, -rim])
    lower, upper = c.getBounds()[:2]
    assert lower.getLower() == -WHEEL_SPEED and upper.getUpper() == WHEEL_SPEED


def test_driving_straight_turns_both_wheels_at_the_base_speed():
    # heading pi/4, 0.1 m per step along it: 0.5 m/s at each rim
    step = 0.1 / np.sqrt(2)
    nodes = _nodes([[0.0, 0.0, np.pi / 4], [step, step, np.pi / 4]])
    c = DiffDriveWheelSpeed(_vars(nodes), TRACK, WHEEL_SPEED, DT)
    c.linkWithVariables(nodes)
    np.testing.assert_allclose(c.getValues(), [0.5] * 4)


def test_a_tight_turn_measures_the_wheels_along_their_arcs():
    # one 1 rad step on a left arc of radius 0.4: the right (outer) rim travels
    # (0.4 + TRACK / 2) * 1 rad, the left (0.4 - TRACK / 2) * 1 rad; the chord is 4% shorter
    radius, turn = 0.4, 1.0
    nodes = _nodes(_arc(radius, turn, 2))
    c = DiffDriveWheelSpeed(_vars(nodes), TRACK, WHEEL_SPEED, DT)
    c.linkWithVariables(nodes)
    right, left = (radius + TRACK / 2) * turn / DT, (radius - TRACK / 2) * turn / DT
    np.testing.assert_allclose(c.getValues(), [right, right, left, left], rtol=1e-12)


@pytest.mark.parametrize("turn", [0.0, 1e-6, -1e-4, 1.999e-3, 2.001e-3, 0.3])
def test_wheel_speed_jacobian_holds_through_small_turns(turn):
    # the arc length switches to its series below a half-turn of 1e-3 rad per step; the
    # Jacobian has to match on either side of the switch and at no turn at all. The series'
    # share is ~1e-4 there, so the check is far tighter than JAC_ATOL.
    base = [[0.0, 0.0, 0.2], [0.10, 0.03, 0.2 + turn], [0.18, 0.09, 0.2 + 2 * turn]]
    nodes = _nodes(base)
    c = DiffDriveWheelSpeed(_vars(nodes), TRACK, WHEEL_SPEED, DT)
    c.linkWithVariables(nodes)
    numerical = ti.calcNumericalConstraintGradient(nodes, c, 1e-7).toarray()
    np.testing.assert_allclose(c.getJacobian().toarray(), numerical, atol=1e-6)


def test_acceleration_from_rest_counts_the_first_step():
    # three steps of 0.02, 0.06, 0.06 m along +x: from rest 0.02 / DT^2, then 0.04 / DT^2,
    # then 0, then the stop -0.06 / DT^2; the yaw rows are all zero
    x = np.cumsum([0.0, 0.02, 0.06, 0.06])
    nodes = _nodes(np.column_stack([x, np.zeros(4), np.zeros(4)]))
    c = DiffDriveAcceleration(_vars(nodes), ACCEL, YAW_ACCEL, DT)
    c.linkWithVariables(nodes)
    forward = np.array([0.02, 0.04, 0.0, -0.06]) / DT**2
    # each value is a range: a lower-bound row, then an upper-bound row
    np.testing.assert_allclose(
        c.getValues(), np.repeat(np.concatenate([forward, np.zeros(4)]), 2), atol=1e-12
    )
    assert c.getRows() == 16


def test_acceleration_without_rest_compares_neighbouring_steps_only():
    x = np.cumsum([0.0, 0.02, 0.06, 0.06])
    nodes = _nodes(np.column_stack([x, np.zeros(4), np.zeros(4)]))
    c = DiffDriveAcceleration(_vars(nodes), ACCEL, YAW_ACCEL, DT, from_rest=False, to_rest=False)
    assert c.getRows() == 2 * 2 * 2


def test_missing_base_joints_raise():
    limits = np.tile([-LIMIT, LIMIT], (2, 1))
    nodes = ti.createNodesVariables(
        "arm", ["joint_1", "joint_2"], [np.zeros(2), np.ones(2)], ti.toBounds(limits)
    )
    with pytest.raises(BaseJointNotFoundError, match="base_x"):
        DiffDriveNoSlip(_vars(nodes))
    assert issubclass(BaseJointNotFoundError, KeyError)


def test_custom_base_joint_names():
    limits = np.tile([-LIMIT, LIMIT], (3, 1))
    nodes = ti.createNodesVariables(
        "base", ["x", "y", "yaw"], [np.zeros(3), np.array([0.0, 0.3, 0.0])], ti.toBounds(limits)
    )
    c = DiffDriveNoSlip(_vars(nodes), base_joints=("x", "y", "yaw"))
    c.linkWithVariables(nodes)
    np.testing.assert_allclose(c.getValues(), [-0.3])


@pytest.mark.parametrize(
    ("make", "needed"),
    [
        (lambda v: DiffDriveNoSlip(v), 2),
        (lambda v: DiffDriveWheelSpeed(v, TRACK, WHEEL_SPEED, DT), 2),
        (lambda v: DiffDriveAcceleration(v, ACCEL, YAW_ACCEL, DT), 2),
        (lambda v: DiffDriveAcceleration(v, ACCEL, YAW_ACCEL, DT, to_rest=False), 2),
        (lambda v: DiffDriveAcceleration(v, ACCEL, YAW_ACCEL, DT, False, False), 3),
    ],
)
def test_too_few_waypoints_raise(make, needed):
    nodes = _nodes(np.zeros((needed - 1, 3)))
    with pytest.raises(WaypointCountError, match=f"at least {needed} waypoints"):
        make(_vars(nodes))
    make(_vars(_nodes(np.zeros((needed, 3)))))


class _Spread(PyTrajectoryConstraint):
    """The first joint's spread over the trajectory: its default Jacobian is numerical."""

    def __init__(self, vars_, **kwargs):
        super().__init__("spread", vars_, [-np.inf], [1.0], **kwargs)

    def f(self, Q):
        return [Q[:, 0].max() - Q[:, 0].min()]


def test_the_default_jacobian_is_a_forward_difference_over_the_trajectory():
    nodes = _nodes(np.zeros((3, 3)), arm=[[0.0, 0.0], [0.5, 0.0], [0.2, 0.0]])
    c = _Spread(_vars(nodes))
    c.linkWithVariables(nodes)
    np.testing.assert_allclose(c.getValues(), [0.5])
    jac = c.getJacobian().toarray()
    numerical = ti.calcNumericalConstraintGradient(nodes, c, 1e-7).toarray()
    np.testing.assert_allclose(jac, numerical, atol=1e-5)
    # the max is waypoint 1's joint_1, the min waypoint 0's
    assert jac[0, len(JOINTS)] == pytest.approx(1.0) and jac[0, 0] == pytest.approx(-1.0)


def test_a_stencil_of_the_wrong_shape_raises():
    vars_ = _vars(_nodes(np.zeros((3, 3))))
    with pytest.raises(StencilShapeError, match=r"expected \(1, 15\)"):
        _Spread(vars_, stencil=np.ones((1, 5), dtype=bool))


class _Steps(PyTrajectoryConstraint):
    """The first joint's steps over three waypoints; `values` / `jac` override `f` / `jacobian`."""

    def __init__(self, vars_, values=None, jac=None):
        super().__init__("steps", vars_, [-np.inf, -np.inf], [1.0, 1.0])
        self._values, self._jac = values, jac

    def f(self, Q):
        return np.diff(Q[:, 0]) if self._values is None else self._values(Q)

    def jacobian(self, Q):
        return super().jacobian(Q) if self._jac is None else self._jac(Q)


def _steps(**kwargs):
    nodes = _nodes(np.zeros((3, 3)), arm=[[0.0, 0.0], [0.5, 0.0], [0.2, 0.0]])
    c = _Steps(_vars(nodes), **kwargs)
    c.linkWithVariables(nodes)
    return nodes, c


def _steps_jac(Q):
    """d diff(Q[:, 0]) / d Q, one axis per waypoint and joint: shape (steps, waypoints, joints)."""
    n, dof = Q.shape
    jac = np.zeros((n - 1, n, dof))
    steps = np.arange(n - 1)
    jac[steps, steps, 0], jac[steps, steps + 1, 0] = -1.0, 1.0
    return jac


def _steps_jac_flat(Q):
    return _steps_jac(Q).reshape(len(Q) - 1, -1)


@pytest.mark.parametrize(
    "jac", [None, _steps_jac_flat, _steps_jac], ids=["default", "flat", "per_waypoint"]
)
def test_a_jacobian_flat_or_per_waypoint_reaches_the_problem(jac):
    nodes, c = _steps(jac=jac)
    np.testing.assert_allclose(c.getValues(), [0.5, -0.3])
    numerical = ti.calcNumericalConstraintGradient(nodes, c, 1e-7).toarray()
    np.testing.assert_allclose(c.getJacobian().toarray(), numerical, atol=1e-5)


@pytest.mark.parametrize(
    ("values", "shape"),
    [
        # one too many
        (lambda Q: np.diff(Q[:, 0])[[0, 1, 1]], r"\(3,\)"),
        # one too few
        (lambda Q: np.diff(Q[:, 0])[:1], r"\(1,\)"),
        # a column, not a row of values
        (lambda Q: np.diff(Q[:, 0]).reshape(2, 1), r"\(2, 1\)"),
        # every joint's steps, not the first joint's
        (lambda Q: np.diff(Q, axis=0), r"\(2, 5\)"),
    ],
    ids=["too_many", "too_few", "column", "every_joint"],
)
def test_values_of_the_wrong_shape_raise(values, shape):
    _, c = _steps(values=values)
    with pytest.raises(
        ValueShapeError, match=rf"steps: f\(Q\) must return shape \(2,\), got {shape}"
    ):
        c.getValues()


@pytest.mark.parametrize(
    ("jac", "shape"),
    [
        # transposed
        (lambda Q: _steps_jac_flat(Q).T, r"\(15, 2\)"),
        # a column short
        (lambda Q: _steps_jac_flat(Q)[:, :14], r"\(2, 14\)"),
        # a row short
        (lambda Q: _steps_jac(Q)[:1], r"\(1, 3, 5\)"),
        # joints before waypoints
        (lambda Q: _steps_jac(Q).transpose(0, 2, 1), r"\(2, 5, 3\)"),
        # an extra axis
        (lambda Q: _steps_jac_flat(Q)[None], r"\(1, 2, 15\)"),
        # raveled
        (lambda Q: _steps_jac(Q).ravel(), r"\(30,\)"),
    ],
    ids=["transposed", "columns", "rows", "joints_first", "extra_axis", "raveled"],
)
def test_a_jacobian_of_the_wrong_shape_raises(jac, shape):
    _, c = _steps(jac=jac)
    with pytest.raises(
        JacobianShapeError,
        match=rf"steps: jacobian\(Q\) must return shape \(2, 15\) or \(2, 3, 5\), got {shape}",
    ):
        c.getJacobian()


@pytest.mark.parametrize("vars_", [[], iter([])], ids=["list", "iterator"])
def test_no_waypoints_raise(vars_):
    with pytest.raises(WaypointCountError, match="spread: a trajectory rule needs at least one"):
        _Spread(vars_)


def test_waypoints_of_different_sizes_raise():
    limits = np.tile([-LIMIT, LIMIT], (len(JOINTS), 1))
    full = ti.createNodesVariables("a", JOINTS, [np.zeros(len(JOINTS))], ti.toBounds(limits))
    short = ti.createNodesVariables("b", JOINTS[:2], [np.zeros(2)], ti.toBounds(limits[:2]))
    with pytest.raises(VarSizeMismatchError, match=r"\[2, 5\]"):
        _Spread(_vars(full) + _vars(short))


def test_solve_drives_a_base_around_a_corner_without_slipping():
    # from the origin heading +x to (1, 1) heading +y, from a straight line in joint space:
    # the seed slides diagonally while it turns; the solve must make it drive
    n = 12
    start, goal = np.array([0.0, 0.0, 0.0]), np.array([1.0, 1.0, np.pi / 2])
    seed = np.linspace(start, goal, n)
    limits = np.tile([-LIMIT, LIMIT], (3, 1))
    names = ["base_x", "base_y", "base_theta"]
    nodes = ti.createNodesVariables("base", names, list(seed), ti.toBounds(limits))
    vars_ = _vars(nodes)
    seed_slip = DiffDriveNoSlip(vars_)
    seed_slip.linkWithVariables(nodes)
    assert np.abs(seed_slip.getValues()).max() > 0.05

    problem = tsqp.TrajOptQPProblem(nodes)
    problem.addConstraintSet(ti.JointPosConstraint(start, vars_[0], np.ones(3), "start"))
    problem.addConstraintSet(ti.JointPosConstraint(goal, vars_[-1], np.ones(3), "goal"))
    problem.addCostSet(
        ti.JointVelConstraint(np.zeros(3), vars_, np.ones(3), "smooth"),
        tsqp.CostPenaltyType.SQUARED,
    )
    no_slip = DiffDriveNoSlip(vars_)
    problem.addConstraintSet(no_slip)
    problem.setup()
    solver = tsqp.TrustRegionSQPSolver(tsqp.OSQPEigenSolver())
    solver.solve(problem)

    assert solver.getStatus() == tsqp.SQPStatus.CONVERGED
    assert np.abs(no_slip.getValues()).max() < 1e-4
    np.testing.assert_allclose(vars_[-1].value(), goal, atol=1e-4)
