"""The fixed-step torque constraint of #553, through TrajOpt's actual solver interface."""

from __future__ import annotations

from unittest.mock import Mock

import numpy as np
import numpy.testing as npt
import pytest
from numpy.typing import NDArray

from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics import trajopt_sqp as tsqp
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.environment import Environment
from tesseract_robotics.time_parameterization import Payload, RigidBodyDynamics
from tesseract_robotics.trajopt_ifopt.python_constraints import (
    InvalidTimeStepError,
    JointOrderError,
    JointTorque,
    JointTorqueLimitError,
    NonFiniteDynamicsError,
    Seconds,
    TrajectoryShapeError,
    VarSizeMismatchError,
    WaypointCountError,
)

# The lift of #553. Each link is a uniform rod with its mass halfway along +x.
LENGTHS_M = (0.5, 0.5, 0.3)
MASSES_KG = (8.0, 5.0, 2.0)
JOINTS = ("j1", "j2", "j3")
LIMITS_NM = np.array([100.0, 60.0, 30.0])
PAYLOAD_KG = 5.0
DT = Seconds(0.1)
STEPS = 31
# The solver's raw constraint violation tolerance, in the units of the row.
SOLVE_TOL = 1e-4
# Central differences on order-one SI inputs balance truncation and roundoff at eps**(1/3).
STEP = np.cbrt(np.finfo(float).eps)
# A few hundred Nm in the numerator cost ~1e-8 Nm per unit in the difference quotient.
PARTIAL_ATOL = 1e-7
# TrajOpt uses a forward difference. Velocity products in torque scale as 1/dt².
FORWARD_STEP = np.sqrt(np.finfo(float).eps)
JAC_ATOL = 1e-4


def _arm(count: int, names: tuple[str, ...], payload_kg: float) -> RigidBodyDynamics:
    links = [
        '<robot name="arm" xmlns:tesseract="http://ros.org/wiki/tesseract" '
        'tesseract:make_convex="false"><link name="base"/>'
    ]
    parent, offset = "base", 0.0
    for i in range(count):
        length, mass = LENGTHS_M[i], MASSES_KG[i]
        inertia = mass * length**2 / 12
        child = f"link{i + 1}"
        links.append(f"""
            <link name="{child}"><inertial>
              <origin xyz="{length / 2} 0 0"/><mass value="{mass}"/>
              <inertia ixx="0.01" iyy="{inertia}" izz="{inertia}" ixy="0" ixz="0" iyz="0"/>
            </inertial></link>
            <joint name="{JOINTS[i]}" type="revolute">
              <parent link="{parent}"/><child link="{child}"/>
              <origin xyz="{offset} 0 0"/><axis xyz="0 1 0"/>
              <limit lower="-3" upper="3" effort="{LIMITS_NM[i]}" velocity="3"/>
            </joint>""")
        parent, offset = child, length
    env = Environment()
    assert env.init("".join(links) + "</robot>", GeneralResourceLocator())
    load = Payload(parent, payload_kg, [offset, 0.0, 0.0])
    return RigidBodyDynamics(env.getSceneGraph(), env.getState(), names, "base", [load])


@pytest.fixture(scope="module")
def arm() -> RigidBodyDynamics:
    return _arm(len(JOINTS), JOINTS, PAYLOAD_KG)


def _nodes(
    positions: NDArray[np.float64], names: tuple[str, ...] = JOINTS
) -> tuple[ti.NodesVariables, list[ti.Var]]:
    nodes = ti.createNodesVariables("arm", names, list(positions), [ti.Bounds(-3, 3)] * len(names))
    return nodes, [node.getVar("joints") for node in nodes.getNodes()]


def test_pendulum_torque_and_three_point_jacobian() -> None:
    """A point payload at the rod tip adds both gravity and rotational inertia."""
    model = _arm(1, JOINTS[:1], PAYLOAD_KG)
    angles = np.array([0.2, 0.4, 0.55])
    nodes, joints = _nodes(angles[:, None], JOINTS[:1])
    term = JointTorque(joints, model, [LIMITS_NM[0]], DT, coeff=0.25)
    term.linkWithVariables(nodes)
    length, mass = LENGTHS_M[0], MASSES_KG[0]
    inertia = (mass / 3 + PAYLOAD_KG) * length**2
    gravity = 9.81 * length * (mass / 2 + PAYLOAD_KG)
    acceleration = np.diff(angles, n=2)[0] / DT**2
    torque = inertia * acceleration - gravity * np.cos(angles[1])
    derivative = inertia * np.array([1.0, -2.0, 1.0]) / DT**2
    derivative[1] += gravity * np.sin(angles[1])
    npt.assert_allclose(term.getValues(), [torque, torque])
    npt.assert_allclose(term.getJacobian().toarray(), [derivative, derivative])
    npt.assert_array_equal(term.getCoefficients(), [0.25, 0.25])
    lo, hi = term.getBounds()
    assert (lo.getLower(), lo.getUpper()) == (-LIMITS_NM[0], np.inf)
    assert (hi.getLower(), hi.getUpper()) == (-np.inf, LIMITS_NM[0])


def test_derivatives_in_permuted_group_with_payload() -> None:
    """Check all columns at a moving state. The model's order differs on both axes."""
    model = _arm(3, ("j3", "j1", "j2"), PAYLOAD_KG)
    state = np.array([[0.2, 0.3, -0.5], [0.9, -0.2, 0.7], [-0.4, 0.8, 0.1]])
    partials = model.inverseDynamicsDerivatives(*state)
    npt.assert_array_equal(partials[2], partials[2].T)
    for k, partial in enumerate(partials):
        for j in range(len(JOINTS)):
            delta = np.zeros_like(state)
            delta[k, j] = STEP
            difference = model.inverseDynamics(*(state + delta)) - model.inverseDynamics(
                *(state - delta)
            )
            npt.assert_allclose(partial[:, j], difference / (2 * STEP), rtol=0, atol=PARTIAL_ATOL)


def test_solver_jacobian_at_offset_and_fixed_pattern(arm: RigidBodyDynamics) -> None:
    """The first and last nodes are outside the constraint. They must get no entries."""
    angles = np.array(
        [
            [0.1, 0.4, -0.3],
            [0.3, 0.2, -0.1],
            [0.35, 0.1, 0.2],
            [0.4, 0.15, 0.1],
            [0.5, 0.25, 0.2],
            [0.3, 0.15, 0.0],
        ]
    )
    nodes, joints = _nodes(angles)
    term = JointTorque(joints[1:-1], arm, LIMITS_NM, DT)
    term.linkWithVariables(nodes)
    jac = term.getJacobian()
    numerical = ti.calcNumericalConstraintGradient(nodes, term, FORWARD_STEP)
    npt.assert_allclose(jac.toarray(), numerical.toarray(), rtol=0, atol=JAC_ATOL)
    dof = len(JOINTS)
    local = term.jacobian(angles[1:-1]).reshape(2 * dof, -1)
    npt.assert_array_equal(jac.toarray()[:, dof:-dof], local.repeat(2, axis=0))
    for i in range(2):
        cols = np.arange((i + 1) * dof, (i + 4) * dof)
        for row in range(2 * dof * i, 2 * dof * (i + 1)):
            npt.assert_array_equal(jac.indices[jac.indptr[row] : jac.indptr[row + 1]], cols)
    nodes.setVariables(np.zeros(angles.size))
    still = term.getJacobian()
    npt.assert_array_equal(jac.indptr, still.indptr)
    npt.assert_array_equal(jac.indices, still.indices)


def test_zero_limit_is_one_equality(arm: RigidBodyDynamics) -> None:
    nodes, joints = _nodes(np.zeros((3, 3)))
    term = JointTorque(joints, arm, [100, 0, 30], DT, coeff=[1, 2, 3])
    term.linkWithVariables(nodes)
    assert term.getRows() == 5
    middle = term.getBounds()[2]
    assert middle.getLower() == middle.getUpper() == 0
    npt.assert_array_equal(term.getCoefficients(), [1, 1, 2, 3, 3])
    jac = term.jacobian(term.trajectory()).reshape(3, -1)
    npt.assert_array_equal(term.getJacobian().toarray(), jac[[0, 0, 1, 2, 2]])


def test_linearization_evaluates_only_the_local_blocks(arm: RigidBodyDynamics) -> None:
    """Splitting a range must neither re-evaluate dynamics nor allocate a dense trajectory matrix."""
    nodes, joints = _nodes(np.zeros((STEPS, len(JOINTS))))
    counted = Mock(wraps=arm, spec_set=arm)
    term = JointTorque(joints, counted, LIMITS_NM, DT)
    term.linkWithVariables(nodes)
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(term, "jacobian", Mock(side_effect=AssertionError("dense Jacobian")))
        jac = term.getJacobian()
    assert counted.inverseDynamicsDerivatives.call_count == STEPS - 2
    counted.inverseDynamics.assert_not_called()
    assert jac.nnz == term.getRows() * 3 * len(JOINTS)


@pytest.mark.parametrize(
    "dt",
    [
        True,
        0.0,
        -0.1,
        np.inf,
        np.nan,
        np.finfo(float).tiny,
        np.finfo(float).max,
        pytest.param(2 * int(np.finfo(float).max), id="integer-overflow"),
    ],
)
def test_bad_time_step(arm: RigidBodyDynamics, dt: float) -> None:
    _, joints = _nodes(np.zeros((3, 3)))
    with pytest.raises(InvalidTimeStepError, match="dt"):
        JointTorque(joints, arm, LIMITS_NM, Seconds(dt))


@pytest.mark.parametrize(
    "limit", [[1, 2], [[1, 2, 3]], [[1], [2, 3]], [-1, 2, 3], [1, np.nan, 3], [1, 2, np.inf]]
)
def test_bad_limits(arm: RigidBodyDynamics, limit: list[float] | list[list[float]]) -> None:
    _, joints = _nodes(np.zeros((3, 3)))
    with pytest.raises(JointTorqueLimitError, match="limit"):
        JointTorque(joints, arm, limit, DT)


def test_invalid_states_cannot_reach_the_qp(arm: RigidBodyDynamics) -> None:
    path = np.zeros((3, 3))
    nodes, joints = _nodes(path)
    term = JointTorque(joints, arm, LIMITS_NM, DT)
    term.linkWithVariables(nodes)
    for evaluate in (term.f, term.jacobian):
        with pytest.raises(TrajectoryShapeError, match="trajectory"):
            evaluate(path[:2])
    path[0, 0] = np.nan
    nodes.setVariables(path.ravel())
    with pytest.raises(NonFiniteDynamicsError, match="finite"):
        term.getValues()
    with pytest.raises(NonFiniteDynamicsError, match="finite"):
        term.getJacobian()


def test_non_finite_model_results_cannot_reach_the_qp(arm: RigidBodyDynamics) -> None:
    nodes, joints = _nodes(np.zeros((3, 3)))
    broken = Mock(wraps=arm, spec_set=arm)
    broken.inverseDynamics.return_value = np.full(3, np.nan)
    broken.inverseDynamicsDerivatives.return_value = (np.full((3, 3), np.inf),) * 3
    term = JointTorque(joints, broken, LIMITS_NM, DT)
    term.linkWithVariables(nodes)
    with pytest.raises(NonFiniteDynamicsError, match="effort"):
        term.getValues()
    with pytest.raises(NonFiniteDynamicsError, match="derivative"):
        term.getJacobian()


def test_waypoints_match_the_model_including_order(arm: RigidBodyDynamics) -> None:
    nodes, joints = _nodes(np.zeros((3, 3)))
    with pytest.raises(WaypointCountError, match="at least 3"):
        JointTorque(joints[:2], arm, LIMITS_NM, DT)
    _, short = _nodes(np.zeros((3, 2)), JOINTS[:2])
    with pytest.raises(VarSizeMismatchError, match="2"):
        JointTorque(short, arm, LIMITS_NM, DT)
    _, reversed_joints = _nodes(np.zeros((3, 3)), JOINTS[::-1])
    with pytest.raises(JointOrderError, match="waypoint 1"):
        JointTorque([joints[0], reversed_joints[1], joints[2]], arm, LIMITS_NM, DT)


def test_link_requires_the_actual_waypoints(arm: RigidBodyDynamics) -> None:
    """Same joint names and column offsets can refer to an entirely different trajectory."""
    nodes, joints = _nodes(np.zeros((3, 3)))
    other, others = _nodes(np.ones((3, 3)))
    term = JointTorque(joints, arm, LIMITS_NM, DT)
    with pytest.raises(ti.VarNotInVariableSetError, match="joint_torque"):
        tsqp.TrajOptQPProblem(other).addConstraintSet(term)
    assert term.getVariables() is None
    with pytest.raises(ti.ConstraintNotLinkedError, match="joint_torque"):
        term.getJacobian()
    term.linkWithVariables(nodes)
    assert term.getVariables() is nodes
    assert term.getJacobian().shape == (6, 9)

    mixed = JointTorque([joints[0], others[1], joints[2]], arm, LIMITS_NM, DT)
    with pytest.raises(ti.VarNotInVariableSetError, match="joint_torque"):
        mixed.linkWithVariables(nodes)


def _lift(arm: RigidBodyDynamics, constrained: bool) -> NDArray[np.float64]:
    """The 3 s rest-to-rest lift of #553. Only the torque term changes between solves."""
    start = np.array([1.5, 0.1, 0.1])
    goal = -start
    s = np.linspace(0, 1, STEPS)[:, None]
    seed = start + (goal - start) * (10 * s**3 - 15 * s**4 + 6 * s**5)
    nodes, joints = _nodes(seed)
    problem = tsqp.TrajOptQPProblem(nodes)
    zero, weight = np.zeros(3), np.full(3, 5.0)
    problem.addConstraintSet(ti.JointPosConstraint(start, joints[0], weight, "start"))
    problem.addConstraintSet(ti.JointPosConstraint(goal, joints[-1], weight, "goal"))
    problem.addConstraintSet(ti.JointVelConstraint(zero, joints[:2], weight, "rest_start"))
    problem.addConstraintSet(ti.JointVelConstraint(zero, joints[-2:], weight, "rest_end"))
    problem.addCostSet(
        ti.JointAccelConstraint(zero, joints, np.full(3, 100.0), "smooth"),
        tsqp.CostPenaltyType.SQUARED,
    )
    if constrained:
        problem.addConstraintSet(JointTorque(joints, arm, LIMITS_NM, DT, coeff=0.1))
    problem.setup()
    piqp = tsqp.PIQPSolver()
    solver = tsqp.TrustRegionSQPSolver(piqp)
    solver.params.max_iter = 300
    solver.params.cnt_tolerance = SOLVE_TOL
    solver.solve(problem)
    assert solver.getStatus() == tsqp.SQPStatus.CONVERGED
    assert piqp.solver().result().info.status == tsqp.PIQPStatus.PIQP_SOLVED
    path = np.stack([joint.value() for joint in joints])
    npt.assert_allclose(path[[0, 1, -2, -1]], [start, start, goal, goal], rtol=0, atol=SOLVE_TOL)
    return path


def test_lift_changes_path_and_meets_limits(arm: RigidBodyDynamics) -> None:
    def peak(path: NDArray[np.float64]) -> NDArray[np.float64]:
        # Reconstruct the motion from interval speeds, independently of JointTorque.f.
        speeds = np.diff(path, axis=0) / DT
        velocities = (speeds[1:] + speeds[:-1]) / 2
        accelerations = np.diff(speeds, axis=0) / DT
        efforts = [
            arm.inverseDynamics(q, v, a)
            for q, v, a in zip(path[1:-1], velocities, accelerations, strict=True)
        ]
        return np.max(np.abs(efforts), axis=0)

    free = _lift(arm, constrained=False)
    bounded = _lift(arm, constrained=True)
    assert np.all(peak(free)[:2] > LIMITS_NM[:2])
    assert np.all(peak(bounded) <= LIMITS_NM + SOLVE_TOL)
    # The issue's elbow excursion grows from 6 to 43 degrees.
    assert np.max(np.abs(free[:, 1])) < np.radians(10)
    assert np.max(np.abs(bounded[:, 1])) > np.radians(30)
