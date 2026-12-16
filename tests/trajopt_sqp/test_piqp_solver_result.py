"""PIQPSolver driven through the QPSolver interface, and what its last solve left behind.

The result's duals are checked against the QP's optimality conditions, evaluated with numpy and
scipy (`piqp_stage_qp.kkt_certificate`): for a convex QP a point that satisfies them is the
solution, so the oracle does not depend on a second solver.
"""

from __future__ import annotations

import numpy as np
import pytest

from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics import trajopt_sqp as tsqp

from .piqp_stage_qp import (
    N_VARS,
    SOLVER_EPS,
    kkt_certificate,
    piqp_solver,
    row_kinds,
    solved,
    stage_qp,
    strict_complementarity_margin,
)

# Every optimality condition holds to this. The solver stops at SOLVER_EPS on its own scaled
# residuals; two orders of headroom cover the unscaling and the products of slacks and duals.
KKT_ATOL = 100 * SOLVER_EPS
# The test QP must have inequalities and bounds that are clearly active and clearly inactive:
# max(slack, dual) of every side is above this, six orders above the solver tolerance.
STRICT_COMPLEMENTARITY = 1e-3


def test_piqp_solves_a_qp_passed_through_the_qp_solver_interface():
    qp = stage_qp()
    solver = solved(qp)

    certificate = kkt_certificate(qp, solver)

    assert certificate.worst <= KKT_ATOL, certificate
    np.testing.assert_array_equal(solver.getSolution(), solver.solver().result().x)


def test_the_test_qp_has_active_and_inactive_constraints():
    qp = stage_qp()
    solver = solved(qp)
    result = solver.solver().result()

    assert strict_complementarity_margin(qp, solver) > STRICT_COMPLEMENTARITY
    for name in ("y", "z_l", "z_u", "z_bl", "z_bu"):
        duals = np.abs(getattr(result, name))
        assert duals.max() > STRICT_COMPLEMENTARITY, f"no active {name}"
    for name in ("z_l", "z_u", "z_bl", "z_bu"):
        assert np.abs(getattr(result, name)).min() <= KKT_ATOL, f"no inactive {name}"


def test_row_maps_name_the_equality_and_inequality_rows():
    qp = stage_qp()
    kinds = row_kinds(qp)
    assert kinds.bound and kinds.dropped, "the test QP has bound rows and an unbounded row"

    solver = solved(qp)

    assert solver.equalityRows() == kinds.equality
    assert solver.inequalityRows() == kinds.inequality


def test_row_maps_are_empty_before_the_first_solve():
    solver = tsqp.PIQPSolver()
    assert solver.equalityRows() == []
    assert solver.inequalityRows() == []


def test_result_vectors_have_piqps_dimensions():
    qp = stage_qp()
    kinds = row_kinds(qp)
    solver = solved(qp)
    result = solver.solver().result()

    assert result.x.shape == (N_VARS,)
    assert result.y.shape == (len(kinds.equality),)
    for name in ("z_l", "z_u", "s_l", "s_u"):
        assert getattr(result, name).shape == (len(kinds.inequality),), name
    for name in ("z_bl", "z_bu", "s_bl", "s_bu"):
        assert getattr(result, name).shape == (N_VARS,), name


def test_result_vectors_are_copies():
    solver = solved(stage_qp())
    result = solver.solver().result()
    x = result.x
    x[:] = 0.0
    assert np.abs(result.x).max() > 0.0


def test_info_reports_the_solve():
    solver = solved(stage_qp())
    info = solver.solver().result().info

    assert info.status == tsqp.PIQPStatus.PIQP_SOLVED
    assert 0 < info.iter <= solver.settings.max_iter
    # PIQP stops when each residual is below its absolute or its relative tolerance
    assert info.primal_res < SOLVER_EPS or info.primal_res_rel < SOLVER_EPS
    assert info.dual_res < SOLVER_EPS or info.dual_res_rel < SOLVER_EPS
    assert info.duality_gap < SOLVER_EPS or info.duality_gap_rel < SOLVER_EPS
    assert np.isfinite(info.primal_obj)
    # compute_timings is on: every clock ran, and the parts fit in the whole
    for name in ("setup_time", "solve_time", "kkt_factor_time", "kkt_solve_time", "run_time"):
        assert getattr(info, name) > 0.0, name
    assert info.update_time == 0.0  # the solve followed a setup, not an update
    assert info.kkt_factor_time + info.kkt_solve_time <= info.solve_time
    assert info.setup_time + info.solve_time <= info.run_time * (1 + 1e-9)


def test_result_before_the_first_solve_raises():
    """PIQP's result is uninitialized memory until a solve reaches it."""
    with pytest.raises(tsqp.PIQPNotRunError):
        tsqp.PIQPSolver().solver().result()


def test_kkt_solver_enum_has_piqp_08s_parallel_multistage():
    assert tsqp.PIQPKKTSolver.sparse_multistage_parallel != tsqp.PIQPKKTSolver.sparse_multistage


def test_derivative_settings_default_off_and_are_writable():
    settings = tsqp.PIQPSettings()
    assert settings.enable_derivatives is False
    assert settings.derivative_smoothing is False
    assert settings.derivative_smoothing_mu > 0.0
    assert settings.derivative_smoothing_max_iter > 0

    settings.enable_derivatives = True
    settings.derivative_smoothing = True
    settings.derivative_smoothing_mu = 1e-4
    settings.derivative_smoothing_max_iter = 5

    assert settings.enable_derivatives is True
    assert settings.derivative_smoothing is True
    assert settings.derivative_smoothing_mu == 1e-4
    assert settings.derivative_smoothing_max_iter == 5


def test_update_size_mismatch_raises():
    qp = stage_qp()
    solver = tsqp.PIQPSolver()
    solver.init(N_VARS, qp.n_rows)
    with pytest.raises(tsqp.QPSizeError):
        solver.updateGradient(np.zeros(N_VARS + 1))
    with pytest.raises(tsqp.QPSizeError):
        solver.updateBounds(np.zeros(qp.n_rows - 1), np.zeros(qp.n_rows))
    with pytest.raises(tsqp.QPSizeError):
        solver.updateHessianMatrix(qp.hessian[:-1, :-1])
    with pytest.raises(tsqp.QPSizeError):
        solver.updateLinearConstraintsMatrix(qp.matrix[:-1])


def test_a_second_solve_after_new_bounds_reuses_the_setup():
    qp = stage_qp()
    solver = solved(qp)
    assert solver.reusedSetup() is False
    # Only the rows that are not equalities move: a row whose bounds stop being equal changes
    # the partition, and PIQPSolver then sets PIQP up again.
    slack = np.where(qp.lower == qp.upper, 0.0, 0.01)
    looser = qp.with_bounds(qp.lower - slack, qp.upper + slack)

    assert solver.updateBounds(looser.lower, looser.upper)
    assert solver.solve()

    assert solver.reusedSetup() is True
    assert solver.solver().result().info.update_time > 0.0
    assert kkt_certificate(looser, solver).worst <= KKT_ATOL


def test_duals_of_the_last_qp_of_an_sqp_solve():
    """The path a trajectory optimisation takes: TrustRegionSQPSolver drives PIQPSolver from C++."""
    nodes = ti.createNodesVariables(
        "trajectory",
        ["j0"],
        [np.array([0.0]), np.array([0.3]), np.array([0.1])],
        ti.toBounds(-np.ones(1), np.ones(1)),
    )
    vars_ = [node.getVar("joints") for node in nodes.getNodes()]
    problem = tsqp.TrajOptQPProblem(nodes)
    problem.addConstraintSet(ti.JointPosConstraint(np.array([0.2]), vars_[0], np.ones(1), "Start"))
    problem.addCostSet(
        ti.JointVelConstraint(np.zeros(1), vars_, np.ones(1), "Velocity"),
        tsqp.CostPenaltyType.SQUARED,
    )
    problem.setup()
    qp_solver = piqp_solver(tsqp.PIQPKKTSolver.sparse_ldlt)
    sqp = tsqp.TrustRegionSQPSolver(qp_solver)

    sqp.solve(problem)

    assert sqp.getStatus() == tsqp.SQPStatus.CONVERGED
    result = qp_solver.solver().result()
    assert result.info.status == tsqp.PIQPStatus.PIQP_SOLVED
    assert result.x.shape == (problem.getNumQPVars(),)
    assert result.z_bl.shape == (problem.getNumQPVars(),)
    rows = qp_solver.equalityRows() + qp_solver.inequalityRows()
    assert len(set(rows)) == len(rows)
    assert all(0 <= row < problem.getNumQPConstraints() for row in rows)
    assert result.y.shape == (len(qp_solver.equalityRows()),)
    assert result.z_u.shape == (len(qp_solver.inequalityRows()),)
