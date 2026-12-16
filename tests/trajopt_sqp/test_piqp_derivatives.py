"""PIQP's derivatives of the solution through PIQPSolver: jvp and vjp against re-solves.

The oracle is a central finite difference of re-solved QPs. While a perturbation leaves the
active set unchanged the solution of a QP is linear in the gradient and the bounds, so the
central difference has no truncation error: what remains is the solver's own tolerance divided
by the step. `test_piqp_solver_result` checks that the test QP's active set is strict.

All perturbations and gradients are in PIQP's form of the QP (`piqp_stage_qp.piqp_form`): `c` is
the gradient, `b` the right-hand side of the equality rows in `equalityRows()` order, `h_l` and
`h_u` the bounds of the rows in `inequalityRows()` order, and `x_l`, `x_u` the variable bounds,
a bound row's bound divided by its coefficient.
"""

from __future__ import annotations

import numpy as np
import pytest

from tesseract_robotics import trajopt_sqp as tsqp

from .piqp_stage_qp import (
    BOUND_COEFFICIENT,
    N_VARS,
    SOLVER_EPS,
    StageQP,
    piqp_form,
    row_kinds,
    solved,
    stage_qp,
)

# Central difference step in the data. The active set must not change within it:
# test_piqp_solver_result holds max(slack, dual) above 1e-3 on every side, and the directions
# have entries of at most 1.
FD_STEP = 1e-4
# A re-solve is accurate to about SOLVER_EPS, so the difference quotient is accurate to about
# SOLVER_EPS / FD_STEP = 1e-5; one order of headroom. The tangents compared are of order 1, and
# PIQP states its derivatives accurate to about 1e-6 of their magnitude (docs, Differentiation).
FD_ATOL = 10 * SOLVER_EPS / FD_STEP
# jvp and vjp solve one regularized KKT system with one factorization. PIQP states the adjoint
# identity "up to round-off" and each product accurate to about 1e-6; one order of headroom.
ADJOINT_RTOL = 1e-5


def _direction(size: int, phase: float) -> np.ndarray:
    """A fixed, dense direction with entries of both signs."""
    return np.sin(phase + 1.3 * np.arange(size))


def _solution(qp: StageQP) -> np.ndarray:
    return solved(qp).getSolution()


def _central_difference(qp_at, step: float = FD_STEP) -> np.ndarray:
    """d x*/d epsilon of the QP `qp_at(epsilon)` at epsilon = 0."""
    return (_solution(qp_at(step)) - _solution(qp_at(-step))) / (2.0 * step)


def _perturb_rows(
    qp: StageQP, rows: list[int], delta: np.ndarray, *, lower: bool, upper: bool
) -> StageQP:
    new_lower, new_upper = qp.lower.copy(), qp.upper.copy()
    if lower:
        new_lower[rows] += delta
    if upper:
        new_upper[rows] += delta
    return qp.with_bounds(new_lower, new_upper)


@pytest.fixture(scope="module")
def qp() -> StageQP:
    return stage_qp()


@pytest.fixture
def solver(qp: StageQP) -> tsqp.PIQPSolver:
    return solved(qp, enable_derivatives=True)


def test_jvp_of_the_gradient_matches_re_solves(qp, solver):
    dc = _direction(N_VARS, 0.2)

    status = solver.solver().jvp(dc=dc)

    assert status == tsqp.PIQPStatus.PIQP_SOLVED
    tangent = solver.solver().jvp_result()
    assert tangent.status == tsqp.PIQPStatus.PIQP_SOLVED
    expected = _central_difference(lambda eps: qp.with_gradient(qp.gradient + eps * dc))
    np.testing.assert_allclose(tangent.x, expected, atol=FD_ATOL)
    assert np.abs(expected).max() > 0.1, "the direction moves the solution"


def test_jvp_of_the_equality_right_hand_side_matches_re_solves(qp, solver):
    rows = solver.equalityRows()
    db = _direction(len(rows), 0.5)

    assert solver.solver().jvp(db=db) == tsqp.PIQPStatus.PIQP_SOLVED

    expected = _central_difference(
        lambda eps: _perturb_rows(qp, rows, eps * db, lower=True, upper=True)
    )
    np.testing.assert_allclose(solver.solver().jvp_result().x, expected, atol=FD_ATOL)
    assert np.abs(expected).max() > 0.1


def test_jvp_of_the_inequality_bounds_matches_re_solves(qp, solver):
    rows = solver.inequalityRows()
    dh_l, dh_u = _direction(len(rows), 0.8), _direction(len(rows), 1.1)

    assert solver.solver().jvp(dh_l=dh_l, dh_u=dh_u) == tsqp.PIQPStatus.PIQP_SOLVED

    def perturbed(eps: float) -> StageQP:
        lower_moved = _perturb_rows(qp, rows, eps * dh_l, lower=True, upper=False)
        return _perturb_rows(lower_moved, rows, eps * dh_u, lower=False, upper=True)

    expected = _central_difference(perturbed)
    np.testing.assert_allclose(solver.solver().jvp_result().x, expected, atol=FD_ATOL)
    assert np.abs(expected).max() > 0.1


def test_jvp_of_the_variable_bounds_is_in_units_of_the_variable(qp, solver):
    """A bound row `a * x_j <= u` is PIQP's `x_j <= u / a`: dx_u perturbs u / a."""
    two_sided = [row for row in row_kinds(qp).bound if np.isfinite(qp.lower[row])]
    columns = [int(qp.matrix[row].indices[0]) for row in two_sided]
    direction = _direction(len(two_sided), 1.4)
    dx_u = np.zeros(N_VARS)
    dx_u[columns] = direction

    assert solver.solver().jvp(dx_u=dx_u) == tsqp.PIQPStatus.PIQP_SOLVED

    expected = _central_difference(
        lambda eps: _perturb_rows(
            qp, two_sided, eps * BOUND_COEFFICIENT * direction, lower=False, upper=True
        )
    )
    np.testing.assert_allclose(solver.solver().jvp_result().x, expected, atol=FD_ATOL)
    assert np.abs(expected).max() > 0.1


def test_jvp_result_has_the_results_dimensions(solver):
    assert solver.solver().jvp(dc=_direction(N_VARS, 0.2)) == tsqp.PIQPStatus.PIQP_SOLVED
    result, tangent = solver.solver().result(), solver.solver().jvp_result()
    for name in ("x", "y", "z_l", "z_u", "z_bl", "z_bu", "s_l", "s_u", "s_bl", "s_bu"):
        assert getattr(tangent, name).shape == getattr(result, name).shape, name


def test_vjp_is_the_gradient_of_a_loss_on_the_solution(qp, solver):
    """L = w'x*: vjp returns dL/d(data), checked per data vector against re-solves."""
    weights = _direction(N_VARS, 2.0)
    equality, inequality = solver.equalityRows(), solver.inequalityRows()

    assert solver.solver().vjp(grad_x=weights) == tsqp.PIQPStatus.PIQP_SOLVED
    gradient = solver.solver().vjp_result()
    assert gradient.status == tsqp.PIQPStatus.PIQP_SOLVED

    def loss_slope(qp_at) -> float:
        return float(weights @ _central_difference(qp_at))

    dc = _direction(N_VARS, 0.2)
    assert gradient.c @ dc == pytest.approx(
        loss_slope(lambda eps: qp.with_gradient(qp.gradient + eps * dc)), abs=FD_ATOL
    )
    db = _direction(len(equality), 0.5)
    assert gradient.b @ db == pytest.approx(
        loss_slope(lambda eps: _perturb_rows(qp, equality, eps * db, lower=True, upper=True)),
        abs=FD_ATOL,
    )
    dh_u = _direction(len(inequality), 1.1)
    assert gradient.h_u @ dh_u == pytest.approx(
        loss_slope(lambda eps: _perturb_rows(qp, inequality, eps * dh_u, lower=False, upper=True)),
        abs=FD_ATOL,
    )
    dh_l = _direction(len(inequality), 0.8)
    assert gradient.h_l @ dh_l == pytest.approx(
        loss_slope(lambda eps: _perturb_rows(qp, inequality, eps * dh_l, lower=True, upper=False)),
        abs=FD_ATOL,
    )
    assert max(np.abs(gradient.c).max(), np.abs(gradient.b).max()) > 0.1


def test_vjp_result_matrices_have_the_patterns_passed_to_piqp(qp, solver):
    form = piqp_form(qp, solver)

    assert solver.solver().vjp(grad_x=_direction(N_VARS, 2.0)) == tsqp.PIQPStatus.PIQP_SOLVED
    gradient = solver.solver().vjp_result()

    assert gradient.P.shape == (N_VARS, N_VARS)
    assert gradient.P.nnz == scipy_upper_nnz(form.P)
    assert gradient.A.shape == form.A.shape and gradient.A.nnz == form.A.nnz
    assert gradient.G.shape == form.G.shape and gradient.G.nnz == form.G.nnz
    for name, size in (("c", N_VARS), ("x_l", N_VARS), ("x_u", N_VARS)):
        assert getattr(gradient, name).shape == (size,), name
    assert gradient.b.shape == form.b.shape
    assert gradient.h_l.shape == form.h_l.shape and gradient.h_u.shape == form.h_u.shape
    # an infinite bound has no gradient
    assert np.all(gradient.x_l[np.isneginf(form.x_l)] == 0.0)
    assert np.all(gradient.x_u[np.isposinf(form.x_u)] == 0.0)


def scipy_upper_nnz(matrix) -> int:
    """Stored entries of the upper triangle, which is what PIQPSolver passes as P."""
    coo = matrix.tocoo()
    return int(np.count_nonzero(coo.row <= coo.col))


def test_jvp_and_vjp_are_adjoint(solver):
    """<w, J dc> = <J' w, dc> for the solution map's Jacobian J with respect to c."""
    weights, dc = _direction(N_VARS, 2.0), _direction(N_VARS, 0.2)

    assert solver.solver().jvp(dc=dc) == tsqp.PIQPStatus.PIQP_SOLVED
    forward = float(weights @ solver.solver().jvp_result().x)
    assert solver.solver().vjp(grad_x=weights) == tsqp.PIQPStatus.PIQP_SOLVED
    reverse = float(solver.solver().vjp_result().c @ dc)

    assert forward == pytest.approx(reverse, rel=ADJOINT_RTOL)
    assert abs(forward) > 0.1


def test_derivatives_need_enable_derivatives_at_setup(qp):
    solver = solved(qp, enable_derivatives=False)

    assert solver.solver().jvp(dc=np.ones(N_VARS)) == tsqp.PIQPStatus.PIQP_INVALID_SETTINGS
    assert solver.solver().vjp(grad_x=np.ones(N_VARS)) == tsqp.PIQPStatus.PIQP_INVALID_SETTINGS
    assert solver.solver().jvp_result().status != tsqp.PIQPStatus.PIQP_SOLVED
    assert solver.solver().vjp_result().status != tsqp.PIQPStatus.PIQP_SOLVED


def test_derivative_results_are_unsolved_before_the_first_call(solver):
    assert solver.solver().jvp_result().status == tsqp.PIQPStatus.PIQP_UNSOLVED
    assert solver.solver().vjp_result().status == tsqp.PIQPStatus.PIQP_UNSOLVED


def test_piqp_rejects_a_perturbation_of_the_wrong_size(solver):
    """PIQP checks the sizes itself and reports them as invalid settings."""
    assert solver.solver().jvp(dc=np.ones(N_VARS + 1)) == tsqp.PIQPStatus.PIQP_INVALID_SETTINGS
    assert solver.solver().vjp(grad_x=np.ones(N_VARS - 1)) == tsqp.PIQPStatus.PIQP_INVALID_SETTINGS
