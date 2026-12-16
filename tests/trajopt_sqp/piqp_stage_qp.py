"""A small block-banded QP for the PIQPSolver tests, and its KKT certificate.

The QP is in trajopt's form: minimise x'Hx + g'x subject to lower <= A x <= upper. It has
`N_STAGES` stages of `STAGE_SIZE` variables; the Hessian couples neighbouring stages only and
every constraint row touches one stage or two neighbouring ones, the structure PIQP's
sparse_multistage KKT solver is written for. Its rows cover each kind PIQPSolver passes to
PIQP: equalities (equal bounds), two-sided inequalities, variable bounds (rows with a single
coefficient, here 2 so the division by the coefficient is exercised), one-sided bounds, and a
row unbounded on both sides, which PIQPSolver drops.

PIQP's form of the same QP: minimise 1/2 x'Px + c'x with P = 2H and c = g, subject to
A_eq x = b, h_l <= G x <= h_u and x_l <= x <= x_u. Its optimality conditions, which
`kkt_certificate` evaluates with numpy and scipy alone, are stationarity

    P x + c + A_eq' y + G' (z_u - z_l) + (z_bu - z_bl) = 0,

primal feasibility, non-negative inequality duals, and complementarity. For a convex QP they are
sufficient: a point that satisfies them is the solution, whichever solver produced it.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np
import scipy.sparse

from tesseract_robotics import trajopt_sqp as tsqp

N_STAGES = 6
STAGE_SIZE = 3
N_VARS = N_STAGES * STAGE_SIZE

# Objective: SMOOTHNESS_WEIGHT * sum_k |x_{k+1} - x_k|^2 + DIAGONAL_WEIGHT * |x|^2 + g'x.
SMOOTHNESS_WEIGHT = 1.0
DIAGONAL_WEIGHT = 0.5
# g_i = GRADIENT_SCALE * cos(GRADIENT_PHASE * i): large enough that the unconstrained minimiser
# leaves the feasible set, so inequalities and bounds are active at the solution.
GRADIENT_SCALE = 1.5
GRADIENT_PHASE = 0.7

START_VALUE = 0.3  # x_0[0] is pinned to this
DYNAMICS_GAIN = 0.1  # x_{k+1}[0] - x_k[0] - DYNAMICS_GAIN * x_k[1] = DYNAMICS_OFFSET
DYNAMICS_OFFSET = 0.05
COUPLING_LIMIT = 0.2  # |x_k[1] + x_k[2]| <= COUPLING_LIMIT
BOUND_COEFFICIENT = 2.0  # the single coefficient of the two-sided bound rows
BOUND_LIMIT = 0.3  # |BOUND_COEFFICIENT * x_k[2]| <= BOUND_LIMIT
UPPER_ONLY_LIMIT = 0.15  # x_k[1] <= UPPER_ONLY_LIMIT, no lower bound

# PIQP's stopping tolerances for these tests (absolute, relative, duality gap). Far below the
# tolerances the tests compare at, so those measure the bindings and not the solver's accuracy.
SOLVER_EPS = 1e-9


@dataclass(frozen=True)
class StageQP:
    """minimise x'Hx + g'x subject to lower <= A x <= upper."""

    hessian: scipy.sparse.csr_matrix
    gradient: np.ndarray
    matrix: scipy.sparse.csr_matrix
    lower: np.ndarray
    upper: np.ndarray

    @property
    def n_rows(self) -> int:
        return self.matrix.shape[0]

    def with_gradient(self, gradient: np.ndarray) -> StageQP:
        return replace(self, gradient=gradient)

    def with_bounds(self, lower: np.ndarray, upper: np.ndarray) -> StageQP:
        return replace(self, lower=lower, upper=upper)


@dataclass(frozen=True)
class RowKinds:
    """The rows of a `StageQP` by the kind PIQPSolver passes them to PIQP as."""

    equality: list[int]
    inequality: list[int]
    bound: list[int]
    dropped: list[int]


def stage_qp() -> StageQP:
    """The block-banded test QP."""
    difference = scipy.sparse.diags(
        [-np.ones(N_VARS - STAGE_SIZE), np.ones(N_VARS - STAGE_SIZE)],
        [0, STAGE_SIZE],
        shape=(N_VARS - STAGE_SIZE, N_VARS),
    )
    hessian = SMOOTHNESS_WEIGHT * (
        difference.T @ difference
    ) + DIAGONAL_WEIGHT * scipy.sparse.identity(N_VARS)
    gradient = GRADIENT_SCALE * np.cos(GRADIENT_PHASE * np.arange(N_VARS))

    entries: list[tuple[int, int, float]] = []
    lower: list[float] = []
    upper: list[float] = []

    def add_row(coefficients: dict[int, float], low: float, high: float) -> None:
        row = len(lower)
        entries.extend((row, column, value) for column, value in coefficients.items())
        lower.append(low)
        upper.append(high)

    add_row({0: 1.0}, START_VALUE, START_VALUE)
    for k in range(N_STAGES - 1):
        this, following = k * STAGE_SIZE, (k + 1) * STAGE_SIZE
        add_row(
            {following: 1.0, this: -1.0, this + 1: -DYNAMICS_GAIN}, DYNAMICS_OFFSET, DYNAMICS_OFFSET
        )
    for k in range(N_STAGES):
        stage = k * STAGE_SIZE
        add_row({stage + 1: 1.0, stage + 2: 1.0}, -COUPLING_LIMIT, COUPLING_LIMIT)
    for k in range(N_STAGES):
        add_row({k * STAGE_SIZE + 2: BOUND_COEFFICIENT}, -BOUND_LIMIT, BOUND_LIMIT)
    for k in range(N_STAGES):
        add_row({k * STAGE_SIZE + 1: 1.0}, -np.inf, UPPER_ONLY_LIMIT)
    add_row({1: 1.0, STAGE_SIZE + 1: 1.0}, -np.inf, np.inf)

    rows, columns, values = zip(*entries, strict=True)
    matrix = scipy.sparse.csr_matrix((values, (rows, columns)), shape=(len(lower), N_VARS))
    return StageQP(
        hessian=scipy.sparse.csr_matrix(hessian),
        gradient=gradient,
        matrix=matrix,
        lower=np.array(lower),
        upper=np.array(upper),
    )


def row_kinds(qp: StageQP) -> RowKinds:
    """Partition the rows as trajopt_sqp::PIQPSolver::solve documents it."""
    kinds = RowKinds(equality=[], inequality=[], bound=[], dropped=[])
    for row in range(qp.n_rows):
        low, high = qp.lower[row], qp.upper[row]
        if np.isneginf(low) and np.isposinf(high):
            kinds.dropped.append(row)
        elif low != high and qp.matrix[row].nnz == 1:
            kinds.bound.append(row)
        elif low == high:
            kinds.equality.append(row)
        else:
            kinds.inequality.append(row)
    return kinds


def load(solver: tsqp.QPSolver, qp: StageQP) -> None:
    """Pass `qp` to `solver` through the QPSolver interface."""
    assert solver.init(N_VARS, qp.n_rows)
    assert solver.updateHessianMatrix(qp.hessian)
    assert solver.updateGradient(qp.gradient)
    assert solver.updateLinearConstraintsMatrix(qp.matrix)
    assert solver.updateBounds(qp.lower, qp.upper)


def piqp_solver(
    kkt_solver: tsqp.PIQPKKTSolver, *, enable_derivatives: bool = False
) -> tsqp.PIQPSolver:
    """A PIQPSolver with the tests' tolerances and timings on."""
    solver = tsqp.PIQPSolver()
    solver.settings.kkt_solver = kkt_solver
    solver.settings.eps_abs = SOLVER_EPS
    solver.settings.eps_rel = SOLVER_EPS
    solver.settings.check_duality_gap = True
    solver.settings.eps_duality_gap_abs = SOLVER_EPS
    solver.settings.eps_duality_gap_rel = SOLVER_EPS
    solver.settings.compute_timings = True
    solver.settings.enable_derivatives = enable_derivatives
    return solver


def solved(
    qp: StageQP,
    kkt_solver: tsqp.PIQPKKTSolver = tsqp.PIQPKKTSolver.sparse_ldlt,
    *,
    enable_derivatives: bool = False,
) -> tsqp.PIQPSolver:
    """A PIQPSolver that has solved `qp`."""
    solver = piqp_solver(kkt_solver, enable_derivatives=enable_derivatives)
    load(solver, qp)
    assert solver.solve()
    return solver


@dataclass(frozen=True)
class PIQPForm:
    """`qp` as PIQPSolver passes it to PIQP, rebuilt from the solver's row maps."""

    P: scipy.sparse.csr_matrix
    c: np.ndarray
    A: scipy.sparse.csr_matrix
    b: np.ndarray
    G: scipy.sparse.csr_matrix
    h_l: np.ndarray
    h_u: np.ndarray
    x_l: np.ndarray
    x_u: np.ndarray


def piqp_form(qp: StageQP, solver: tsqp.PIQPSolver) -> PIQPForm:
    """Rebuild PIQP's data from `qp` and the row maps of `solver`'s last setup."""
    equality, inequality = solver.equalityRows(), solver.inequalityRows()
    x_l = np.full(N_VARS, -np.inf)
    x_u = np.full(N_VARS, np.inf)
    for row in row_kinds(qp).bound:
        entry = qp.matrix[row]
        column, coefficient = int(entry.indices[0]), float(entry.data[0])
        assert coefficient > 0.0, "the test QP's bound rows have positive coefficients"
        x_l[column] = max(x_l[column], qp.lower[row] / coefficient)
        x_u[column] = min(x_u[column], qp.upper[row] / coefficient)
    return PIQPForm(
        P=scipy.sparse.csr_matrix(2.0 * qp.hessian),
        c=qp.gradient,
        A=qp.matrix[equality],
        b=qp.lower[equality],
        G=qp.matrix[inequality],
        h_l=qp.lower[inequality],
        h_u=qp.upper[inequality],
        x_l=x_l,
        x_u=x_u,
    )


@dataclass(frozen=True)
class KKTCertificate:
    """Largest violation of each optimality condition of PIQP's form, all of them >= 0."""

    stationarity: float
    primal: float
    dual_sign: float
    complementarity: float

    @property
    def worst(self) -> float:
        return max(self.stationarity, self.primal, self.dual_sign, self.complementarity)


def _slack(value: np.ndarray, bound: np.ndarray, sign: float) -> np.ndarray:
    """Distance to a bound, 0 where the bound is infinite (its dual must then be 0 too)."""
    finite = np.isfinite(bound)
    return np.where(finite, sign * (np.where(finite, bound, 0.0) - value), 0.0)


def kkt_certificate(qp: StageQP, solver: tsqp.PIQPSolver) -> KKTCertificate:
    """Evaluate PIQP's optimality conditions at the solver's last result."""
    form = piqp_form(qp, solver)
    result = solver.solver().result()
    x, y = result.x, result.y
    z_l, z_u, z_bl, z_bu = result.z_l, result.z_u, result.z_bl, result.z_bu

    stationarity = form.P @ x + form.c + form.A.T @ y + form.G.T @ (z_u - z_l) + (z_bu - z_bl)
    g_x = form.G @ x
    slack_l, slack_u = _slack(g_x, form.h_l, -1.0), _slack(g_x, form.h_u, 1.0)
    slack_bl, slack_bu = _slack(x, form.x_l, -1.0), _slack(x, form.x_u, 1.0)
    slacks = np.concatenate([slack_l, slack_u, slack_bl, slack_bu])
    duals = np.concatenate([z_l, z_u, z_bl, z_bu])
    return KKTCertificate(
        stationarity=float(np.abs(stationarity).max()),
        primal=float(max(np.abs(form.A @ x - form.b).max(), np.maximum(-slacks, 0.0).max())),
        dual_sign=float(np.maximum(-duals, 0.0).max()),
        complementarity=float(np.abs(slacks * duals).max()),
    )


def strict_complementarity_margin(qp: StageQP, solver: tsqp.PIQPSolver) -> float:
    """The smallest of max(slack, dual) over the finite inequality and bound sides.

    A side is either active (slack 0, dual > 0) or inactive (slack > 0, dual 0). The margin is
    how far the least decided side is from being both: the solution is differentiable in the
    data, and its active set survives a perturbation, only while the margin is well above the
    perturbation's effect.
    """
    form = piqp_form(qp, solver)
    result = solver.solver().result()
    g_x = form.G @ result.x
    margins = []
    for value, bound, sign, dual in (
        (g_x, form.h_l, -1.0, result.z_l),
        (g_x, form.h_u, 1.0, result.z_u),
        (result.x, form.x_l, -1.0, result.z_bl),
        (result.x, form.x_u, 1.0, result.z_bu),
    ):
        finite = np.isfinite(bound)
        margins.append(np.maximum(_slack(value, bound, sign), dual)[finite])
    return float(np.concatenate(margins).min())
