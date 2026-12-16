"""Independent trajectory QPs of any size, one per solver, for the QPSolver thread tests (#539).

The QP is the first one of a joint-space trajectory problem in trajopt's form: minimise
x'Hx + g'x subject to lower <= A x <= upper, over `waypoints` stages of `JOINTS` variables
(#539 measured 9 per waypoint). The Hessian penalises the velocity between neighbouring
waypoints and pulls every joint towards zero; the gradient is drawn per QP, so the solutions
differ and each one has active constraints. The rows are the start pinned (equalities), the
joint limits (single-coefficient bounds) and a velocity limit between neighbouring waypoints
(two-sided inequalities), so both PIQP's equality, inequality and bound paths and OSQP's rows run.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import scipy.sparse

from tesseract_robotics import trajopt_sqp as tsqp

JOINTS = 9  # variables per waypoint, as #539's measurement

SMOOTHNESS_WEIGHT = 1.0  # on |x_{k+1} - x_k|^2
DIAGONAL_WEIGHT = 0.01  # on |x|^2: keeps H positive definite with the start free
# g ~ GRADIENT_SCALE * U(-1, 1): far enough out that joint and velocity limits are active.
GRADIENT_SCALE = 2.0
JOINT_LIMIT = 1.0  # |x_k[j]| <= JOINT_LIMIT (rad)
VELOCITY_LIMIT = 0.1  # |x_{k+1}[j] - x_k[j]| <= VELOCITY_LIMIT (rad per step)


@dataclass(frozen=True)
class TrajectoryQP:
    """minimise x'Hx + g'x subject to lower <= A x <= upper."""

    hessian: scipy.sparse.csr_matrix
    gradient: np.ndarray
    matrix: scipy.sparse.csr_matrix
    lower: np.ndarray
    upper: np.ndarray

    @property
    def n_vars(self) -> int:
        return self.matrix.shape[1]

    @property
    def n_rows(self) -> int:
        return self.matrix.shape[0]


def trajectory_qp(waypoints: int, seed: int) -> TrajectoryQP:
    """The QP over `waypoints` waypoints, its gradient drawn from `seed`."""
    n_vars = waypoints * JOINTS
    velocity = scipy.sparse.diags(
        [-np.ones(n_vars - JOINTS), np.ones(n_vars - JOINTS)],
        [0, JOINTS],
        shape=(n_vars - JOINTS, n_vars),
    )
    hessian = SMOOTHNESS_WEIGHT * (velocity.T @ velocity) + DIAGONAL_WEIGHT * scipy.sparse.identity(
        n_vars
    )
    gradient = GRADIENT_SCALE * np.random.default_rng(seed).uniform(-1.0, 1.0, n_vars)

    start = scipy.sparse.identity(n_vars, format="csr")[:JOINTS]
    limits = scipy.sparse.identity(n_vars, format="csr")
    matrix = scipy.sparse.vstack([start, limits, velocity], format="csr")
    n_velocity = n_vars - JOINTS
    lower = np.concatenate(
        [np.zeros(JOINTS), np.full(n_vars, -JOINT_LIMIT), np.full(n_velocity, -VELOCITY_LIMIT)]
    )
    upper = np.concatenate(
        [np.zeros(JOINTS), np.full(n_vars, JOINT_LIMIT), np.full(n_velocity, VELOCITY_LIMIT)]
    )
    return TrajectoryQP(scipy.sparse.csr_matrix(hessian), gradient, matrix, lower, upper)


def loaded(solver_type: type[tsqp.QPSolver], qp: TrajectoryQP) -> tsqp.QPSolver:
    """A new solver of `solver_type` holding `qp`, not yet solved."""
    solver = solver_type()
    assert solver.init(qp.n_vars, qp.n_rows)
    assert solver.updateHessianMatrix(qp.hessian)
    assert solver.updateGradient(qp.gradient)
    assert solver.updateLinearConstraintsMatrix(qp.matrix)
    assert solver.updateBounds(qp.lower, qp.upper)
    return solver
