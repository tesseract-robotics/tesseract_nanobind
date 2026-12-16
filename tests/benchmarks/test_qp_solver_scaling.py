"""Independent QP solves from a thread pool, against the same solves in a loop (#539).

`QPSolver.solve` releases the GIL, so a `ThreadPoolExecutor` solves independent QPs in parallel.
Each round times the loop and the pool back to back on fresh solvers (a second solve of one
solver is a different solve: OSQP warm-starts it), and the minimum over the rounds is compared:
other work on the machine only adds time.

Run with: pixi run pytest tests/benchmarks/test_qp_solver_scaling.py -s
"""

import os
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pytest
import scipy.sparse

from tesseract_robotics import trajopt_sqp as tsqp

N_JOINTS = 9
ROUNDS = 7
THREADS = [4, 8]
# #539 asks for this on 4 threads, for QPs of MIN_QP_TIME_S and more.
MIN_SPEEDUP_4_THREADS = 3.0
MIN_QP_TIME_S = 1e-3
# (waypoints, QPs): the sizes of #539's table up to 1701 variables.
SIZES = [(23, 128), (76, 64), (189, 32)]

ACCELERATION_WEIGHT = 1.0
DIAGONAL_WEIGHT = 0.05  # makes the Hessian positive definite
GRADIENT_SCALE = 0.4  # large enough that step and joint limits are active
GRADIENT_PHASE = 0.37  # rad per variable
QP_PHASE = 0.1  # rad per QP: every QP of a batch has its own solution
STEP_LIMIT = 0.3  # rad between waypoints
JOINT_LIMIT = 1.5  # rad
START_SPACING = 0.1  # rad; joint j starts at j times this
OSQP_RHO_INTERVAL = 25  # fixed, so OSQP does not adapt rho on wall-clock time


def _osqp() -> tsqp.QPSolver:
    solver = tsqp.OSQPEigenSolver()
    solver.setAdaptiveRhoInterval(OSQP_RHO_INTERVAL)
    return solver


def _solvers(make: Callable[[], tsqp.QPSolver], waypoints: int, count: int) -> list[tsqp.QPSolver]:
    """`count` loaded solvers: smooth joint motion from a fixed start inside step and joint limits."""
    n = waypoints * N_JOINTS
    identity = scipy.sparse.identity(n, format="csr")
    second = scipy.sparse.diags(
        [1.0, -2.0, 1.0], [0, N_JOINTS, 2 * N_JOINTS], shape=(n - 2 * N_JOINTS, n)
    )
    hessian = ACCELERATION_WEIGHT * (second.T @ second) + DIAGONAL_WEIGHT * identity
    steps = scipy.sparse.diags([-1.0, 1.0], [0, N_JOINTS], shape=(n - N_JOINTS, n))
    matrix = scipy.sparse.vstack([identity[:N_JOINTS], steps, identity[N_JOINTS:]], format="csr")
    start = START_SPACING * np.arange(N_JOINTS)
    limits = np.repeat([STEP_LIMIT, JOINT_LIMIT], n - N_JOINTS)
    solvers = []
    for i in range(count):
        solver = make()
        assert solver.init(n, matrix.shape[0])
        assert solver.updateHessianMatrix(scipy.sparse.csr_matrix(hessian))
        assert solver.updateGradient(
            GRADIENT_SCALE * np.cos(GRADIENT_PHASE * np.arange(n) + QP_PHASE * i)
        )
        assert solver.updateLinearConstraintsMatrix(matrix)
        assert solver.updateBounds(
            np.concatenate([start, -limits]), np.concatenate([start, limits])
        )
        solvers.append(solver)
    return solvers


def _timed(run: Callable[[], list[bool]]) -> float:
    start = time.perf_counter()
    solved = run()
    elapsed = time.perf_counter() - start
    assert all(solved)
    return elapsed


@pytest.mark.parametrize(("waypoints", "count"), SIZES)
@pytest.mark.parametrize(
    "make", [pytest.param(_osqp, id="OSQP"), pytest.param(tsqp.PIQPSolver, id="PIQP")]
)
def test_thread_pool_speedup(make, waypoints, count):
    loop: list[float] = []
    pooled: dict[int, list[float]] = {threads: [] for threads in THREADS}
    for _ in range(ROUNDS):
        serial = _solvers(make, waypoints, count)
        loop.append(_timed(lambda: [solver.solve() for solver in serial]))
        for threads in THREADS:
            batch = _solvers(make, waypoints, count)
            with ThreadPoolExecutor(threads) as pool:
                pooled[threads].append(
                    _timed(lambda: list(pool.map(lambda solver: solver.solve(), batch)))
                )
            for expected, solver in zip(serial, batch, strict=True):
                np.testing.assert_array_equal(solver.getSolution(), expected.getSolution())

    per_qp = min(loop) / count
    speedup = {threads: min(loop) / min(times) for threads, times in pooled.items()}
    print(
        f"\n{waypoints * N_JOINTS} variables, {count} QPs, {1e3 * per_qp:.2f} ms each: "
        + ", ".join(f"{ratio:.1f}x on {threads} threads" for threads, ratio in speedup.items())
        + f" (load {os.getloadavg()[0]:.0f})"
    )
    if per_qp >= MIN_QP_TIME_S:
        assert speedup[4] >= MIN_SPEEDUP_4_THREADS
