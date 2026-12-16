"""QPSolver.solve() from threads (#539): it releases the GIL, one solver serves one thread.

Independent solvers, each with its own QP, solve concurrently from a ThreadPoolExecutor, faster
than a serial loop, and give bitwise the serial solutions. A solver another thread is solving
refuses every other call with QPSolverBusyError instead of racing it. That solve() drops the GIL
at all is checked by tests/test_gil_entry_points.py's oracle.
"""

from __future__ import annotations

import time
from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor

import numpy as np
import pytest

from tesseract_robotics import trajopt_sqp as tsqp

from .trajectory_qp import TrajectoryQP, loaded, trajectory_qp

SOLVERS = [tsqp.PIQPSolver, tsqp.OSQPEigenSolver]

THREADS = 8
# 120 waypoints x 9 joints = 1080 variables: a solve of about 1.6 ms (PIQP) and 6.6 ms (OSQP) on
# Apple silicon, above the 1 ms from which #539 measured the pool at its full speedup.
WAYPOINTS = 120
BATCH = 64  # QPs per batch: 8 per thread
REPEATS = 5  # each mode's time is the best of this many batches
# The pool must beat the serial loop by this much on 8 threads. #539 measured 6.5x to 6.9x at
# this size on 8 performance cores; the floor leaves room for a machine busy with other tests
# (pytest -n auto) while staying out of reach of a solve that holds the GIL (1x).
SPEEDUP_FLOOR = 2.0

# Solves long enough (about 0.09 s on Apple silicon) for the main thread to call into them.
BUSY_WAYPOINTS = {tsqp.PIQPSolver: 4000, tsqp.OSQPEigenSolver: 1000}
BUSY_ATTEMPTS = 10  # rounds the main thread may miss the solve in, before the test fails
BUSY_POLL_S = 0.0005  # between the main thread's probes for the solve (s)


def _qps(count: int, waypoints: int = WAYPOINTS) -> list[TrajectoryQP]:
    return [trajectory_qp(waypoints, seed) for seed in range(count)]


def _solve(solver: tsqp.QPSolver) -> bool:
    return solver.solve()


def _serial(solvers: list[tsqp.QPSolver]) -> list[bool]:
    return [solver.solve() for solver in solvers]


def _pooled(solvers: list[tsqp.QPSolver]) -> list[bool]:
    with ThreadPoolExecutor(THREADS) as pool:
        return list(pool.map(_solve, solvers))


@pytest.mark.parametrize("solver_type", SOLVERS)
def test_pool_solutions_are_the_serial_ones(solver_type: type[tsqp.QPSolver]):
    qps = _qps(BATCH)
    serial = [loaded(solver_type, qp) for qp in qps]
    pooled = [loaded(solver_type, qp) for qp in qps]
    assert all(_serial(serial))
    assert all(_pooled(pooled))
    for one, other in zip(serial, pooled, strict=True):
        np.testing.assert_array_equal(
            np.asarray(other.getSolution()), np.asarray(one.getSolution())
        )
        assert other.getSolverStatus() == one.getSolverStatus()


def _batch_time(solver_type: type[tsqp.QPSolver], qps: list[TrajectoryQP], run) -> float:
    best = np.inf
    for _ in range(REPEATS):
        solvers = [loaded(solver_type, qp) for qp in qps]
        start = time.perf_counter()
        assert all(run(solvers))
        best = min(best, time.perf_counter() - start)
    return best


@pytest.mark.parametrize("solver_type", SOLVERS)
def test_pool_is_faster_than_serial(solver_type: type[tsqp.QPSolver]):
    qps = _qps(BATCH)
    serial = _batch_time(solver_type, qps, _serial)
    pooled = _batch_time(solver_type, qps, _pooled)
    speedup = serial / pooled
    assert speedup >= SPEEDUP_FLOOR, (
        f"{THREADS} threads: {speedup:.2f}x over the serial loop "
        f"(serial {serial * 1e3:.1f} ms, pool {pooled * 1e3:.1f} ms), below {SPEEDUP_FLOOR}x"
    )


# Every binding that reads or writes the solver's state, each called the way it succeeds when the
# solver is idle. setWarmStart(QPProblem) is left out: it needs a convexified problem, and it is
# guarded by the same check as the update methods.
def _common_calls(qp: TrajectoryQP) -> dict[str, Callable[[tsqp.QPSolver], object]]:
    return {
        "solve": lambda s: s.solve(),
        "init": lambda s: s.init(qp.n_vars, qp.n_rows),
        "clear": lambda s: s.clear(),
        "getSolution": lambda s: s.getSolution(),
        "getSolverStatus": lambda s: s.getSolverStatus(),
        "updateHessianMatrix": lambda s: s.updateHessianMatrix(qp.hessian),
        "updateGradient": lambda s: s.updateGradient(qp.gradient),
        "updateLowerBound": lambda s: s.updateLowerBound(qp.lower),
        "updateUpperBound": lambda s: s.updateUpperBound(qp.upper),
        "updateBounds": lambda s: s.updateBounds(qp.lower, qp.upper),
        "updateLinearConstraintsMatrix": lambda s: s.updateLinearConstraintsMatrix(qp.matrix),
        "verbosity (get)": lambda s: s.verbosity,
        "verbosity (set)": lambda s: setattr(s, "verbosity", 0),
    }


def _piqp_calls(qp: TrajectoryQP) -> dict[str, Callable[[tsqp.PIQPSolver], object]]:
    return {
        "settings (get)": lambda s: s.settings,
        "settings (set)": lambda s: setattr(s, "settings", tsqp.PIQPSolver.defaultSettings()),
        "reusedSetup": lambda s: s.reusedSetup(),
        "equalityRows": lambda s: s.equalityRows(),
        "inequalityRows": lambda s: s.inequalityRows(),
        "numVars": lambda s: s.numVars(),
        "numConstraints": lambda s: s.numConstraints(),
    }


def _osqp_calls(qp: TrajectoryQP) -> dict[str, Callable[[tsqp.OSQPEigenSolver], object]]:
    return {
        "setWarmStart (bool)": lambda s: s.setWarmStart(True),
        "getWarmStart": lambda s: s.getWarmStart(),
        "setMaxIteration": lambda s: s.setMaxIteration(4000),
        "getMaxIteration": lambda s: s.getMaxIteration(),
    }


def _calls(solver_type: type[tsqp.QPSolver], qp: TrajectoryQP) -> dict[str, Callable]:
    own = _piqp_calls(qp) if solver_type is tsqp.PIQPSolver else _osqp_calls(qp)
    return {**_common_calls(qp), **own}


def _refused_in_one_solve(
    solver_type: type[tsqp.QPSolver], qp: TrajectoryQP, calls: dict[str, Callable]
) -> list[str]:
    """Make every call while another thread is inside one solve(); the names of those refused.

    A call that is not refused either found the solve already over (another thread's solve ends
    when it leaves the registry, which the main thread cannot see coming) or met a missing guard.
    Either way the round is void, as the call ran on the solver: the next round loads a new one.
    A missing guard voids every round and fails the test; a loaded machine voids only some.
    """
    for _ in range(BUSY_ATTEMPTS):
        solver = loaded(solver_type, qp)
        refused: list[str] = []
        with ThreadPoolExecutor(1) as pool:
            future: Future[bool] = pool.submit(solver.solve)
            while not future.done():  # until the main thread sees the solve
                try:
                    solver.getSolverStatus()
                except tsqp.QPSolverBusyError:
                    break
                time.sleep(BUSY_POLL_S)
            else:
                continue  # the solve ended before the main thread saw it
            for name, call in calls.items():
                try:
                    call(solver)
                except tsqp.QPSolverBusyError as error:
                    assert "another thread" in str(error)
                    refused.append(name)
                else:
                    break
            future.result()
        if refused == list(calls):
            return refused
    return refused


@pytest.mark.parametrize("solver_type", SOLVERS)
def test_a_solver_in_solve_refuses_every_call(solver_type: type[tsqp.QPSolver]):
    qp = trajectory_qp(BUSY_WAYPOINTS[solver_type], seed=0)
    calls = _calls(solver_type, qp)

    assert _refused_in_one_solve(solver_type, qp, calls) == list(calls)


@pytest.mark.parametrize("solver_type", SOLVERS)
def test_a_solver_is_usable_after_another_threads_solve(solver_type: type[tsqp.QPSolver]):
    qp = trajectory_qp(WAYPOINTS, seed=0)
    threaded, serial = loaded(solver_type, qp), loaded(solver_type, qp)
    with ThreadPoolExecutor(1) as pool:
        assert pool.submit(threaded.solve).result()
    assert serial.solve()
    np.testing.assert_array_equal(
        np.asarray(threaded.getSolution()), np.asarray(serial.getSolution())
    )
    assert threaded.updateGradient(-qp.gradient)
    assert threaded.solve()


def test_busy_error_is_a_runtime_error():
    assert issubclass(tsqp.QPSolverBusyError, RuntimeError)
