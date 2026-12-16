"""Independent QPs from a thread pool against the serial loop (#539).

M independent solvers, each with its own trajectory QP (9 variables per waypoint, its own
gradient), solved serially and from a ThreadPoolExecutor of 4 and 8 threads; each mode's time is
the best of REPEATS batches, solver construction and loading outside the timer. The sizes are
#539's rows. Every mode's solutions are bitwise the serial ones
(tests/trajopt_sqp/test_qp_solver_threads.py checks that in the normal suite).

Asserts #539's acceptance: at least MIN_SPEEDUP_4_THREADS on 4 threads for every size whose
serial solve takes MIN_SOLVE_S or more. Writes the table to build/qp_solver_threads.md.

Run with:
    pixi run pytest tests/benchmarks/test_qp_solver_threads.py -s
"""

from __future__ import annotations

import platform
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics import trajopt_sqp as tsqp

from ..trajopt_sqp.trajectory_qp import JOINTS, TrajectoryQP, loaded, trajectory_qp

THREAD_COUNTS = (4, 8)
REPEATS = 5  # best of 5 batches per mode
# (waypoints, M): #539's sizes (204, 680, 1700 and 17000 variables) to the nearest waypoint.
SIZES = ((23, 256), (76, 128), (189, 64), (1889, 16))
MIN_SOLVE_S = 1e-3  # #539: the pool's speedup is claimed for QPs of 1 ms and more
MIN_SPEEDUP_4_THREADS = 3.0  # #539's acceptance
REPORT = Path(__file__).resolve().parents[2] / "build" / "qp_solver_threads.md"


@dataclass(frozen=True)
class Row:
    solver: str
    n_vars: int
    batch: int
    per_qp_s: float
    speedup: dict[int, float]


def _batch_time(
    solver_type: type[tsqp.QPSolver],
    qps: list[TrajectoryQP],
    run: Callable[[list[tsqp.QPSolver]], list[bool]],
) -> tuple[float, list[np.ndarray]]:
    best = np.inf
    solutions: list[np.ndarray] = []
    for _ in range(REPEATS):
        solvers = [loaded(solver_type, qp) for qp in qps]
        start = time.perf_counter()
        ok = run(solvers)
        best = min(best, time.perf_counter() - start)
        assert all(ok)
        solutions = [np.asarray(solver.getSolution()) for solver in solvers]
    return best, solutions


def _serial(solvers: list[tsqp.QPSolver]) -> list[bool]:
    return [solver.solve() for solver in solvers]


def _pool(threads: int) -> Callable[[list[tsqp.QPSolver]], list[bool]]:
    def run(solvers: list[tsqp.QPSolver]) -> list[bool]:
        with ThreadPoolExecutor(threads) as pool:
            return list(pool.map(lambda solver: solver.solve(), solvers))

    return run


def _measure(solver_type: type[tsqp.QPSolver]) -> list[Row]:
    rows = []
    for waypoints, batch in SIZES:
        qps = [trajectory_qp(waypoints, seed) for seed in range(batch)]
        serial, reference = _batch_time(solver_type, qps, _serial)
        speedup = {}
        for threads in THREAD_COUNTS:
            pooled, solutions = _batch_time(solver_type, qps, _pool(threads))
            for one, other in zip(reference, solutions, strict=True):
                np.testing.assert_array_equal(other, one)
            speedup[threads] = serial / pooled
        rows.append(Row(solver_type.__name__, waypoints * JOINTS, batch, serial / batch, speedup))
    return rows


def _milliseconds(seconds: float) -> str:
    """Two significant digits, without an exponent."""
    ms = seconds * 1e3
    return f"{ms:.0f}" if ms >= 10 else f"{ms:.2g}"


def _table(rows: list[Row]) -> str:
    header = "| Solver | QP variables | M | Time per QP | " + " | ".join(
        f"Pool, {threads} threads" for threads in THREAD_COUNTS
    )
    lines = [header + " |", "| --- " * (4 + len(THREAD_COUNTS)) + "|"]
    for row in rows:
        speedups = " | ".join(f"{row.speedup[threads]:.1f}x" for threads in THREAD_COUNTS)
        lines.append(
            f"| {row.solver} | {row.n_vars} | {row.batch} | {_milliseconds(row.per_qp_s)} ms | {speedups} |"
        )
    return "\n".join(lines)


@pytest.fixture(scope="module")
def report():
    rows: list[Row] = []
    yield rows
    REPORT.parent.mkdir(parents=True, exist_ok=True)
    text = f"{platform.platform()}, {platform.machine()}; best of {REPEATS} batches per mode\n\n{_table(rows)}\n"
    REPORT.write_text(text)
    print("\n" + text)


@pytest.mark.timeout(1800)
@pytest.mark.parametrize("solver_type", [tsqp.PIQPSolver, tsqp.OSQPEigenSolver])
def test_pool_speedup(solver_type: type[tsqp.QPSolver], report: list[Row]):
    rows = _measure(solver_type)
    report.extend(rows)
    for row in rows:
        if row.per_qp_s >= MIN_SOLVE_S:
            assert row.speedup[4] >= MIN_SPEEDUP_4_THREADS, (
                f"{row.solver}, {row.n_vars} variables ({row.per_qp_s * 1e3:.2g} ms per QP): "
                f"{row.speedup[4]:.2f}x on 4 threads, below {MIN_SPEEDUP_4_THREADS}x"
            )
