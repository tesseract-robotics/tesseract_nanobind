"""QP solvers on several threads: independent solvers run in parallel, one solver refuses a second.

`solve()`, `jvp()` and `vjp()` release the GIL (#539), so a thread pool solves independent QPs in
parallel. One solver is not thread-safe: while a thread is inside it, every other thread that
touches it gets `QPSolverBusyError` instead of a data race.

The refusals are tested from inside a `TrustRegionSQPSolver.solve`: its callback runs Python while
the solve still owns the QP solver, so the test decides how long the solver is busy.
"""

from __future__ import annotations

import threading
import time
from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from typing import override

import numpy as np
import pytest
import scipy.sparse

from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics import trajopt_sqp as tsqp

from .piqp_stage_qp import N_VARS, StageQP, load, piqp_solver, stage_qp

# s; every test here takes well under a second. The bound turns a deadlock into a failure.
TEST_TIMEOUT_S = 60
pytestmark = pytest.mark.timeout(TEST_TIMEOUT_S)

# s; how long one thread waits for the other to reach its step of a test.
HANDSHAKE_TIMEOUT_S = 20.0

N_THREADS = 4
N_QPS = 32
# The gradient of QP i is the test QP's plus this times i: 32 QPs with 32 solutions.
GRADIENT_STEP = 0.01

# OSQP adapts rho on wall-clock time by default, so two runs of one QP differ in the last digits
# (setAdaptiveRhoInterval's docstring). A fixed interval makes a solve a function of its data.
OSQP_RHO_INTERVAL = 25


def _osqp_solver() -> tsqp.OSQPEigenSolver:
    solver = tsqp.OSQPEigenSolver()
    solver.setAdaptiveRhoInterval(OSQP_RHO_INTERVAL)
    return solver


def _piqp_solver() -> tsqp.PIQPSolver:
    return piqp_solver(tsqp.PIQPKKTSolver.sparse_ldlt, enable_derivatives=True)


SOLVER_FACTORIES = [
    pytest.param(_osqp_solver, id="OSQPEigenSolver"),
    pytest.param(_piqp_solver, id="PIQPSolver"),
]


def _batch() -> list[StageQP]:
    qp = stage_qp()
    return [qp.with_gradient(qp.gradient + GRADIENT_STEP * i) for i in range(N_QPS)]


def _loaded(make_solver: Callable[[], tsqp.QPSolver]) -> list[tsqp.QPSolver]:
    """One fresh solver per QP of the batch: OSQP warm-starts a second solve from the first."""
    solvers = []
    for qp in _batch():
        solver = make_solver()
        load(solver, qp)
        solvers.append(solver)
    return solvers


# ---------------------------------------------------------------- independent solvers


@pytest.mark.parametrize("make_solver", SOLVER_FACTORIES)
def test_a_thread_pool_gives_the_serial_solutions(make_solver):
    serial, pooled = _loaded(make_solver), _loaded(make_solver)

    assert all([solver.solve() for solver in serial])
    with ThreadPoolExecutor(N_THREADS) as pool:
        assert all(pool.map(lambda solver: solver.solve(), pooled))

    solutions = [solver.getSolution() for solver in serial]
    for expected, solver in zip(solutions, pooled, strict=True):
        np.testing.assert_array_equal(solver.getSolution(), expected)
    assert not np.array_equal(solutions[0], solutions[-1]), "the batch repeats one QP"


def test_a_thread_pool_gives_the_serial_derivatives():
    serial, pooled = _loaded(_piqp_solver), _loaded(_piqp_solver)
    for solver in serial + pooled:
        assert solver.solve()
    direction, weights = np.ones(N_VARS), np.arange(N_VARS, dtype=float)

    def differentiate(solver: tsqp.PIQPSolver) -> tuple[np.ndarray, np.ndarray]:
        sparse = solver.solver()
        assert sparse.jvp(dc=direction) == tsqp.PIQPStatus.PIQP_SOLVED
        assert sparse.vjp(grad_x=weights) == tsqp.PIQPStatus.PIQP_SOLVED
        return sparse.jvp_result().x, sparse.vjp_result().c

    expected = [differentiate(solver) for solver in serial]
    with ThreadPoolExecutor(N_THREADS) as pool:
        actual = list(pool.map(differentiate, pooled))

    for (expected_x, expected_c), (actual_x, actual_c) in zip(expected, actual, strict=True):
        np.testing.assert_array_equal(actual_x, expected_x)
        np.testing.assert_array_equal(actual_c, expected_c)


# ---------------------------------------------------------------- one solver, two threads


def _problem() -> tsqp.TrajOptQPProblem:
    nodes = ti.createNodesVariables(
        "trajectory",
        ["j0"],
        [np.array([0.0]), np.array([0.3])],
        ti.toBounds(-np.ones(1), np.ones(1)),
    )
    joints = [node.getVar("joints") for node in nodes.getNodes()]
    problem = tsqp.TrajOptQPProblem(nodes)
    problem.addConstraintSet(ti.JointPosConstraint(np.array([0.0]), joints[0], np.ones(1), "Start"))
    problem.addCostSet(
        ti.JointVelConstraint(np.zeros(1), joints, np.ones(1), "Velocity"),
        tsqp.CostPenaltyType.SQUARED,
    )
    problem.setup()
    return problem


@pytest.mark.parametrize("solver_type", [tsqp.OSQPEigenSolver, tsqp.PIQPSolver])
def test_warm_start_requires_a_live_convex_problem(solver_type):
    problem = _problem()
    solver = solver_type()
    assert solver.init(2, 2)
    assert solver.clear()
    # setup() has two physical variables but no QP rows before convexify().
    assert problem.getNumNLPVars() == 2
    assert problem.getNumQPVars() == 0
    with pytest.raises(tsqp.QPSizeError):
        solver.setWarmStart(problem)
    problem.convexify()
    assert solver.init(problem.getNumQPVars(), problem.getNumQPConstraints())
    assert solver.setWarmStart(problem)


class _Callback(tsqp.SQPCallback):
    """Runs `action` once, at the first callback of a solve."""

    def __init__(self, action: Callable[[], None]):
        super().__init__()
        self._action: Callable[[], None] | None = action

    @override
    def execute(self, problem, sqp_results):
        action, self._action = self._action, None
        if action is not None:
            action()
        return True


@contextmanager
def _busy(qp_solver: tsqp.QPSolver) -> Iterator[None]:
    """`qp_solver` inside another thread's `TrustRegionSQPSolver.solve` for the whole block."""
    entered, leave = threading.Event(), threading.Event()

    def hold():
        entered.set()
        assert leave.wait(HANDSHAKE_TIMEOUT_S)

    sqp = tsqp.TrustRegionSQPSolver(qp_solver)
    callback = _Callback(hold)
    sqp.registerCallback(callback)
    with ThreadPoolExecutor(1) as pool:
        solve = pool.submit(sqp.solve, _problem())
        try:
            assert entered.wait(HANDSHAKE_TIMEOUT_S)
            yield
        finally:
            leave.set()
        solve.result(HANDSHAKE_TIMEOUT_S)


_IDENTITY = scipy.sparse.identity(2, format="csr")
_VECTOR = np.zeros(2)

# Every public member of the solver classes, as a call with arguments nanobind can convert: the
# refusal comes before any check of their values.
_QP_SOLVER_CALLS: dict[str, Callable[[tsqp.QPSolver], object]] = {
    "init": lambda s: s.init(2, 2),
    "clear": lambda s: s.clear(),
    "solve": lambda s: s.solve(),
    "getSolution": lambda s: s.getSolution(),
    "getSolverStatus": lambda s: s.getSolverStatus(),
    "getNumVars": lambda s: s.getNumVars(),
    "getNumConstraints": lambda s: s.getNumConstraints(),
    "updateHessianMatrix": lambda s: s.updateHessianMatrix(_IDENTITY),
    "updateGradient": lambda s: s.updateGradient(_VECTOR),
    "updateLowerBound": lambda s: s.updateLowerBound(_VECTOR),
    "updateUpperBound": lambda s: s.updateUpperBound(_VECTOR),
    "updateBounds": lambda s: s.updateBounds(_VECTOR, _VECTOR),
    "updateLinearConstraintsMatrix": lambda s: s.updateLinearConstraintsMatrix(_IDENTITY),
    "setWarmStart": lambda s: s.setWarmStart(_problem()),
    "verbosity": lambda s: s.verbosity,
}
_OSQP_CALLS = _QP_SOLVER_CALLS | {
    "setPolish": lambda s: s.setPolish(True),
    "getPolish": lambda s: s.getPolish(),
    "getWarmStart": lambda s: s.getWarmStart(),
    "setAdaptiveRho": lambda s: s.setAdaptiveRho(True),
    "getAdaptiveRho": lambda s: s.getAdaptiveRho(),
    "setAdaptiveRhoInterval": lambda s: s.setAdaptiveRhoInterval(OSQP_RHO_INTERVAL),
    "getAdaptiveRhoInterval": lambda s: s.getAdaptiveRhoInterval(),
    "setMaxIteration": lambda s: s.setMaxIteration(100),
    "getMaxIteration": lambda s: s.getMaxIteration(),
    "setAbsoluteTolerance": lambda s: s.setAbsoluteTolerance(1e-4),
    "getAbsoluteTolerance": lambda s: s.getAbsoluteTolerance(),
    "setRelativeTolerance": lambda s: s.setRelativeTolerance(1e-4),
    "getRelativeTolerance": lambda s: s.getRelativeTolerance(),
    "setVerbosity": lambda s: s.setVerbosity(False),
    "getVerbosity": lambda s: s.getVerbosity(),
}
_PIQP_CALLS = _QP_SOLVER_CALLS | {
    "settings": lambda s: s.settings,
    "reusedSetup": lambda s: s.reusedSetup(),
    "solver": lambda s: s.solver(),
    "equalityRows": lambda s: s.equalityRows(),
    "inequalityRows": lambda s: s.inequalityRows(),
    "numVars": lambda s: s.numVars(),
    "numConstraints": lambda s: s.numConstraints(),
}
_PIQP_SPARSE_CALLS: dict[str, Callable[[tsqp.PIQPSparseSolver], object]] = {
    "result": lambda s: s.result(),
    "jvp": lambda s: s.jvp(dc=_VECTOR),
    "jvp_result": lambda s: s.jvp_result(),
    "vjp": lambda s: s.vjp(grad_x=_VECTOR),
    "vjp_result": lambda s: s.vjp_result(),
}
# Static: they touch no solver
_STATIC = {"defaultSettings"}


def _public(cls: type) -> set[str]:
    return {name for name in dir(cls) if not name.startswith("_")} - _STATIC


@pytest.mark.parametrize(
    ("cls", "calls"),
    [
        (tsqp.QPSolver, _QP_SOLVER_CALLS),
        (tsqp.OSQPEigenSolver, _OSQP_CALLS),
        (tsqp.PIQPSolver, _PIQP_CALLS),
        (tsqp.PIQPSparseSolver, _PIQP_SPARSE_CALLS),
    ],
)
def test_the_refusal_tests_cover_every_public_member(cls, calls):
    """A member bound later without the guard would race silently; here it fails by name."""
    assert set(calls) == _public(cls)


@pytest.mark.parametrize("name", sorted(_OSQP_CALLS))
def test_osqp_refuses_a_second_thread(name):
    solver = _osqp_solver()
    with _busy(solver), pytest.raises(tsqp.QPSolverBusyError):
        _OSQP_CALLS[name](solver)


@pytest.mark.parametrize("name", sorted(_PIQP_CALLS))
def test_piqp_refuses_a_second_thread(name):
    solver = _piqp_solver()
    with _busy(solver), pytest.raises(tsqp.QPSolverBusyError):
        _PIQP_CALLS[name](solver)


@pytest.mark.parametrize("name", sorted(_PIQP_SPARSE_CALLS))
def test_the_solver_inside_piqp_shares_its_guard(name):
    """`solver()` hands out a part of the PIQPSolver: a reference taken before is refused too."""
    solver = _piqp_solver()
    sparse = solver.solver()
    with _busy(solver), pytest.raises(tsqp.QPSolverBusyError):
        _PIQP_SPARSE_CALLS[name](sparse)


@pytest.mark.parametrize("name", sorted(_QP_SOLVER_CALLS))
def test_the_base_class_methods_are_guarded(name):
    """OSQPEigenSolver and PIQPSolver redefine some; `QPSolver.solve(solver)` reaches the base's."""
    if name == "verbosity":
        call = tsqp.QPSolver.verbosity.__get__
    else:
        arguments = {
            "init": (2, 2),
            "updateHessianMatrix": (_IDENTITY,),
            "updateGradient": (_VECTOR,),
            "updateLowerBound": (_VECTOR,),
            "updateUpperBound": (_VECTOR,),
            "updateBounds": (_VECTOR, _VECTOR),
            "updateLinearConstraintsMatrix": (_IDENTITY,),
            "setWarmStart": (_problem(),),
        }.get(name, ())
        method = getattr(tsqp.QPSolver, name)

        def call(solver):
            return method(solver, *arguments)

    solver = _osqp_solver()
    with _busy(solver), pytest.raises(tsqp.QPSolverBusyError):
        call(solver)


def test_settings_held_from_before_are_readable_but_not_writable():
    """A solve reads `PIQPSolver.settings` and never writes them: only a write would race."""
    solver = _piqp_solver()
    settings = solver.settings
    eps_abs = settings.eps_abs
    with _busy(solver):
        assert settings.eps_abs == eps_abs
        with pytest.raises(tsqp.QPSolverBusyError):
            settings.eps_abs = 1.0
        with pytest.raises(tsqp.QPSolverBusyError):
            solver.settings = tsqp.PIQPSettings()
        with pytest.raises(tsqp.QPSolverBusyError):
            solver.verbosity = 1
    assert settings.eps_abs == eps_abs
    settings.eps_abs = 1.0
    assert solver.settings.eps_abs == 1.0


def test_settings_of_no_solver_are_never_refused():
    settings = tsqp.PIQPSettings()
    with _busy(_piqp_solver()):
        settings.eps_abs = 1.0
    assert settings.eps_abs == 1.0


@pytest.mark.parametrize("make_solver", SOLVER_FACTORIES)
def test_a_second_sqp_solver_cannot_share_a_busy_qp_solver(make_solver):
    """Every TrustRegionSQPSolver method that drives the QP solver from C++ is refused."""
    qp_solver = make_solver()
    other = tsqp.TrustRegionSQPSolver(qp_solver)
    other.init(_problem())
    with _busy(qp_solver):
        for enter in (
            lambda: other.init(_problem()),
            lambda: other.solve(_problem()),
            other.stepSQPSolver,
            other.runTrustRegionLoop,
            other.solveQPProblem,
        ):
            with pytest.raises(tsqp.QPSolverBusyError):
                enter()


@pytest.mark.parametrize("make_solver", SOLVER_FACTORIES)
def test_a_callback_may_read_the_qp_solver_of_its_own_solve(make_solver):
    """The callback runs on the thread that owns the solver, between two QPs: nothing races."""
    qp_solver = make_solver()
    seen = []
    sqp = tsqp.TrustRegionSQPSolver(qp_solver)
    callback = _Callback(lambda: seen.append(np.array(qp_solver.getSolution())))
    sqp.registerCallback(callback)

    sqp.solve(_problem())

    assert len(seen) == 1
    assert np.isfinite(seen[0]).all()


@pytest.mark.parametrize("method", ["solve", "stepSQPSolver"])
def test_a_solve_that_raises_gives_the_solver_back(method):
    class CallbackError(Exception):
        pass

    def fail():
        raise CallbackError

    qp_solver = _piqp_solver()
    sqp = tsqp.TrustRegionSQPSolver(qp_solver)
    callback = _Callback(fail)
    sqp.registerCallback(callback)
    problem = _problem()
    sqp.init(problem)
    with pytest.raises(CallbackError):
        sqp.solve(problem) if method == "solve" else sqp.stepSQPSolver()

    with ThreadPoolExecutor(1) as pool:
        pool.submit(qp_solver.getSolverStatus).result(HANDSHAKE_TIMEOUT_S)


@pytest.mark.parametrize("make_solver", SOLVER_FACTORIES)
def test_a_direct_solve_refuses_a_second_thread(make_solver):
    """Without an SQP solve around it: `solve()` itself marks the solver busy.

    A solve of the test QP is too short to aim at, so one thread repeats it until the other has
    been refused. Reading the status never makes the solver busy, so only the reader can be.
    """
    solver = make_solver()
    load(solver, stage_qp())
    refused = threading.Event()
    deadline = time.monotonic() + HANDSHAKE_TIMEOUT_S

    def solve_until_refused():
        while not refused.is_set() and time.monotonic() < deadline:
            solver.solve()

    with ThreadPoolExecutor(1) as pool:
        solving = pool.submit(solve_until_refused)
        while not solving.done():
            try:
                solver.getSolverStatus()
            except tsqp.QPSolverBusyError:
                refused.set()
                break
        solving.result(HANDSHAKE_TIMEOUT_S)
    assert refused.is_set(), "no read was refused: solve() held the GIL or did not mark the solver"
    assert solver.solve()


@pytest.mark.parametrize("method", ["solve", "stepSQPSolver"])
@pytest.mark.parametrize("other_thread", [False, True])
@pytest.mark.parametrize("member", ["qp_solver", "qp_problem"])
def test_sqp_keeps_its_active_solver_and_problem(method, other_thread, member):
    qp = _piqp_solver()
    problem = _problem()
    sqp = tsqp.TrustRegionSQPSolver(qp)
    replacement = _piqp_solver() if member == "qp_solver" else _problem()
    observed = []

    def attempt_swap():
        with pytest.raises(tsqp.QPSolverBusyError):
            setattr(sqp, member, replacement)

    def callback_action():
        # Both references must stay stable until the native step returns.
        if other_thread:
            with ThreadPoolExecutor(1) as pool:
                pool.submit(attempt_swap).result(HANDSHAKE_TIMEOUT_S)
        else:
            attempt_swap()
        assert sqp.qp_solver is qp
        assert sqp.qp_problem is problem
        observed.append(qp.getNumVars())

    callback = _Callback(callback_action)
    sqp.registerCallback(callback)
    sqp.init(problem)
    if method == "solve":
        sqp.solve(problem)
    else:
        sqp.stepSQPSolver()
    assert observed == [problem.getNumQPVars()]

    setattr(sqp, member, replacement)
    assert getattr(sqp, member) is replacement


def test_an_idle_wrapper_can_detach_from_a_busy_solver() -> None:
    qp = _piqp_solver()
    idle = tsqp.TrustRegionSQPSolver(qp)
    replacement = _piqp_solver()
    with _busy(qp):
        idle.qp_solver = replacement
        assert idle.qp_solver is replacement
