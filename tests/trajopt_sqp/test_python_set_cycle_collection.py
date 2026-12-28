"""A problem or solver that holds Python objects is collectable, and exits clean (gh-456).

nanobind hands C++ a `shared_ptr` that owns one reference to the Python object it was
converted from (`py_deleter`, nanobind stl/shared_ptr.h). A `TrajOptQPProblem` keeps such
references to every set added to it; a `TrustRegionSQPSolver` to its
problem, QP solver and callbacks. A Python subclass instance (a `ConstraintSet` or an
`SQPCallback`) reaches its module's globals through its class's methods, and those globals
hold the problem: a reference cycle with one edge in C++. Python's cyclic GC could not see
that edge, so the cycle was never collected; at exit nanobind reported every object in it as
leaked. Both types now report those references to the GC (tp_traverse) and release them
(tp_clear).

The exit checks run in a child process that keeps its objects in module globals until
interpreter exit and fails on any stderr output. The in-process checks build the cycle
directly and require `gc.collect()` to free it.
"""

from __future__ import annotations

import gc
import subprocess
import sys
import weakref

import numpy as np
import pytest
from scipy.sparse import csr_matrix

from tesseract_robotics.motion_planners_trajopt_ifopt import TrajOptIfoptPIQPSolverProfile
from tesseract_robotics.trajopt_ifopt import (
    Bounds,
    ConstraintSet,
    NodesVariables,
    createNodesVariables,
)
from tesseract_robotics.trajopt_sqp import (
    CostPenaltyType,
    PIQPSolver,
    SQPCallback,
    TrajOptQPProblem,
    TrustRegionSQPSolver,
)

# seconds: a child imports the bindings and runs one SQP step in about 1-2 s. A hang must fail the
# test, not the session, and 60 s leaves room for a loaded runner.
CHILD_TIMEOUT_S = 60.0
N_ROWS = 3  # rows of the residual set: one per joint of the single node

_COMMON = f"""\
import numpy as np
from scipy.sparse import csr_matrix
from tesseract_robotics.trajopt_ifopt import Bounds, ConstraintSet, createNodesVariables
from tesseract_robotics.trajopt_sqp import (
    CostPenaltyType, PIQPSolver, SQPCallback, TrajOptQPProblem, TrustRegionSQPSolver,
)

class Residual(ConstraintSet):
    def __init__(self):
        super().__init__("r", {N_ROWS})
    def getValues(self):
        return np.asarray(self.getVariables().getValues())
    def getJacobian(self):
        return csr_matrix(np.eye({N_ROWS}))
    def getBounds(self):
        return [Bounds(0.0, 0.0)] * {N_ROWS}
    def getCoefficients(self):
        return np.ones({N_ROWS})
    def update(self):
        return {N_ROWS}

class Continue(SQPCallback):
    def execute(self, problem, sqp_results):
        return True

variables = createNodesVariables(
    "x", ["a", "b", "c"], [np.ones({N_ROWS})], [Bounds(-np.inf, np.inf)] * {N_ROWS}
)
"""

# Each case leaves its objects in module globals: alive until interpreter teardown.
_ALIVE_AT_EXIT = {
    "problem with a Python cost set": """\
problem = TrajOptQPProblem(variables)
problem.addCostSet(Residual(), CostPenaltyType.SQUARED)
problem.setup()
""",
    "problem with a Python constraint set": """\
problem = TrajOptQPProblem(variables)
problem.addConstraintSet(Residual())
problem.setup()
""",
    "solver stepped on the problem, with a Python callback": """\
problem = TrajOptQPProblem(variables)
problem.addCostSet(Residual(), CostPenaltyType.SQUARED)
problem.setup()
solver = TrustRegionSQPSolver(PIQPSolver())
solver.registerCallback(Continue())
solver.init(problem)
solver.stepSQPSolver()
""",
}


@pytest.mark.parametrize("body", _ALIVE_AT_EXIT.values(), ids=_ALIVE_AT_EXIT.keys())
def test_alive_at_exit_prints_nothing(body: str) -> None:
    proc = subprocess.run(
        [sys.executable, "-c", _COMMON + body],
        capture_output=True,
        text=True,
        check=False,
        timeout=CHILD_TIMEOUT_S,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert proc.stderr == "", proc.stderr


class _Residual(ConstraintSet):
    def __init__(self) -> None:
        super().__init__("r", N_ROWS)
        self.owner: object = None

    def getValues(self) -> np.ndarray:
        return np.asarray(self.getVariables().getValues())

    def getJacobian(self) -> csr_matrix:
        return csr_matrix(np.eye(N_ROWS))

    def getBounds(self) -> list[Bounds]:
        return [Bounds(0.0, 0.0)] * N_ROWS

    def getCoefficients(self) -> np.ndarray:
        return np.ones(N_ROWS)

    def update(self) -> int:
        return N_ROWS


class _Continue(SQPCallback):
    def __init__(self) -> None:
        super().__init__()
        self.owner: object = None

    def execute(self, problem: object, sqp_results: object) -> bool:
        return True


def _variables() -> NodesVariables:
    return createNodesVariables(
        "x", ["a", "b", "c"], [np.ones(N_ROWS)], [Bounds(-np.inf, np.inf)] * N_ROWS
    )


@pytest.mark.parametrize("add", ["cost", "constraint"])
def test_cycle_through_a_problem_is_collected(add: str) -> None:
    """problem -(C++)-> residual -(attribute)-> problem: unreachable, so gc frees it."""
    problem = TrajOptQPProblem(_variables())
    residual = _Residual()
    if add == "cost":
        problem.addCostSet(residual, CostPenaltyType.SQUARED)
    else:
        problem.addConstraintSet(residual)
    residual.owner = problem
    alive = weakref.ref(residual)
    del problem, residual
    gc.collect()
    assert alive() is None, "the problem/set cycle survived gc.collect()"


def test_cycle_through_a_solver_is_collected() -> None:
    """solver -(C++)-> callback -(attribute)-> solver, with the problem's cycle behind it."""
    problem = TrajOptQPProblem(_variables())
    residual = _Residual()
    problem.addCostSet(residual, CostPenaltyType.SQUARED)
    problem.setup()
    solver = TrustRegionSQPSolver(PIQPSolver())
    callback = _Continue()
    solver.registerCallback(callback)
    solver.init(problem)
    solver.stepSQPSolver()
    callback.owner = solver
    residual.owner = solver
    alive_callback = weakref.ref(callback)
    alive_residual = weakref.ref(residual)
    del problem, residual, solver, callback
    gc.collect()
    assert alive_callback() is None, "the solver/callback cycle survived gc.collect()"
    assert alive_residual() is None, "the solver/problem/set cycle survived gc.collect()"


def test_a_callback_a_profile_still_lists_is_not_cleared() -> None:
    """A solver must not report a callback whose control block a live profile shares.

    The profile holds the callback through C++ only; if the solver reported that reference, the
    GC would judge the callback unreachable with the solver and clear its `__dict__` while the
    profile still hands it to every solver it creates.
    """
    profile = TrajOptIfoptPIQPSolverProfile()
    callback = _Continue()
    profile.callbacks = [callback]
    solver = profile.create()
    callback.owner = solver
    alive = weakref.ref(callback)
    del callback, solver
    gc.collect()
    kept = alive()
    assert kept is not None, "the profile's callback was freed"
    assert "owner" in vars(kept), "the GC cleared a callback the profile still holds"
    assert profile.createOptimizationCallbacks()[0] is kept


class _Boom(Exception):
    pass


class _Raising(SQPCallback):
    def __init__(self) -> None:
        super().__init__()
        self.owner: object = None

    def execute(self, problem: object, sqp_results: object) -> bool:
        raise _Boom("raised by a Python SQPCallback")


def test_a_solve_that_raises_leaves_its_cycle_collectable() -> None:
    """solve() hides its problem from the GC only while it runs, also when it raises."""
    problem = TrajOptQPProblem(_variables())
    residual = _Residual()
    problem.addCostSet(residual, CostPenaltyType.SQUARED)
    problem.setup()
    solver = TrustRegionSQPSolver(PIQPSolver())
    solver.registerCallback(_Raising())
    with pytest.raises(_Boom):
        solver.solve(problem)
    residual.owner = solver
    alive = weakref.ref(residual)
    del problem, residual, solver
    gc.collect()
    assert alive() is None, "the solver/problem/set cycle survived a solve that raised"


class _Collecting(SQPCallback):
    def __init__(self) -> None:
        super().__init__()
        self.calls = 0

    def execute(self, problem: object, sqp_results: object) -> bool:
        gc.collect()
        self.calls += 1
        return True


def test_gc_collect_inside_a_callback_during_solve() -> None:
    """A collection while solve() runs leaves the solver, its problem and its sets usable."""
    problem = TrajOptQPProblem(_variables())
    problem.addCostSet(_Residual(), CostPenaltyType.SQUARED)
    problem.setup()
    solver = TrustRegionSQPSolver(PIQPSolver())
    collecting = _Collecting()
    solver.registerCallback(collecting)
    solver.solve(problem)
    assert collecting.calls > 0, "the callback never ran"
    assert problem.getNLPCostNames() == ["r"]
    assert solver.qp_problem is problem


def test_a_reachable_problem_keeps_its_sets() -> None:
    """Traversal must not over-report: a problem still referenced keeps its set alive."""
    problem = TrajOptQPProblem(_variables())
    problem.addCostSet(_Residual(), CostPenaltyType.SQUARED)
    problem.setup()
    gc.collect()
    problem.convexify()
    assert problem.getNLPCostNames() == ["r"]


def test_profile_callback_cycle_is_collected_after_profile_release() -> None:
    """Releasing the last profile leaves the callback and its solver collectible."""
    profile = TrajOptIfoptPIQPSolverProfile()
    callback = _Continue()
    profile.callbacks = [callback]
    callback.owner = profile.create()
    alive = weakref.ref(callback)
    del callback, profile
    gc.collect()
    assert alive() is None
