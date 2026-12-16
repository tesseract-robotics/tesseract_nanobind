"""OSQP writes nothing to the process's stdout, whatever `setVerbosity` says (#455).

OSQP 1.0.0 prints with `printf`, and its polishing step printed "Polishing not needed - no active
set detected at optimal point" on every QP whose solution has no active constraint, also with
verbosity off. trajopt builds OSQP with its messages on stderr and that message behind
`settings->verbose` (trajopt#636). The solve runs in a child process so the test reads the bytes
the C library wrote to file descriptor 1, which `capsys` and `capfd` of the parent do not see
reliably under xdist.
"""

import subprocess
import sys

from tests.trajopt_sqp.child_stderr import child_stderr

POLISH_MESSAGE = b"Polishing not needed - no active set detected at optimal point"

# A residual cost r(x) = x + 0.1 x^3 - b whose steps stay inside the trust box: every QP's solution
# has no active constraint, so OSQP's polishing finds no active set on each solve.
CHILD = r"""
import sys

import numpy as np
from scipy.sparse import csr_matrix

from tesseract_robotics.trajopt_ifopt import Bounds, ConstraintSet, createNodesVariables
from tesseract_robotics.trajopt_sqp import (
    CostPenaltyType,
    OSQPEigenSolver,
    SQPStatus,
    TrajOptQPProblem,
    TrustRegionSQPSolver,
)

N = 3
B = np.array([0.1, -0.2, 0.05])


class Residual(ConstraintSet):
    def __init__(self):
        super().__init__("residual", N)

    def x(self):
        return np.asarray(self.getVariables().getValues())

    def getValues(self):
        return self.x() + 0.1 * self.x() ** 3 - B

    def getJacobian(self):
        return csr_matrix(np.diag(1.0 + 0.3 * self.x() ** 2))

    def getBounds(self):
        return [Bounds(0.0, 0.0)] * N

    def getCoefficients(self):
        return np.ones(N)

    def update(self):
        return N


variables = createNodesVariables(
    "x", ["x0", "x1", "x2"], [np.zeros(N)], [Bounds(-np.inf, np.inf)] * N
)
problem = TrajOptQPProblem(variables)
problem.addCostSet(Residual(), CostPenaltyType.SQUARED)
problem.setup()
qp = OSQPEigenSolver()
qp.setAbsoluteTolerance(1e-9)
qp.setRelativeTolerance(1e-9)
qp.setMaxIteration(100000)
qp.setWarmStart(True)
qp.setPolish(True)
qp.setVerbosity(sys.argv[1] == "verbose")
solver = TrustRegionSQPSolver(qp)
solver.verbose = False
solver.params.min_approx_improve = 1e-20
solver.params.min_approx_improve_frac = 0.0
solver.params.initial_trust_box_size = 1.0
assert solver.init(problem)
for _ in range(20):
    solver.stepSQPSolver()
    if solver.getStatus() != SQPStatus.RUNNING:
        break
assert solver.getStatus() == SQPStatus.CONVERGED, solver.getStatus()
"""


def _solve(verbosity: str) -> subprocess.CompletedProcess[bytes]:
    proc = subprocess.run(
        [sys.executable, "-c", CHILD, verbosity], capture_output=True, timeout=600
    )
    assert proc.returncode == 0, child_stderr(proc.stderr.decode(errors="replace"))
    return proc


def test_quiet_solve_writes_nothing_to_stdout_or_the_polish_message():
    proc = _solve("quiet")
    assert proc.stdout == b""
    assert POLISH_MESSAGE not in proc.stderr


def test_verbose_solve_logs_to_stderr_only():
    proc = _solve("verbose")
    assert proc.stdout == b""
    assert POLISH_MESSAGE in proc.stderr
