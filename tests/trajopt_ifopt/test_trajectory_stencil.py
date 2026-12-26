"""A sparse stencil names possible entries, each at most once, like a dense Boolean mask."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray
from scipy.sparse import csr_matrix

from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics.trajopt_ifopt.python_constraints import PyTrajectoryConstraint


class _Delta(PyTrajectoryConstraint):
    """Signed displacement from the first to the second point."""

    def f(self, Q: NDArray[np.float64]) -> NDArray[np.float64]:
        return np.diff(Q[:, 0])

    def jacobian(self, Q: NDArray[np.float64]) -> NDArray[np.float64]:
        return np.array([[-1.0, 1.0]])


def test_duplicate_and_unsorted_mask_entries_do_not_scale_the_gradient() -> None:
    nodes = ti.createNodesVariables("arm", ["joint"], [np.zeros(1), np.ones(1)], [ti.Bounds(-2, 2)])
    joints = [node.getVar("joints") for node in nodes.getNodes()]
    mask = csr_matrix(([True, True, True], [1, 0, 0], [0, 3]), shape=(1, 2))
    constraint = _Delta("delta", joints, [-1], [1], stencil=mask)
    constraint.linkWithVariables(nodes)
    # Both split rows must have the derivative of q1 - q0.
    np.testing.assert_array_equal(constraint.getJacobian().toarray(), [[-1, 1], [-1, 1]])
    np.testing.assert_array_equal(mask.indices, [1, 0, 0])
