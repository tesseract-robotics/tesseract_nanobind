"""The rotation error must be defined on SO(3) before quaternion conversion."""

import numpy as np
import pytest

from tesseract_robotics.common import EIGEN_DEFAULT_PREC, NotRotationError, calcRotationalError


@pytest.mark.parametrize("diagonal", [-1.0, 0.0, 2.0, np.nan, np.inf, -np.inf])
def test_rotational_error_rejects_invalid_basis(diagonal: float) -> None:
    with pytest.raises(NotRotationError, match="calcRotationalError"):
        calcRotationalError(np.diag([diagonal, 1.0, 1.0]))


def test_rotational_error_accepts_proper_half_turn_and_roundoff() -> None:
    error = calcRotationalError(np.diag([1.0, -1.0, -1.0]))
    np.testing.assert_allclose(np.linalg.norm(error), np.pi, rtol=0, atol=EIGEN_DEFAULT_PREC)
    # Scaling by a quarter of the allowed defect keeps the squared norm inside it.
    near_identity = np.diag([1 + EIGEN_DEFAULT_PREC / 4, 1.0, 1.0])
    np.testing.assert_array_equal(calcRotationalError(near_identity), np.zeros(3))
