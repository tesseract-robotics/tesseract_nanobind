"""Stack operations consume the same rigid poses as Isometry3d(matrix) (#599)."""

from collections.abc import Callable

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics.common import (
    EIGEN_DEFAULT_PREC,
    Isometry3d,
    NotRotationError,
    apply_directions_each,
    orthonormality_residual_each,
    rotation_determinant_each,
)


@pytest.mark.parametrize(
    "consume",
    [
        lambda t: Isometry3d().compose_each(t),
        lambda t: Isometry3d().precompose_each(t),
        lambda t: apply_directions_each(t, np.ones((len(t), 3))),
    ],
    ids=["compose", "precompose", "directions"],
)
@pytest.mark.parametrize("row", [0, 1, 2])
@pytest.mark.parametrize("stride", [1, 2])
@pytest.mark.parametrize(
    ("i", "j", "value"),
    [
        (0, 0, 2.0),
        (0, 1, 2 * EIGEN_DEFAULT_PREC),
        (1, 1, -1.0),
        (2, 1, np.nan),
        (0, 3, np.inf),
        (3, 0, EIGEN_DEFAULT_PREC),
        (3, 3, 0.0),
    ],
    ids=["scale", "shear", "reflection", "nan", "translation", "projective", "bottom_right"],
)
def test_invalid_row_rejects_entire_stack(
    consume: Callable[[NDArray[np.float64]], object],
    row: int,
    stride: int,
    i: int,
    j: int,
    value: float,
) -> None:
    stack = np.tile(np.eye(4), (3 * stride, 1, 1))[::stride]
    stack[row, i, j] = value
    before = stack.copy()
    with pytest.raises(NotRotationError, match=rf"transforms\[{row}\]"):
        consume(stack)
    np.testing.assert_array_equal(stack, before)


def test_diagnostics_still_identify_defects() -> None:
    stack = np.tile(np.eye(4), (6, 1, 1))[::2]
    stack[0, 0, 0] = -1.0
    stack[1, 0, 0] = 2.0
    stack[2, 0, 0] = np.nan
    np.testing.assert_array_equal(rotation_determinant_each(stack), [-1.0, 2.0, np.nan])
    np.testing.assert_array_equal(orthonormality_residual_each(stack), [0.0, 3.0, np.nan])


@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
def test_nonfinite_translation_is_identified_even_for_directions(value: float) -> None:
    stack = np.tile(np.eye(4), (2, 1, 1))
    stack[1, 2, 3] = value
    with pytest.raises(NotRotationError, match="translation.*not finite"):
        Isometry3d(stack[1])
    with pytest.raises(NotRotationError, match=r"transforms\[1\].*translation.*not finite"):
        apply_directions_each(stack, np.ones((2, 3)))


def test_stack_at_precision_bound_matches_scalar_without_projection() -> None:
    stack = np.tile(np.eye(4), (4, 1, 1))[::2]
    stack[1, 0, 1] = EIGEN_DEFAULT_PREC
    vectors = np.ones((2, 3))
    pose = Isometry3d(stack[1])
    np.testing.assert_array_equal(pose.compose_each(stack)[1], (pose * pose).matrix)
    np.testing.assert_array_equal(pose.precompose_each(stack)[1], (pose * pose).matrix)
    np.testing.assert_array_equal(
        apply_directions_each(stack, vectors)[1], pose.apply_directions(vectors[1:])[0]
    )
