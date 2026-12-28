"""An analytic sphere evaluated point by point, in one NumPy callback, or in native C++."""

from collections.abc import Callable, Iterator
from functools import partial

import _batch_cpp as cpp
import numpy as np

from tesseract_robotics.geometry import (
    SignedDistanceField,
    createDiscreteSignedDistanceField,
    createSignedDistanceField,
)

from .timing import Calls, Case, Matrix, wall_time

GRID_SIDE = 16
DIMS = np.full(3, GRID_SIDE, dtype=np.int32)
HALF_WIDTH_M = 1.0
LOW_M = np.full(3, -HALF_WIDTH_M)
HIGH_M = np.full(3, HALF_WIDTH_M)
RADIUS_M = 0.6
# Eight roundings across a three-component norm and radius subtraction at the domain scale.
DISTANCE_ATOL_M = 8 * np.finfo(float).eps * np.linalg.norm(HIGH_M)


def _scalar(point: Matrix) -> float:
    return float(np.linalg.norm(point) - RADIUS_M)


def _batch(points: Matrix) -> Matrix:
    return np.linalg.norm(points, axis=1) - RADIUS_M


def _timers(
    scalar: Callable[[], SignedDistanceField],
    batch: Callable[[], SignedDistanceField],
    native: Callable[[], tuple[int, Matrix]],
) -> Calls:
    # A fresh field each time, so getDistances also samples the deferred field every time.
    return (
        wall_time(lambda: scalar().getDistances()),
        wall_time(lambda: batch().getDistances()),
        lambda: native()[0],
    )


def distance_fields() -> Iterator[tuple[int, Case]]:
    for create, direct in (
        (createDiscreteSignedDistanceField, cpp.sample_discrete),
        (createSignedDistanceField, cpp.sample_lazy),
    ):
        scalar_field = partial(create, _scalar, LOW_M, HIGH_M, DIMS)
        batch_field = partial(create, _batch, LOW_M, HIGH_M, DIMS, batched=True)
        native = partial(direct, RADIUS_M, LOW_M, HIGH_M, DIMS)
        expected = scalar_field().getDistances()
        assert len(expected) == GRID_SIDE**3
        for result in (batch_field().getDistances(), native()[1]):
            np.testing.assert_allclose(result, expected, rtol=0, atol=DISTANCE_ATOL_M)
        yield len(expected), (create.__name__, _timers(scalar_field, batch_field, native))
