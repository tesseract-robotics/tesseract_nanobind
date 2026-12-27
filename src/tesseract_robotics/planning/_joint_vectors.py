"""Validate joint-labelled vectors before native conversion and after planning."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

from tesseract_robotics.common import JointId
from tesseract_robotics.planning.errors import (
    DuplicateJointError,
    JointCountMismatchError,
    JointNamesRequiredError,
    JointNamesTypeError,
    JointNotFoundError,
    NonFiniteJointValueError,
)


def joint_order(
    names: Sequence[str | JointId] | None,
    expected: list[str] | None = None,
) -> tuple[list[str], list[int] | None]:
    """Return output names and the source column for each, or None for identity."""
    if names is None:
        raise JointNamesRequiredError("A joint target requires joint names")
    if isinstance(names, str | bytes) or not isinstance(names, Sequence):
        raise JointNamesTypeError(f"Expected a sequence of joint names, got {names!r}")
    columns: dict[str, int] = {}
    for axis in names:
        name = axis.name() if isinstance(axis, JointId) else axis
        if not isinstance(name, str) or not name:
            raise JointNamesTypeError(f"Expected a nonempty joint name, got {axis!r}")
        if name in columns:
            raise DuplicateJointError(f"Joint {name!r} occurs more than once")
        columns[name] = len(columns)
    if not columns:
        raise JointNamesRequiredError("A joint target requires joint names")

    source = list(columns)
    if expected is None or source == expected:
        return source, None
    unknown = columns.keys() - expected
    if unknown:
        raise JointNotFoundError(f"Unexpected joints: {sorted(unknown)}")
    missing = [name for name in expected if name not in columns]
    if missing:
        raise JointCountMismatchError(f"Missing joints: {missing}")
    return expected, [columns[name] for name in expected]


def joint_vector(
    values: ArrayLike, field: str, names: list[str], columns: list[int] | None = None
) -> NDArray[np.float64]:
    """Validate before indexing, so extra values cannot be discarded."""
    vector = np.asarray(values, dtype=np.float64)
    if vector.shape != (len(names),):
        raise JointCountMismatchError(
            f"Expected one value per joint for {field} ({len(names)}), got {vector.shape}"
        )
    if not np.isfinite(vector).all():
        raise NonFiniteJointValueError(f"Nonfinite joint {field}: {vector}")
    return vector if columns is None else vector[columns]
