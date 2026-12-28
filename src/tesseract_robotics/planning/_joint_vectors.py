"""Validate joint-labelled vectors before native conversion and after planning."""

from __future__ import annotations

from collections.abc import Mapping, Sequence

import numpy as np
from numpy.typing import ArrayLike, NDArray

from tesseract_robotics.common import JointId
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning.errors import (
    AmbiguousJointNamesError,
    DuplicateJointError,
    JointCountMismatchError,
    JointNamesRequiredError,
    JointNamesTypeError,
    JointNotFoundError,
    JointValueTypeError,
    NonFiniteJointValueError,
    UninitializedEnvironmentError,
)

type JointValueMapping = (
    Mapping[str, float] | Mapping[JointId, float] | Mapping[str | JointId, float]
)

# NumPy dtype kinds for float, signed integer and unsigned integer.
REAL_DTYPE_KINDS = "fiu"


def has_masked_values(values: object) -> bool:
    """Check arrays, rows and individual scalars before NumPy exposes backing data."""
    if np.ma.is_masked(values):
        return True
    if isinstance(values, np.ndarray):
        return values.dtype.kind == "O" and any(has_masked_values(v) for v in values.flat)
    if isinstance(values, Sequence) and not isinstance(values, str | bytes):
        return any(has_masked_values(v) for v in values)
    return False


def require_unmasked_joint_values(values: object) -> None:
    if has_masked_values(values):
        raise JointValueTypeError("Joint values contain a masked entry")


def joint_array(values: ArrayLike) -> NDArray[np.float64]:
    """Convert before the joint names or final shape are known."""
    require_unmasked_joint_values(values)
    return np.asarray(values, dtype=np.float64)


def _joint_columns(names: Sequence[str | JointId]) -> dict[str, int]:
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
    return columns


def joint_order(
    names: Sequence[str | JointId] | None,
    expected: list[str] | None = None,
) -> tuple[list[str], list[int] | None]:
    """Return output names and the source column for each, or None for identity."""
    if names is None:
        raise JointNamesRequiredError("A joint target requires joint names")
    columns = _joint_columns(names)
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


def joint_samples(values: ArrayLike, field: str, names: list[str]) -> NDArray[np.float64]:
    """Read one sample per joint, retaining nonfinite measurements for inspection."""
    vector = joint_array(values)
    if vector.shape != (len(names),):
        raise JointCountMismatchError(
            f"Expected one value per joint for {field} ({len(names)}), got {vector.shape}"
        )
    return vector


def joint_vector(
    values: ArrayLike, field: str, names: list[str], columns: list[int] | None = None
) -> NDArray[np.float64]:
    """Validate before indexing, so extra values cannot be discarded."""
    vector = joint_samples(values, field, names)
    if not np.isfinite(vector).all():
        raise NonFiniteJointValueError(f"Nonfinite joint {field}: {vector}")
    return vector if columns is None else vector[columns]


def active_joint_names(env: Environment, names: Sequence[str | JointId]) -> list[str]:
    """Resolve unique names against an initialized environment, in input order."""
    resolved = list(_joint_columns(names))
    active = {joint.name() for joint in env.getActiveJointIds()}
    unknown = [name for name in resolved if name not in active]
    if unknown:
        raise JointNotFoundError(f"Not active joints of this environment: {unknown}")
    return resolved


def real_joint_values(values: object) -> NDArray[np.float64]:
    """Convert real values to float64. Callers check shape and finiteness."""
    require_unmasked_joint_values(values)
    try:
        # Preserve Python sequence element types before NumPy can promote mixed flags to numbers.
        original = np.asarray(values, dtype=object) if isinstance(values, Sequence) else None
        array = np.asarray(values)
    except (TypeError, ValueError, OverflowError) as error:
        raise JointValueTypeError(
            f"Joint values are not an array of numbers: {values!r}"
        ) from error
    if original is not None:
        for index, value in np.ndenumerate(original):
            if isinstance(value, bool | np.bool_) or (
                isinstance(value, np.ndarray) and value.dtype.kind == "b"
            ):
                raise JointValueTypeError(f"Joint value at index {index} is a boolean")
    if array.dtype.kind not in REAL_DTYPE_KINDS:
        raise JointValueTypeError(f"Joint values must be real numbers, got {values!r}")
    # A finite extended-precision float can overflow here. The caller reports its joint by name.
    with np.errstate(over="ignore"):
        return array.astype(np.float64)


def named_joint_values(
    env: Environment,
    joint_values: JointValueMapping | ArrayLike | None,
    joint_names: Sequence[str | JointId] | None,
) -> tuple[list[str], NDArray[np.float64]]:
    """Validate all supplied names and values before a native state operation."""
    if not env.isInitialized():
        raise UninitializedEnvironmentError("The environment holds no scene")
    if joint_values is None:
        raise JointCountMismatchError("joint_values required for a named joint state")
    if isinstance(joint_values, Mapping):
        if joint_names is not None:
            raise AmbiguousJointNamesError("joint_names given with a mapping of joint values")
        items = list(joint_values.items())
        names = active_joint_names(env, [name for name, _ in items])
        values = real_joint_values([value for _, value in items])
    else:
        if joint_names is None:
            raise JointNamesRequiredError("joint_names required when joint_values is a sequence")
        names = active_joint_names(env, joint_names)
        values = real_joint_values(joint_values)
    if values.shape != (len(names),):
        raise JointCountMismatchError(
            f"{len(names)} joint names but joint_values has shape {values.shape}"
        )
    bad = [names[index] for index in np.flatnonzero(~np.isfinite(values))]
    if bad:
        raise NonFiniteJointValueError(f"Joint values are not finite: {bad}")
    return names, values
