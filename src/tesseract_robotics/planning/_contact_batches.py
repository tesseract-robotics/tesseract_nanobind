"""Batch input validation and native composition for independent contact queries."""

from __future__ import annotations

from collections.abc import Sequence
from itertools import pairwise

import numpy as np
from numpy.typing import ArrayLike, NDArray

from tesseract_robotics.collision import ContactRequest, ContactTestType, ThreadCountError
from tesseract_robotics.common import JointId
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning._joint_vectors import (
    REAL_DTYPE_KINDS,
    active_joint_names,
    require_unmasked_joint_values,
)
from tesseract_robotics.planning.collision import (
    Contact,
    DiscreteContactQuery,
    _canonical_contacts,
    _require_finite,
)
from tesseract_robotics.planning.errors import (
    JointCountMismatchError,
    JointNamesRequiredError,
    JointValueTypeError,
    NonFiniteJointValueError,
    UninitializedEnvironmentError,
)

# The pre-existing native contactTest_each worker range.
MAX_THREADS = 1024


def _batch_values(raw: ArrayLike, names: list[str]) -> NDArray[np.float64]:
    require_unmasked_joint_values(raw)
    # Object conversion for Python sequences preserves flags before NumPy can promote them to
    # numbers. An ndarray has already been typed by its caller.
    numeric_array = isinstance(raw, np.ndarray)
    try:
        values = np.asarray(raw) if numeric_array else np.asarray(raw, dtype=object)
    except (TypeError, ValueError) as error:
        raise JointCountMismatchError(
            "joint_values must have a rectangular (rows, joints) shape"
        ) from error
    if not numeric_array and values.shape == (0,):
        return np.empty((0, len(names)), dtype=np.float64)
    if values.ndim != 2 or values.shape[1] != len(names):
        raise JointCountMismatchError(
            f"{len(names)} joint names require joint_values shape (rows, {len(names)}), "
            f"got {values.shape}"
        )

    if numeric_array:
        if values.dtype.kind not in REAL_DTYPE_KINDS:
            raise JointValueTypeError(
                f"Joint values must be real numbers, got dtype {values.dtype}"
            )
        with np.errstate(over="ignore", invalid="ignore"):
            batch = np.array(values, dtype=np.float64, order="C", copy=True)
    else:
        batch = np.empty(values.shape, dtype=np.float64)
        for (row, column), value in np.ndenumerate(values):
            if not isinstance(value, (int, float, np.integer, np.floating)) or isinstance(
                value, (bool, np.bool_, np.timedelta64)
            ):
                raise JointValueTypeError(
                    f"Joint value at row {row}, joint {names[column]!r} must be real, got {value!r}"
                )
            try:
                batch[row, column] = float(value)
            except OverflowError as error:
                raise NonFiniteJointValueError(
                    f"Joint value at row {row}, joint {names[column]!r} is outside float64 range"
                ) from error

    finite = np.isfinite(batch)
    if not finite.all():
        rows, columns = np.nonzero(~finite)
        row, column = int(rows[0]), int(columns[0])
        raise NonFiniteJointValueError(
            f"Joint value at row {row}, joint {names[column]!r} is not finite"
        )
    return batch


def contacts_each(
    query: DiscreteContactQuery,
    env: Environment,
    joint_values: ArrayLike,
    joint_names: Sequence[str | JointId] | None,
    threads: int,
) -> tuple[tuple[Contact, ...], ...]:
    if not env.isInitialized():
        raise UninitializedEnvironmentError("The environment holds no scene to check")
    if joint_names is None:
        raise JointNamesRequiredError("joint_names required for a batch of joint values")
    names = active_joint_names(env, joint_names)
    batch = _batch_values(joint_values, names)
    if (
        isinstance(threads, bool)
        or not isinstance(threads, (int, np.integer))
        or not (1 <= threads <= MAX_THREADS)
    ):
        raise ThreadCountError(
            f"threads must be an integer from 1 to {MAX_THREADS}, got {threads!r}"
        )
    if not len(batch):
        return ()
    _require_finite(env.getState(), overridden=set(names))

    # The binding queries private clones. Share the scalar lock so the source manager also stays
    # unchanged while those clones are in use. Supply fixed objects too: even their world poses
    # can change between calls, for example through a floating joint.
    with query._lock:
        manager = query._current_manager(env)
        links = manager.getCollisionObjects()
        transforms = env.link_transforms_batch(names, batch, links)
        arrays, offsets = manager.contactTest_each(
            links, transforms, ContactRequest(ContactTestType.ALL), threads=int(threads)
        )
    link_names = [link.name() for link in arrays.links]
    bounds = offsets.tolist()
    return tuple(
        _canonical_contacts(arrays, link_names, start, stop) if start != stop else ()
        for start, stop in pairwise(bounds)
    )
