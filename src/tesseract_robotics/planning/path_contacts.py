"""Continuous collision checks along straight segments in joint space."""

from __future__ import annotations

from collections.abc import Iterator, Sequence
from dataclasses import dataclass
from math import ceil, isfinite
from typing import Literal, NewType

import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.collision import (
    CollisionEvaluatorType,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
)
from tesseract_robotics.common import CollisionMarginData
from tesseract_robotics.environment import Environment, checkTrajectorySegment
from tesseract_robotics.planning._joint_vectors import joint_order, joint_vector
from tesseract_robotics.planning.collision import Contact, Metres, _ordered_contacts
from tesseract_robotics.planning.composer import TrajectoryPoint
from tesseract_robotics.planning.errors import (
    JointValueTypeError,
    NoContactManagerError,
    NonFiniteJointValueError,
    UninitializedEnvironmentError,
    UnsupportedTrajectoryWaypointError,
)
from tesseract_robotics.scene_graph import JointType

Radians = NewType("Radians", float)


class TrajectoryTooShortError(ValueError):
    """The trajectory contains no segment to cast."""


class InvalidPathSettingsError(ValueError):
    """The requested motion model, evaluator, resolution or margin is unsupported."""


@dataclass(frozen=True)
class PathContact:
    """A shape pair reported on [begin, end] of original segment i to i+1 (zero-based).

    Both bounds are fractions of that segment. Each cast parameter is local to this
    interval and belongs to the corresponding link in contact. An uncast link has
    None. The parameters can differ and neither gives a physical time of impact.
    """

    segment: int
    begin: float
    end: float
    contact: Contact
    cast_a: float | None
    cast_b: float | None


@dataclass(frozen=True)
class PathContactReport:
    """All casts, including evidence of the extent checked on a miss.

    For each original segment, subdivisions gives the number n of equal casts
    covering [0, 1]. An empty contacts tuple means no cast reported a contact.
    Rotating links can leave their endpoint sweeps, so clearance remains unproven.
    """

    manager: str
    evaluator: CollisionEvaluatorType
    interpolation: Literal["linear"]
    max_revolute_step: Radians
    max_prismatic_step: Metres
    margin: Metres
    subdivisions: tuple[int, ...]
    contacts: tuple[PathContact, ...]


def _finite_number(value: object) -> bool:
    return (
        isinstance(value, (float, int, np.floating, np.integer))
        and not isinstance(value, bool)
        and isfinite(value)
    )


def _positions(point: TrajectoryPoint, names: list[str]) -> NDArray[np.float64]:
    if not isinstance(point, TrajectoryPoint):
        raise UnsupportedTrajectoryWaypointError("Expected a named TrajectoryPoint")
    _, columns = joint_order(point.joint_names, names)
    if not isinstance(point.positions, np.ndarray) or point.positions.dtype.kind not in "fiu":
        raise JointValueTypeError("TrajectoryPoint.positions must be a real numeric array")
    return joint_vector(point.positions, "positions", names, columns)


def _cast_parameter(value: float) -> float | None:
    return None if value == -1 else float(value)


def _contacts(
    results: ContactResultMap, segment: int, begin: float, end: float
) -> Iterator[PathContact]:
    """Order both native slots together, retaining every shape pair on this cast."""
    if results.count() == 0:
        return
    arrays = results.to_arrays()
    names = [link.name() for link in arrays.links]
    times = arrays.cc_time
    for contact, row, a, b in _ordered_contacts(arrays, names):
        yield PathContact(
            segment,
            begin,
            end,
            contact,
            _cast_parameter(times[row, a]),
            _cast_parameter(times[row, b]),
        )


def contacts_along(
    env: Environment,
    trajectory: Sequence[TrajectoryPoint],
    *,
    max_revolute_step: Radians,
    max_prismatic_step: Metres,
    margin: Metres,
    interpolation: Literal["linear"],
    evaluator: CollisionEvaluatorType,
) -> PathContactReport:
    """Check each joint-linear interval with a private manager and state solver."""
    if interpolation != "linear":
        raise InvalidPathSettingsError(f"Unsupported interpolation: {interpolation!r}")
    if evaluator != CollisionEvaluatorType.CONTINUOUS:
        raise InvalidPathSettingsError(f"Unsupported evaluator: {evaluator!r}")
    if not _finite_number(max_revolute_step) or max_revolute_step <= 0:
        raise InvalidPathSettingsError("max_revolute_step must be finite and positive (rad)")
    if not _finite_number(max_prismatic_step) or max_prismatic_step <= 0:
        raise InvalidPathSettingsError("max_prismatic_step must be finite and positive (m)")
    if not _finite_number(margin) or margin < 0:
        raise InvalidPathSettingsError("margin must be finite and nonnegative (m)")
    if len(trajectory) < 2:
        raise TrajectoryTooShortError("At least two trajectory points are required for a cast")
    if not env.isInitialized():
        raise UninitializedEnvironmentError("The environment holds no scene to check")

    names = [joint.name() for joint in env.getActiveJointIds()]
    steps = np.empty(len(names))
    for i, name in enumerate(names):
        kind = env.getJoint(name).type
        if kind == JointType.PRISMATIC:
            steps[i] = max_prismatic_step
        elif kind in (JointType.REVOLUTE, JointType.CONTINUOUS):
            steps[i] = max_revolute_step
        else:
            raise InvalidPathSettingsError(f"Unsupported joint type for {name}: {kind}")

    start = _positions(trajectory[0], names)
    solver = env.getStateSolver()
    for name, pose in solver.getState().floating_joints.items():
        if not np.isfinite(pose.matrix).all():
            raise NonFiniteJointValueError(f"Nonfinite floating joint pose: {name}")
    manager = env.getContinuousContactManager()
    if manager is None:
        raise NoContactManagerError("The environment has no continuous contact manager")
    manager.setActiveCollisionObjects(env.getActiveLinkIds())
    manager.setCollisionMarginData(CollisionMarginData(margin))
    request = ContactRequest(ContactTestType.ALL)
    previous = solver.getState(names, start).link_transforms
    subdivisions: list[int] = []
    hits: list[PathContact] = []
    for segment in range(len(trajectory) - 1):
        stop = _positions(trajectory[segment + 1], names)
        # Compare dimensionless ratios. A repeated state still gets one cast.
        try:
            with np.errstate(over="raise"):
                delta = stop - start
                count = max(1, ceil(float(np.max(np.abs(delta) / steps))))
        except FloatingPointError as error:
            raise InvalidPathSettingsError(f"Subdivision overflow on segment {segment}") from error
        subdivisions.append(count)
        for k in range(1, count + 1):
            end = k / count
            q = stop if k == count else start + end * delta
            current = solver.getState(names, q).link_transforms
            results = checkTrajectorySegment(manager, previous, current, request)
            hits.extend(_contacts(results, segment, (k - 1) / count, end))
            previous = current
        start = stop
    return PathContactReport(
        manager=manager.getName(),
        evaluator=evaluator,
        interpolation=interpolation,
        max_revolute_step=max_revolute_step,
        max_prismatic_step=max_prismatic_step,
        margin=margin,
        subdivisions=tuple(subdivisions),
        contacts=tuple(hits),
    )
