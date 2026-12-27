"""Hard terms of TrajOptDefaultMoveProfile, in the original target's units."""

from __future__ import annotations

from typing import Final

import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.command_language import (
    CartesianWaypointPoly,
    JointWaypointPoly,
    StateWaypointPoly,
    WaypointPoly,
)
from tesseract_robotics.common import ManipulatorInfo
from tesseract_robotics.environment import Environment
from tesseract_robotics.motion_planners_trajopt import (
    TrajOptCartesianWaypointConfig,
    TrajOptDefaultMoveProfile,
    TrajOptJointWaypointConfig,
)
from tesseract_robotics.planning._goal_frames import tcp_error
from tesseract_robotics.planning._joint_vectors import joint_order, joint_vector
from tesseract_robotics.planning.errors import GoalConfigurationError, GoalValidationError
from tesseract_robotics.planning.transforms import Pose
from tesseract_robotics.scene_graph import JointType

# Acceptance for exact TrajOpt targets, independent of the optimizer stopping criteria.
EXACT_RAD: Final = 1e-4
EXACT_M: Final = 1e-4
# CartPoseTermInfo and DynamicCartPoseTermInfo drop coefficients at or below this magnitude.
CARTESIAN_COEFF_CUTOFF: Final = 1e-5
type Vector = NDArray[np.float64]


def _expand(values: Vector, size: int) -> Vector:
    if values.size not in (1, size) or not np.isfinite(values).all():
        raise GoalConfigurationError(f"Expected one or {size} finite values, got {values}")
    return np.broadcast_to(values, (size,))


def _bounds(
    waypoint: JointWaypointPoly | CartesianWaypointPoly,
    config: TrajOptJointWaypointConfig | TrajOptCartesianWaypointConfig,
    size: int,
    columns: list[int] | None = None,
) -> tuple[Vector, Vector]:
    if config.use_tolerance_override:
        lower, upper = config.lower_tolerance, config.upper_tolerance
    else:
        lower, upper = waypoint.getLowerTolerance(), waypoint.getUpperTolerance()
    if not lower.size and not upper.size:
        return np.zeros(size), np.zeros(size)
    lo, hi = _expand(lower, size), _expand(upper, size)
    if (lo > 0).any() or (hi < 0).any():
        raise GoalConfigurationError(f"Invalid signed tolerances {lo}, {hi}")
    if columns is not None and not config.use_tolerance_override:
        return lo[columns], hi[columns]
    return lo, hi


def _check(label: str, values: str, error: float, lo: float, hi: float, unit: str) -> None:
    if lo == hi == 0:
        hi = EXACT_RAD if unit == "rad" else EXACT_M
        lo = -hi
    if not lo <= error <= hi:
        raise GoalValidationError(
            f"{label} {values}, residual {error:.9g} {unit}, limit [{lo:.9g}, {hi:.9g}] {unit}"
        )


def check_waypoint(
    env: Environment,
    info: ManipulatorInfo,
    waypoint: WaypointPoly,
    profile: TrajOptDefaultMoveProfile,
    names: list[str],
    q: Vector,
) -> None:
    if waypoint.isCartesianWaypoint():
        _cartesian(
            env, info, waypoint.asCartesianWaypoint(), profile.cartesian_constraint_config, names, q
        )
        return
    joint: StateWaypointPoly | JointWaypointPoly
    if waypoint.isStateWaypoint():
        joint = waypoint.asStateWaypoint()
    elif waypoint.isJointWaypoint():
        joint = waypoint.asJointWaypoint()
        if not joint.isConstrained():
            return
    else:
        raise GoalConfigurationError("Unknown waypoint type")

    _, columns = joint_order(joint.getJointIds(), names)
    target = joint_vector(joint.getPosition(), "target", names, columns)
    size = len(names)
    # The native profile fixes states and untoleranced constrained joints,
    # including when the only enabled term is a cost.
    lo, hi = np.zeros(size), np.zeros(size)
    coeff = np.ones(size)
    if isinstance(joint, JointWaypointPoly) and joint.isToleranced():
        config = profile.joint_constraint_config
        if not config.enabled:
            return
        lo, hi = _bounds(joint, config, size, columns)
        coeff = _expand(config.coeff, size)
    for i, name in enumerate(names):
        if coeff[i] == 0:
            continue
        kind = env.getJoint(name).type
        if kind == JointType.PRISMATIC:
            unit = "m"
        elif kind in (JointType.REVOLUTE, JointType.CONTINUOUS):
            unit = "rad"
        else:
            raise GoalConfigurationError(f"Unknown unit for {name} ({kind})")
        values = f"requested {target[i]:.9g} {unit}, reached {q[i]:.9g} {unit}"
        _check(name, values, q[i] - target[i], lo[i], hi[i], unit)


def _cartesian(
    env: Environment,
    info: ManipulatorInfo,
    waypoint: CartesianWaypointPoly,
    config: TrajOptCartesianWaypointConfig,
    names: list[str],
    q: Vector,
) -> None:
    if not config.enabled:
        return
    active = np.abs(_expand(config.coeff, 6)) > CARTESIAN_COEFF_CUTOFF
    if not active.any():
        return
    lo, hi = _bounds(waypoint, config, 6)
    target = waypoint.getTransform()
    reached, residual = tcp_error(env, info, names, q, target)
    frames = f"{info.working_frame.name()} to {info.tcp_frame.name()}"
    values = f"requested {Pose(target)!r}, reached {Pose(reached)!r}"
    for start, label, unit in ((0, "translation", "m"), (3, "rotation", "rad")):
        axes = slice(start, start + 3)
        if active[axes].all() and not (lo[axes].any() or hi[axes].any()):
            # The norm of the relative angle-axis vector is the angular distance.
            _check(f"{frames} {label}", values, float(np.linalg.norm(residual[axes])), 0, 0, unit)
        else:
            for i, axis in enumerate("xyz", start):
                if active[i]:
                    _check(f"{frames} {label} {axis}", values, residual[i], lo[i], hi[i], unit)
