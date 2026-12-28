"""Hard terms of the executed planner, in the original target's units."""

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
from tesseract_robotics.common import ManipulatorInfo, calcTransformError
from tesseract_robotics.motion_planners_descartes import (
    DescartesDefaultMoveProfileD,
    DescartesDefaultMoveProfileF,
    sampleToolAxis,
)
from tesseract_robotics.motion_planners_trajopt import (
    TrajOptCartesianWaypointConfig,
    TrajOptDefaultMoveProfile,
    TrajOptJointWaypointConfig,
)
from tesseract_robotics.motion_planners_trajopt_ifopt import (
    TrajOptIfoptCartesianWaypointConfig,
    TrajOptIfoptDefaultMoveProfile,
    TrajOptIfoptJointWaypointConfig,
)
from tesseract_robotics.planning._goal_frames import tcp_error
from tesseract_robotics.planning._goal_profiles import GoalProfile
from tesseract_robotics.planning._goal_request import PlanningScene
from tesseract_robotics.planning._joint_vectors import joint_order, joint_vector
from tesseract_robotics.planning.errors import GoalConfigurationError, GoalValidationError
from tesseract_robotics.planning.transforms import Pose
from tesseract_robotics.scene_graph import JointType

# Acceptance for exact SCO and Ifopt targets, independent of the optimizer stopping criteria.
EXACT_RAD: Final = 1e-4
EXACT_M: Final = 1e-4
# CartPoseTermInfo and DynamicCartPoseTermInfo drop coefficients at or below this magnitude.
CARTESIAN_COEFF_CUTOFF: Final = 1e-5
# Ifopt's CartPosConstraint excludes almostEqualRelativeAndAbs(coeff, 0) rows.
IFOPT_COEFF_CUTOFF: Final = 1e-6
# Fixed OMPL and Descartes samples allow for numeric IK and float conversion.
SAMPLE_RAD: Final = 1e-5
SAMPLE_M: Final = 1e-5
type Vector = NDArray[np.float64]


def _expand(values: Vector, size: int) -> Vector:
    if values.size not in (1, size) or not np.isfinite(values).all():
        raise GoalConfigurationError(f"Expected one or {size} finite values, got {values}")
    return np.broadcast_to(values, (size,))


def _bounds(
    waypoint: JointWaypointPoly | CartesianWaypointPoly,
    config: TrajOptJointWaypointConfig
    | TrajOptCartesianWaypointConfig
    | TrajOptIfoptJointWaypointConfig
    | TrajOptIfoptCartesianWaypointConfig
    | None,
    size: int,
    columns: list[int] | None = None,
) -> tuple[Vector, Vector]:
    if config is not None and config.use_tolerance_override:
        lower, upper = config.lower_tolerance, config.upper_tolerance
    else:
        lower, upper = waypoint.getLowerTolerance(), waypoint.getUpperTolerance()
    if not lower.size and not upper.size:
        return np.zeros(size), np.zeros(size)
    lo, hi = _expand(lower, size), _expand(upper, size)
    if (lo > 0).any() or (hi < 0).any():
        raise GoalConfigurationError(f"Invalid signed tolerances {lo}, {hi}")
    if columns is not None and (config is None or not config.use_tolerance_override):
        return lo[columns], hi[columns]
    return lo, hi


def _check(
    label: str, values: str, error: float, lo: float, hi: float, unit: str, exact: float
) -> None:
    if lo == hi == 0:
        lo, hi = -exact, exact
    if not lo <= error <= hi:
        raise GoalValidationError(
            f"{label} {values}, residual {error:.9g} {unit}, limit [{lo:.9g}, {hi:.9g}] {unit}"
        )


def check_waypoint(
    scene: PlanningScene,
    info: ManipulatorInfo,
    returned: ManipulatorInfo,
    waypoint: WaypointPoly,
    profile: GoalProfile,
    names: list[str],
    q: Vector,
) -> None:
    if waypoint.isCartesianWaypoint():
        _cartesian(scene, info, returned, waypoint.asCartesianWaypoint(), profile, names, q)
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
    optimizer = isinstance(profile, TrajOptDefaultMoveProfile | TrajOptIfoptDefaultMoveProfile)
    lo, hi = np.zeros(size), np.zeros(size)
    coeff = np.ones(size)
    if isinstance(joint, JointWaypointPoly):
        # Both optimizers fix states. Only SCO fixes an untoleranced joint
        # even when its constraint is disabled.
        if (
            isinstance(profile, TrajOptIfoptDefaultMoveProfile)
            and not profile.joint_constraint_config.enabled
        ):
            return
        if joint.isToleranced():
            config = (
                profile.joint_constraint_config
                if isinstance(profile, TrajOptDefaultMoveProfile | TrajOptIfoptDefaultMoveProfile)
                else None
            )
            if config is not None:
                if not config.enabled:
                    return
                coeff = _expand(config.coeff, size)
            lo, hi = _bounds(joint, config, size, columns)
        else:
            # Native isToleranced() classifies tiny bounds as a fixed joint. That
            # changes the optimizer term, but must never widen a requested interval.
            lo, hi = _bounds(joint, None, size, columns)
    for i, name in enumerate(names):
        if coeff[i] == 0:
            continue
        kind = scene.environment.getJoint(name).type
        if kind == JointType.PRISMATIC:
            unit, exact = "m", EXACT_M if optimizer else SAMPLE_M
        elif kind in (JointType.REVOLUTE, JointType.CONTINUOUS):
            unit, exact = "rad", EXACT_RAD if optimizer else SAMPLE_RAD
        else:
            raise GoalConfigurationError(f"Unknown unit for {name} ({kind})")
        values = f"requested {target[i]:.9g} {unit}, reached {q[i]:.9g} {unit}"
        _check(name, values, q[i] - target[i], lo[i], hi[i], unit, exact)


def _cartesian(
    scene: PlanningScene,
    info: ManipulatorInfo,
    returned: ManipulatorInfo,
    waypoint: CartesianWaypointPoly,
    profile: GoalProfile,
    names: list[str],
    q: Vector,
) -> None:
    config = (
        profile.cartesian_constraint_config
        if isinstance(profile, TrajOptDefaultMoveProfile | TrajOptIfoptDefaultMoveProfile)
        else None
    )
    if config is None:
        active = np.ones(6, dtype=np.bool_)
        distance, angle = SAMPLE_M, SAMPLE_RAD
    else:
        if not config.enabled:
            return
        cutoff = (
            IFOPT_COEFF_CUTOFF
            if isinstance(config, TrajOptIfoptCartesianWaypointConfig)
            else CARTESIAN_COEFF_CUTOFF
        )
        active = np.abs(_expand(config.coeff, 6)) > cutoff
        if not active.any():
            return
        distance, angle = EXACT_M, EXACT_RAD
    lo, hi = _bounds(waypoint, config, 6)
    target = waypoint.getTransform()
    reached, residual = tcp_error(scene, info, returned, names, q, target)
    if (
        isinstance(profile, DescartesDefaultMoveProfileD | DescartesDefaultMoveProfileF)
        and not profile.target_pose_fixed
    ):
        # Use the same discrete tool-axis alternatives as the native sampler.
        samples = sampleToolAxis(
            target,
            profile.target_pose_sample_axis,
            profile.target_pose_sample_resolution,
            profile.target_pose_sample_min,
            profile.target_pose_sample_max,
        )
        if not samples:
            raise GoalConfigurationError("Empty Descartes tool-axis sample set")
        residual = min(
            (calcTransformError(sample, reached) for sample in samples),
            key=lambda error: float(np.linalg.norm(error[3:])),
        )
    frames = f"{info.working_frame.name()} to {info.tcp_frame.name()}"
    values = f"requested {Pose(target)!r}, reached {Pose(reached)!r}"
    for start, label, unit, exact in (
        (0, "translation", "m", distance),
        (3, "rotation", "rad", angle),
    ):
        axes = slice(start, start + 3)
        if active[axes].all() and not (lo[axes].any() or hi[axes].any()):
            # The norm of the relative angle-axis vector is the angular distance.
            _check(
                f"{frames} {label}",
                values,
                float(np.linalg.norm(residual[axes])),
                0,
                0,
                unit,
                exact,
            )
        else:
            for i, axis in enumerate("xyz", start):
                if active[i]:
                    _check(
                        f"{frames} {label} {axis}", values, residual[i], lo[i], hi[i], unit, exact
                    )
