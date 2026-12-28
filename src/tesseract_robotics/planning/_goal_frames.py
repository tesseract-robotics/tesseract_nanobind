"""Evaluate the TCP and working frame from the same scene state."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.common import Isometry3d, LinkId, ManipulatorInfo, calcTransformError
from tesseract_robotics.planning._goal_request import PlanningScene
from tesseract_robotics.planning.errors import GoalConfigurationError, GoalValidationError


def _frames(info: ManipulatorInfo) -> tuple[str, str, str]:
    return info.manipulator, info.working_frame.name(), info.tcp_frame.name()


def _checked_offset(
    scene: PlanningScene, requested: ManipulatorInfo, returned: ManipulatorInfo
) -> Isometry3d:
    expected, actual = _frames(requested), _frames(returned)
    if actual != expected:
        raise GoalValidationError(f"returned frames {actual} differ from {expected}")
    offset = scene.tool_offset(requested)
    candidate = returned.tcp_offset
    if isinstance(candidate, LinkId):
        # A named TCP can also be returned as its resolved transform or an alias.
        if candidate == requested.tcp_offset:
            return offset
        try:
            candidate = scene.environment.findTCPOffset(returned)
        except RuntimeError as error:
            raise GoalValidationError(f"cannot resolve returned TCP offset: {error}") from error
    if not np.array_equal(candidate.matrix, offset.matrix):
        delta = calcTransformError(offset, candidate)
        raise GoalValidationError(
            f"returned TCP offset differs for {requested.tcp_frame.name()}, "
            f"residual {np.linalg.norm(delta[:3]):.9g} m, {np.linalg.norm(delta[3:]):.9g} rad"
        )
    return offset


def tcp_error(
    scene: PlanningScene,
    info: ManipulatorInfo,
    returned: ManipulatorInfo,
    names: list[str],
    positions: NDArray[np.float64],
    target: Isometry3d,
) -> tuple[Isometry3d, NDArray[np.float64]]:
    offset = _checked_offset(scene, info, returned)
    env = scene.environment
    links = env.getState(names, positions).link_transforms
    working = links[info.working_frame.name()]
    tool = links[info.tcp_frame.name()] * offset
    reached = working.inverse() * tool
    # Clones share cached joint groups. Fetching one here would tie each
    # snapshot's lifetime to the caller's wrapper for the live group.
    active_links = env.getActiveLinkIds(names)
    # TrajOpt measures in the target axes for active and dynamic TCPs.
    # With a static TCP and a moving workpiece it reverses the error transform.
    if info.tcp_frame in active_links:
        return reached, calcTransformError(target, reached)
    if info.working_frame in active_links:
        return reached, calcTransformError(reached, target)
    raise GoalConfigurationError("Both TCP and working frame are static")
