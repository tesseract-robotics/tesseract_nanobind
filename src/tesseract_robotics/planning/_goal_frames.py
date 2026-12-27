"""Evaluate the TCP and working frame from the same scene state."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.common import Isometry3d, ManipulatorInfo, calcTransformError
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning.errors import GoalConfigurationError


def tcp_error(
    env: Environment,
    info: ManipulatorInfo,
    names: list[str],
    positions: NDArray[np.float64],
    target: Isometry3d,
) -> tuple[Isometry3d, NDArray[np.float64]]:
    links = env.getState(names, positions).link_transforms
    working = links[info.working_frame.name()]
    tool = links[info.tcp_frame.name()] * env.findTCPOffset(info)
    reached = working.inverse() * tool
    group = env.getJointGroup(info.manipulator)
    # TrajOpt measures in the target axes for active and dynamic TCPs.
    # With a static TCP and a moving workpiece it reverses the error transform.
    if group.isActiveLinkId(info.tcp_frame):
        return reached, calcTransformError(target, reached)
    if group.isActiveLinkId(info.working_frame):
        return reached, calcTransformError(reached, target)
    raise GoalConfigurationError("Both TCP and working frame are static")
