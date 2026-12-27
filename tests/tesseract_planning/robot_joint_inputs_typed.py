"""Public joint-input overload checks for mypy --strict."""

from collections.abc import Mapping, Sequence

import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.common import JointId
from tesseract_robotics.planning import Contact, Robot


def valid_joint_inputs(
    robot: Robot,
    positions: Mapping[str, float],
    by_id: Mapping[JointId, float],
    values: NDArray[np.float64],
    names: Sequence[str | JointId],
) -> tuple[Contact, ...]:
    robot.set_joints(positions)
    robot.set_joints(by_id)
    robot.set_joints(values, names)
    robot.set_joints([0.25], joint_names=["joint_1"])
    robot.contacts()
    robot.contacts(positions)
    robot.contacts(by_id)
    return robot.contacts(values, joint_names=names)


def invalid_joint_inputs(robot: Robot) -> None:
    robot.set_joints({"joint_1": 0.25}, ["joint_1"])  # type: ignore[call-overload]
    robot.set_joints([0.25])  # type: ignore[call-overload]
    robot.contacts({"joint_1": 0.25}, ["joint_1"])  # type: ignore[call-overload]
    robot.contacts([0.25])  # type: ignore[call-overload]
