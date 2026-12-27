"""Sample the offset TCP in a motion program's working frame."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import NewType

import numpy as np

from tesseract_robotics.common import LinkId, ManipulatorInfo
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning._joint_vectors import joint_order, joint_vector, real_joint_values
from tesseract_robotics.planning._tcp_offset import resolve_tcp_offset
from tesseract_robotics.planning.composer import TrajectoryPoint
from tesseract_robotics.planning.errors import (
    InvalidTrajectoryPointError,
    JointValueTypeError,
    NonFiniteJointValueError,
    UninitializedEnvironmentError,
    UnknownJointGroupError,
)
from tesseract_robotics.planning.transforms import Pose
from tesseract_robotics.time_parameterization import RelativeTCPKinematics

Seconds = NewType("Seconds", float)
WorkingFramePose = NewType("WorkingFramePose", Pose)
LinkToTCP = NewType("LinkToTCP", Pose)


@dataclass(frozen=True)
class TCPPathPoint:
    """TCP pose in the working frame (translation in m) and original time from start in s."""

    pose: WorkingFramePose
    time: Seconds | None


@dataclass(frozen=True)
class TCPPath:
    """One sample per input state, with the requested links and the resolved tool transform.

    The TCP is attached to `tcp_frame` by `tcp_offset` (translation in m).
    `tcp_offset_name` retains the requested name for a named tool.
    """

    group_name: str
    working_frame: LinkId
    tcp_frame: LinkId
    tcp_offset: LinkToTCP
    tcp_offset_name: str | None
    points: Sequence[TCPPathPoint]


def _time(time: float | None, index: int) -> Seconds | None:
    if time is None:
        return None
    if isinstance(time, bool) or not isinstance(time, (float, int, np.floating, np.integer)):
        raise InvalidTrajectoryPointError(f"Expected a real time at index {index}")
    try:
        seconds = float(time)
    except OverflowError as error:
        raise InvalidTrajectoryPointError(f"Unrepresentable time at index {index}") from error
    if not math.isfinite(seconds) or time < 0:
        raise InvalidTrajectoryPointError(f"Invalid time at index {index}: {time!r} s")
    return Seconds(seconds)


def _sample(
    kin: RelativeTCPKinematics, names: list[str], state: TrajectoryPoint, index: int
) -> TCPPathPoint:
    if not isinstance(state, TrajectoryPoint):
        raise InvalidTrajectoryPointError(f"Expected a TrajectoryPoint at index {index}")
    _, columns = joint_order(state.joint_names, names)
    try:
        values = real_joint_values(state.positions)
    except JointValueTypeError as error:
        raise JointValueTypeError(f"Invalid joint positions at index {index}: {error}") from error
    q = joint_vector(values, f"positions at index {index}", names, columns)
    time = _time(state.time, index)

    pose = Pose(kin.calcPose(q))
    # A nonfinite parked axis can invalidate a pose even with finite group coordinates.
    if not np.isfinite(pose.matrix).all():
        raise NonFiniteJointValueError(f"Nonfinite TCP pose at index {index}, check parked axes")
    return TCPPathPoint(WorkingFramePose(pose), time)


def evaluate_tcp_path(
    env: Environment, info: ManipulatorInfo, trajectory: Sequence[TrajectoryPoint]
) -> TCPPath:
    """Resolve the tool and capture parked axes once per query."""
    if not env.isInitialized():
        raise UninitializedEnvironmentError("The environment holds no scene for TCP kinematics")
    try:
        joints = env.getJointGroup(info.manipulator).getJointIds()
    except KeyError as error:
        raise UnknownJointGroupError(f"Unknown joint group {info.manipulator!r}") from error
    names = [joint.name() for joint in joints]
    offset, name = resolve_tcp_offset(env, info)

    kin = RelativeTCPKinematics.build(env, joints, info.working_frame, info.tcp_frame, offset)
    return TCPPath(
        group_name=info.manipulator,
        working_frame=info.working_frame,
        tcp_frame=info.tcp_frame,
        tcp_offset=LinkToTCP(Pose(offset)),
        tcp_offset_name=name,
        points=tuple(_sample(kin, names, state, i) for i, state in enumerate(trajectory)),
    )
