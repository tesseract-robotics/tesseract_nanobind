"""Rates of the offset TCP relative to its working frame."""

from __future__ import annotations

import math
from dataclasses import KW_ONLY, dataclass
from itertools import pairwise

import numpy as np

from tesseract_robotics import time_parameterization as tp
from tesseract_robotics.common import AngleAxisd, ManipulatorInfo
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning._tcp_offset import resolve_tcp_offset
from tesseract_robotics.planning._timing_bounds import (
    InvalidTimingError,
    UnsupportedTimingError,
    Vector,
    _check,
    _check_ramps,
    _check_signed_ramps,
    _finite,
    _Sample,
)
from tesseract_robotics.planning._trajectory_time import Seconds
from tesseract_robotics.planning.errors import TCPOffsetError


@dataclass(slots=True)
class _WorkingFrameTwist:
    linear_m_s: Vector
    angular_rad_s: Vector


@dataclass(frozen=True)
class TCPLimits:
    """Caps on the offset point and orientation relative to frame.working_frame."""

    frame: ManipulatorInfo
    _: KW_ONLY
    speed_m_s: float | None = None
    angular_speed_rad_s: float | None = None
    acceleration_m_s2: float | None = None
    angular_acceleration_rad_s2: float | None = None
    feed_acceleration_m_s2: float | None = None


def _relative_tcp(
    env: Environment, names: list[str], frame: ManipulatorInfo
) -> tp.RelativeTCPKinematics:
    if frame.manipulator not in env.getGroupNames():
        raise InvalidTimingError(f"Unknown TCP group {frame.manipulator!r}")
    if not frame.working_frame.name() or not frame.tcp_frame.name():
        raise InvalidTimingError("TCP and working frame names are required")
    try:
        offset, _ = resolve_tcp_offset(env, frame)
    except TCPOffsetError as error:
        raise InvalidTimingError(str(error)) from error
    try:
        return tp.RelativeTCPKinematics.build(
            env, names, frame.working_frame, frame.tcp_frame, offset
        )
    except tp.TCPChainParseError as error:
        raise InvalidTimingError(
            f"Cannot resolve {frame.tcp_frame.name()} in {frame.working_frame.name()}"
        ) from error


def _sample_twist(
    kin: tp.RelativeTCPKinematics, row: _Sample, cap: TCPLimits, where: str
) -> _WorkingFrameTwist | None:
    angular = cap.angular_acceleration_rad_s2
    feed = cap.feed_acceleration_m_s2
    if (angular is not None or feed is not None) and (row.a is None or row.v is None):
        raise UnsupportedTimingError(f"{where} needs velocities and accelerations")
    if row.v is None:
        if row.a is not None and cap.acceleration_m_s2 is not None:
            raise UnsupportedTimingError(f"{where} needs velocities for J_dot @ q_dot")
        return None
    jac = kin.calcJacobian(row.q)
    velocity = jac @ row.v
    twist = _WorkingFrameTwist(velocity[:3], velocity[3:])
    speed = math.hypot(*twist.linear_m_s)
    _check(where + " speed", speed, cap.speed_m_s, "m/s")
    _check(
        where + " angular speed", math.hypot(*twist.angular_rad_s), cap.angular_speed_rad_s, "rad/s"
    )
    if row.a is not None and any(x is not None for x in (cap.acceleration_m_s2, angular, feed)):
        acc = jac @ row.a + kin.calcJacobianDotQDot(row.q, row.v)
        linear = math.hypot(*acc[:3])
        _check(where + " acceleration", linear, cap.acceleration_m_s2, "m/s²")
        _check(where + " angular acceleration", math.hypot(*acc[3:]), angular, "rad/s²")
        if feed is not None:
            # At rest use the one-sided derivative of the speed magnitude.
            tangent = abs(float((twist.linear_m_s / speed) @ acc[:3])) if speed else linear
            _check(where + " feed acceleration", tangent, feed, "m/s²")
    return twist


def _rotary_axis(kin: tp.RelativeTCPKinematics, q: Vector) -> int | None:
    # Each rotary joint on this chain has a unit angular column. KDL gives
    # prismatic and off-chain joints identically zero angular columns.
    angular_columns = np.flatnonzero(np.any(kin.calcJacobian(q)[3:], axis=0))
    return int(angular_columns[0]) if len(angular_columns) == 1 else None


def _linear_ramps(
    interval: str,
    delta_m: Vector,
    times: tuple[Seconds, Seconds],
    first: _WorkingFrameTwist,
    last: _WorkingFrameTwist,
    cap: TCPLimits,
) -> None:
    """Bound signed displacement under a vector cap and path length under a feed cap."""
    distance_m = math.hypot(*delta_m)
    if cap.acceleration_m_s2 is not None:
        # A Cartesian acceleration cap bounds the projection on any fixed unit
        # vector in the working frame. For a closed chord the displacement is
        # zero in every direction, including the direction we must brake along.
        axis: Vector | None
        if distance_m:
            axis = delta_m / distance_m
        else:
            mean_m_s = first.linear_m_s / 2 + last.linear_m_s / 2
            speed_m_s = math.hypot(*mean_m_s)
            axis = mean_m_s / speed_m_s if speed_m_s else None
        if axis is not None:
            _check_signed_ramps(
                interval + " linear travel bound",
                (0.0, distance_m),
                times,
                float(first.linear_m_s @ axis),
                float(last.linear_m_s @ axis),
                velocity=cap.speed_m_s,
                acceleration=cap.acceleration_m_s2,
                unit="m",
            )
    if cap.feed_acceleration_m_s2 is not None:
        # A change in direction alone need not change speed.
        _check_ramps(
            interval + " feed travel bound",
            (0.0, distance_m),
            times,
            math.hypot(*first.linear_m_s),
            math.hypot(*last.linear_m_s),
            velocity=cap.speed_m_s,
            acceleration=cap.feed_acceleration_m_s2,
            unit="m",
        )


def check_tcp(
    env: Environment, names: list[str], rows: list[_Sample], sources: list[range], cap: TCPLimits
) -> None:
    if not isinstance(cap, TCPLimits) or not isinstance(cap.frame, ManipulatorInfo):
        raise InvalidTimingError("TCP limits require a ManipulatorInfo")
    frame = cap.frame
    name = f"TCP {frame.tcp_frame.name()} in {frame.working_frame.name()}"
    angular = cap.angular_acceleration_rad_s2
    feed = cap.feed_acceleration_m_s2
    caps = (cap.speed_m_s, cap.angular_speed_rad_s, cap.acceleration_m_s2, angular, feed)
    requested = [v for v in caps if v is not None]
    if not requested or any(not _finite(v) or v <= 0 for v in requested):
        raise InvalidTimingError(f"{name} requires finite positive limits, got {requested}")
    kin = _relative_tcp(env, names, frame)
    poses = [kin.calcPose(row.q) for row in rows]
    twists: list[_WorkingFrameTwist | None] = []
    for i, row in enumerate(rows):
        if not np.isfinite(poses[i].matrix).all():
            raise InvalidTimingError(f"Nonfinite {name} pose at sample {sources[i][0]}")
        where = f"{sources[i][0]}..{sources[i][-1]} {name} sample"
        twists.append(_sample_twist(kin, row, cap, where))

    if cap.acceleration_m_s2 is not None and len(rows) == 2 and all(v is None for v in twists):
        raise UnsupportedTimingError(f"{name} acceleration needs a velocity or three positions")

    check_angle = angular is not None or cap.angular_speed_rad_s is not None
    single_axis = _rotary_axis(kin, rows[0].q) if check_angle else None
    previous_mean: Vector | None = None
    for i, (left, right) in enumerate(pairwise(poses)):
        times = (rows[i].time_s, rows[i + 1].time_s)
        dt = Seconds(times[1] - times[0])
        delta = right.translation - left.translation
        mean = delta / dt
        interval = f"{sources[i][-1]}..{sources[i + 1][0]} {name}"
        first, last = twists[i], twists[i + 1]
        _check(interval + " chord speed bound", math.hypot(*mean), cap.speed_m_s, "m/s")
        if cap.acceleration_m_s2 is not None:
            for endpoint in (first, last):
                if endpoint is not None:
                    bound = 2 * math.hypot(*(mean - endpoint.linear_m_s)) / dt
                    _check(interval + " acceleration bound", bound, cap.acceleration_m_s2, "m/s²")
            if previous_mean is not None:
                span = rows[i + 1].time_s - rows[i - 1].time_s
                bound = 2 * math.hypot(*(mean - previous_mean)) / span
                _check(
                    f"{sources[i - 1][-1]}..{sources[i + 1][0]} {name} acceleration bound",
                    bound,
                    cap.acceleration_m_s2,
                    "m/s²",
                )
            previous_mean = mean

        if first is not None and last is not None:
            _linear_ramps(interval, delta, times, first, last, cap)

        if check_angle:
            # One rotary joint gives an unwrapped lower bound even for turns over π.
            # With several, rotations can cancel. Use only the shortest angle.
            if single_axis is None:
                angle = AngleAxisd(right.rotation @ left.rotation.T).angle
            else:
                angle = abs(rows[i + 1].q[single_axis] - rows[i].q[single_axis])
            _check(interval + " angular speed bound", angle / dt, cap.angular_speed_rad_s, "rad/s")
            if angular is not None and first is not None and last is not None:
                bound = math.hypot(*(last.angular_rad_s - first.angular_rad_s)) / dt
                _check(interval + " angular acceleration bound", bound, angular, "rad/s²")
                if single_axis is not None:
                    # The angular displacement and rates share one signed axis,
                    # even when the working frame is on the moving branch.
                    a, b = rows[i], rows[i + 1]
                    if a.v is None or b.v is None:
                        raise UnsupportedTimingError(f"{interval} needs velocities")
                    _check_signed_ramps(
                        interval + " angular travel bound",
                        (a.q[single_axis], b.q[single_axis]),
                        times,
                        a.v[single_axis],
                        b.v[single_axis],
                        velocity=cap.angular_speed_rad_s,
                        acceleration=angular,
                        unit="rad",
                    )
                    continue
                _check_ramps(
                    interval + " angular travel bound",
                    (0.0, angle),
                    times,
                    math.hypot(*first.angular_rad_s),
                    math.hypot(*last.angular_rad_s),
                    velocity=cap.angular_speed_rad_s,
                    acceleration=angular,
                    unit="rad",
                )
