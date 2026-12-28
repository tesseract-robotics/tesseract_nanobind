"""Check supplied trajectory samples and necessary bounds without retiming."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from itertools import pairwise
from typing import Literal

import numpy as np

from tesseract_robotics.environment import Environment
from tesseract_robotics.planning._joint_vectors import joint_order, joint_vector, real_joint_values
from tesseract_robotics.planning._tcp_timing import TCPLimits as TCPLimits
from tesseract_robotics.planning._tcp_timing import check_tcp
from tesseract_robotics.planning._timing_bounds import InvalidTimingError as InvalidTimingError
from tesseract_robotics.planning._timing_bounds import TimingViolation as TimingViolation
from tesseract_robotics.planning._timing_bounds import (
    UnsupportedTimingError as UnsupportedTimingError,
)
from tesseract_robotics.planning._timing_bounds import (
    Vector,
    _check,
    _check_signed_ramps,
    _finite,
    _Sample,
)
from tesseract_robotics.planning._trajectory_time import Seconds as Seconds
from tesseract_robotics.planning._trajectory_time import trajectory_time
from tesseract_robotics.planning.composer import TrajectoryPoint
from tesseract_robotics.planning.errors import (
    InvalidTrajectoryPointError,
    JointNotFoundError,
    JointValueTypeError,
    UninitializedEnvironmentError,
)
from tesseract_robotics.scene_graph import JointType


@dataclass(frozen=True)
class JointRateLimits:
    """Positive magnitudes in unit/s and unit/s². Revolutions are never wrapped."""

    unit: Literal["m", "rad"]
    velocity: float
    acceleration: float


def _sample(i: int, point: TrajectoryPoint, names: list[str]) -> _Sample:
    _, order = joint_order(point.joint_names, names)
    try:
        time_s = trajectory_time(point.time, i)
    except InvalidTrajectoryPointError as error:
        raise InvalidTimingError(str(error)) from error
    if time_s is None:
        raise InvalidTimingError(f"Sample {i} requires a time in seconds")

    def read(values: Vector, field: str) -> Vector:
        try:
            numbers = real_joint_values(values)
        except JointValueTypeError as error:
            raise JointValueTypeError(f"Invalid {field} at sample {i}: {error}") from error
        return joint_vector(numbers, f"{field} at sample {i}", names, order)

    return _Sample(
        time_s,
        read(point.positions, "positions"),
        None if point.velocities is None else read(point.velocities, "velocities"),
        None if point.accelerations is None else read(point.accelerations, "accelerations"),
    )


def _instants(
    trajectory: Sequence[TrajectoryPoint], names: list[str]
) -> tuple[list[_Sample], list[range]]:
    """Keep one aligned state per instant and its range of original sample indices."""
    rows: list[_Sample] = []
    sources: list[range] = []
    for i, point in enumerate(trajectory):
        row = _sample(i, point, names)
        if not rows or row.time_s > rows[-1].time_s:
            rows.append(row)
            sources.append(range(i, i + 1))
            continue

        previous = rows[-1]
        where = f"{i - 1}..{i}"
        if row.time_s < previous.time_s:
            raise InvalidTimingError(
                f"{where} time decreased from {previous.time_s} to {row.time_s} s"
            )
        # A restarted segment clock can repeat the last state. No time has
        # elapsed for any joint or derivative to change at this boundary.
        for field, left, right in (
            ("positions", previous.q, row.q),
            ("velocities", previous.v, row.v),
            ("accelerations", previous.a, row.a),
        ):
            if left is None or right is None:
                if left is not right:
                    raise InvalidTimingError(f"{where} inconsistent {field} at the same time")
            elif not np.array_equal(left, right):
                joint = names[int(np.flatnonzero(left != right)[0])]
                raise InvalidTimingError(f"{where} {joint} {field} differ at the same time")
        sources[-1] = range(sources[-1].start, i + 1)

    if len(rows) < 2:
        raise InvalidTimingError("Timing requires at least two distinct times")
    return rows, sources


def _joints(
    rows: list[_Sample],
    sources: list[range],
    names: list[str],
    limits: Mapping[str, JointRateLimits],
) -> set[int]:
    """Check joint bounds and return the validated endpoints of stationary dwells."""
    means: list[Vector] = []
    dwell_ends: set[int] = set()
    for i, (left, right) in enumerate(pairwise(rows)):
        dt = right.time_s - left.time_s
        # A segment leaves the last copy of its start and reaches the first copy of its end.
        interval = f"{sources[i][-1]}..{sources[i + 1][0]}"
        mean = (right.q - left.q) / dt
        means.append(mean)
        if np.array_equal(left.q, right.q):
            dwell_ends.update((i, i + 1))
        for k, name in enumerate(names):
            cap = limits[name]
            speed = abs(mean[k])
            _check(f"{interval} {name} speed bound", speed, cap.velocity, cap.unit + "/s")
            if i:
                # The means differ by at most A times the midpoint separation.
                span = right.time_s - rows[i - 1].time_s
                bound = 2 * abs(mean[k] - means[i - 1][k]) / span
                where = f"{sources[i - 1][-1]}..{sources[i + 1][0]} {name} acceleration bound"
                _check(where, bound, cap.acceleration, cap.unit + "/s²")

    for i, row in enumerate(rows):
        for k, name in enumerate(names):
            cap = limits[name]
            dwell = i in dwell_ends
            where = f"{sources[i][0]}..{sources[i][-1]} {name} " + ("dwell" if dwell else "sample")
            if row.v is not None:
                _check(
                    where + " speed", abs(row.v[k]), 0 if dwell else cap.velocity, cap.unit + "/s"
                )
            if row.a is not None:
                _check(
                    where + " acceleration",
                    abs(row.a[k]),
                    0 if dwell else cap.acceleration,
                    cap.unit + "/s²",
                )

    for i, (left, right) in enumerate(pairwise(rows)):
        dt = right.time_s - left.time_s
        for k, name in enumerate(names):
            cap = limits[name]
            where = f"{sources[i][-1]}..{sources[i + 1][0]} {name}"
            rates = []
            for j in (i, i + 1):
                v = rows[j].v
                if j in dwell_ends:
                    endpoint = 0.0
                elif v is not None:
                    endpoint = v[k]
                else:
                    continue
                rates.append(endpoint)
                # A known endpoint velocity differs from the mean by at most A*dt/2.
                bound = 2 * abs(means[i][k] - endpoint) / dt
                _check(where + " endpoint bound", bound, cap.acceleration, cap.unit + "/s²")
            if len(rates) == 2:
                _check_signed_ramps(
                    where,
                    (left.q[k], right.q[k]),
                    (left.time_s, right.time_s),
                    rates[0],
                    rates[1],
                    velocity=cap.velocity,
                    acceleration=cap.acceleration,
                    unit=cap.unit,
                )
    return dwell_ends


def check_timing(
    env: Environment,
    trajectory: Sequence[TrajectoryPoint],
    limits: Mapping[str, JointRateLimits],
    *,
    tcp: TCPLimits | None,
    continuous: bool,
) -> None:
    if continuous:
        raise UnsupportedTimingError("Continuous certification requires a specified interpolant")
    if not env.isInitialized():
        raise UninitializedEnvironmentError("Environment is not initialised")
    if not isinstance(trajectory, Sequence) or len(trajectory) < 2:
        raise InvalidTimingError("Timing requires at least two samples")
    for i, point in enumerate(trajectory):
        if not isinstance(point, TrajectoryPoint):
            raise InvalidTimingError(f"Expected a TrajectoryPoint at sample {i}")
    names, _ = joint_order(trajectory[0].joint_names)
    if not isinstance(limits, Mapping) or set(names) != set(limits):
        raise InvalidTimingError(f"Expected limits for exactly {names}, got {limits}")
    active = {joint.name() for joint in env.getActiveJointIds()}
    for name in names:
        if name not in active:
            raise JointNotFoundError(f"Unknown active joint {name!r}")
        kind = env.getJoint(name).type
        cap = limits[name]
        if kind not in (JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC):
            raise UnsupportedTimingError(f"Unsupported joint type {kind} for {name}")
        unit = "m" if kind == JointType.PRISMATIC else "rad"
        if (
            not isinstance(cap, JointRateLimits)
            or cap.unit != unit
            or any(not _finite(x) or x <= 0 for x in (cap.velocity, cap.acceleration))
        ):
            raise InvalidTimingError(
                f"{name} requires positive finite {unit}/s and {unit}/s² limits, got {cap}"
            )
    rows, sources = _instants(trajectory, names)
    try:
        with np.errstate(over="raise", divide="raise", invalid="raise"):
            dwell_ends = _joints(rows, sources, names, limits)
            if tcp is not None:
                # The joint checks have already rejected nonzero dwell derivatives.
                # Omitted axes are parked. Rest carries into the relative TCP too.
                for i in dwell_ends:
                    row = rows[i]
                    rest = np.zeros_like(row.q)
                    rows[i] = _Sample(row.time_s, row.q, rest, rest)
                check_tcp(env, names, rows, sources, tcp)
    except (FloatingPointError, OverflowError) as error:
        raise InvalidTimingError("Nonfinite timing calculation") from error
