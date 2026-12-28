"""Named, all-revolute snapshots and timed previews for a single fixed-base arm."""

from collections.abc import Mapping, Sequence
from math import isfinite
from typing import NamedTuple, NewType

from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from tesseract_robotics.planning import PlanningResult
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

AnglesRad = NewType("AnglesRad", tuple[float, ...])
RosNs = NewType("RosNs", int)
SteadyNs = NewType("SteadyNs", int)
type LimitsRad = Mapping[str, tuple[float, float]]

NS_PER_SECOND = 1_000_000_000
# Example freshness budget, ten missed samples at 20 Hz. Choose for the actual source.
MAX_AGE_NS = NS_PER_SECOND // 2
# The ABB planning tests use this absolute joint goal tolerance in radians.
GOAL_TOL_RAD = 1e-4
# A ROS Duration stores seconds as a signed int32.
END_NS = (2**31) * NS_PER_SECOND


class PreviewError(Exception):
    """The request cannot yield a valid preview."""


class AxisError(PreviewError):
    """Missing, unknown or duplicate joint."""


class VectorError(PreviewError):
    """A joint vector is malformed."""


class JointLimitError(PreviewError):
    """A joint position is outside its model limits."""


class ClockError(PreviewError):
    """A measurement is no longer current."""


class NoState(PreviewError):
    """No coherent measurement is available."""


class MotionChanged(PreviewError):
    """The source pose became invalid during planning."""


class PlanError(PreviewError):
    """Planning returned no usable motion."""


class EndpointError(PreviewError):
    """The plan does not connect the requested poses."""


class TimingError(PreviewError):
    """Timestamps cannot represent a strictly timed preview."""


class Instant(NamedTuple):
    """ROS time dates the measurement. Steady time detects a silent publisher."""

    ros: RosNs
    steady: SteadyNs


def _columns(names: Sequence[str], limits: LimitsRad) -> list[int]:
    index = {name: i for i, name in enumerate(names)}
    if len(index) != len(names) or index.keys() != limits.keys():
        raise AxisError(f"Expected each of {list(limits)} once, got {list(names)}")
    return [index[name] for name in limits]


def _vector(values: Sequence[float], columns: list[int], field: str) -> list[float]:
    if len(values) != len(columns) or not all(map(isfinite, values)):
        raise VectorError(f"{field} requires one finite value per joint")
    return [float(values[i]) for i in columns]


def _positions(values: Sequence[float], columns: list[int], limits: LimitsRad) -> AnglesRad:
    q = AnglesRad(tuple(_vector(values, columns, "position")))
    for (name, (lower, upper)), angle in zip(limits.items(), q, strict=True):
        if not lower <= angle <= upper:
            raise JointLimitError(f"{name} at {angle} rad outside [{lower}, {upper}] rad")
    return q


def _stamp(msg: JointState) -> RosNs:
    time = msg.header.stamp
    if not 0 <= time.nanosec < NS_PER_SECOND:
        raise ClockError("Malformed stamp")
    return RosNs(time.sec * NS_PER_SECOND + time.nanosec)


def _fresh(stamp: RosNs, now: Instant) -> None:
    if stamp <= 0:
        raise ClockError("A positive ROS stamp is required")
    age = now.ros - stamp
    if age < 0:
        raise ClockError(f"Measurement is in the future by {-age} ns")
    if age > MAX_AGE_NS:
        raise ClockError(f"ROS measurement age {age} ns exceeds {MAX_AGE_NS} ns")


def angles(msg: JointState, limits: LimitsRad, now: Instant) -> AnglesRad:
    """Read exactly one complete, dated sample, in model order."""
    _fresh(_stamp(msg), now)
    columns = _columns(msg.name, limits)
    if msg.velocity:
        _vector(msg.velocity, columns, "velocity")
    if msg.effort:
        _vector(msg.effort, columns, "effort")
    return _positions(msg.position, columns, limits)


def named_target(
    names: Sequence[str], positions_rad: Sequence[float], limits: LimitsRad
) -> AnglesRad:
    """Resolve the goal by identity, independently of the sensor message order."""
    return _positions(positions_rad, _columns(names, limits), limits)


def _close(left: AnglesRad, right: AnglesRad) -> bool:
    return all(abs(a - b) <= GOAL_TOL_RAD for a, b in zip(left, right, strict=True))


class StateWindow:
    """Single executor thread. Only the worker's immutable start and goal leave it."""

    def __init__(self, limits: LimitsRad) -> None:
        self.limits = limits
        self.epoch = 0
        self._last_local = RosNs(0)
        self._last_stamp = RosNs(0)
        self.latest: tuple[RosNs, SteadyNs, AnglesRad] | None = None
        self.origin: AnglesRad | None = None

    def reset(self) -> None:
        """Only a clock discontinuity permits an earlier timestamp."""
        self._last_local = RosNs(0)
        self._last_stamp = RosNs(0)
        self.epoch += 1
        self.invalidate()

    def track_clock(self, now: Instant) -> None:
        """Record a local reading, including the one at goal acceptance."""
        # Jazzy's jump callback misses system clock steps. Only a local reading
        # can distinguish a rewind from a delayed encoder packet.
        if now.ros < self._last_local:
            self.reset()
        self._last_local = now.ros

    def invalidate(self) -> None:
        """Break tracking without admitting earlier measurements from this clock epoch."""
        self.latest = None
        self.origin = None

    def observe(self, msg: JointState, now: Instant) -> None:
        self.track_clock(now)
        try:
            q = angles(msg, self.limits, now)
            stamp = _stamp(msg)
            if stamp < self._last_stamp or (stamp == self._last_stamp and self.latest is None):
                raise ClockError("A newer joint state is required")
            if self.latest is not None:
                last, arrival, previous = self.latest
                if stamp == last:
                    if previous != q:
                        raise ClockError("Conflicting positions at the same time")
                    return  # Replays cannot extend the steady-clock deadline.
                # Check the age of the previous sample at receipt, before replacing it.
                if now.steady - arrival > MAX_AGE_NS or now.ros - last > MAX_AGE_NS:
                    self.origin = None
        except PreviewError:
            self.invalidate()
            raise
        if self.origin is not None and not _close(q, self.origin):
            self.origin = None
        self._last_stamp = stamp
        self.latest = stamp, now.steady, q

    def _current(self, now: Instant) -> AnglesRad:
        if self.latest is None:
            raise NoState("Waiting for a complete joint state")
        stamp, arrival, q = self.latest
        _fresh(stamp, now)
        silence = now.steady - arrival
        if silence > MAX_AGE_NS:
            raise ClockError(f"No new measurement for {silence} ns on the steady clock")
        return q

    def begin(self, now: Instant) -> AnglesRad:
        self.track_clock(now)
        self.origin = self._current(now)
        return self.origin

    def confirm(self, now: Instant) -> None:
        self.track_clock(now)
        if self.origin is None:
            raise MotionChanged("State changed or tracking was lost while planning")
        self._current(now)


def trajectory(
    result: PlanningResult, limits: LimitsRad, start: AnglesRad, goal: AnglesRad
) -> JointTrajectory:
    """Validate both ends and every point before publishing a single message."""
    if not result.successful or len(result) < 2:
        raise PlanError(result.message or "A preview requires at least two points")

    message = JointTrajectory(joint_names=list(limits))
    previous_ns = -1
    for i, state in enumerate(result):
        columns = _columns(state.joint_names, limits)
        q = _positions(state.positions.tolist(), columns, limits)
        if i == 0 and not _close(q, start):
            raise EndpointError("The first point differs from the measured start")
        if i == len(result) - 1 and not _close(q, goal):
            raise EndpointError("The last point differs from the requested goal")

        seconds = state.time
        if seconds is None or not 0 <= seconds < END_NS / NS_PER_SECOND:
            raise TimingError(f"Invalid time at point {i}")
        ns = round(seconds * NS_PER_SECOND)
        if ns >= END_NS or ns <= previous_ns or (i == 0 and ns != 0):
            raise TimingError(f"Need zero then strictly increasing nanoseconds at point {i}")
        previous_ns = ns
        sec, nsec = divmod(ns, NS_PER_SECOND)
        point = JointTrajectoryPoint(positions=list(q))
        point.time_from_start = Duration(sec=sec, nanosec=nsec)
        if state.velocities is not None:
            point.velocities = _vector(state.velocities.tolist(), columns, "velocity")
        if state.accelerations is not None:
            point.accelerations = _vector(state.accelerations.tolist(), columns, "acceleration")
        message.points.append(point)
    return message
