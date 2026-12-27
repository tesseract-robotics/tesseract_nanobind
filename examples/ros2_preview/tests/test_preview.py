"""Preview boundary with real ROS messages and deliberately malformed solver output."""

from math import inf, nan

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState
from tesseract_robotics.planning import PlanningResult, TrajectoryPoint
from trajectory_msgs.msg import JointTrajectory

from preview_contract import (
    MAX_AGE_NS,
    AnglesRad,
    AxisError,
    ClockError,
    EndpointError,
    Instant,
    JointLimitError,
    MotionChanged,
    NoState,
    PlanError,
    RosNs,
    StateWindow,
    SteadyNs,
    TimingError,
    VectorError,
    angles,
    trajectory,
)

LIMITS = {"waist": (-1.0, 1.0), "wrist": (-2.0, 2.0)}
START = AnglesRad((0.2, 0.1))
GOAL = AnglesRad((0.4, 0.3))
NOW = Instant(RosNs(1_000_000_000), SteadyNs(0))


def sample() -> JointState:
    msg = JointState(name=["wrist", "waist"], position=[0.1, 0.2])
    msg.header.stamp = Time(sec=1)
    return msg


def plan() -> PlanningResult:
    return PlanningResult(
        True,
        trajectory=[
            TrajectoryPoint(["waist", "wrist"], np.array(START), time=0.0),
            TrajectoryPoint(
                ["wrist", "waist"],
                np.array(GOAL[::-1]),
                np.array([0.5, 0.6]),
                np.array([-0.2, -0.1]),
                1.9999999998,
            ),
        ],
    )


def test_order_derivatives_and_carry_through_real_ros_codec() -> None:
    assert angles(sample(), LIMITS, NOW) == START
    message = trajectory(plan(), LIMITS, START, GOAL)
    wire = deserialize_message(serialize_message(message), JointTrajectory)
    assert wire.joint_names == list(LIMITS)
    first, last = wire.points
    assert tuple(first.positions) == START
    assert not first.velocities and not first.accelerations
    assert tuple(last.positions) == GOAL
    assert list(last.velocities) == [0.6, 0.5]
    assert list(last.accelerations) == [-0.1, -0.2]
    assert (last.time_from_start.sec, last.time_from_start.nanosec) == (2, 0)


@pytest.mark.parametrize("names", [["waist"], ["waist", "waist"], ["waist", "other"]])
def test_broken_joint_identity(names: list[str]) -> None:
    msg = sample()
    msg.name = names
    with pytest.raises(AxisError):
        angles(msg, LIMITS, NOW)
    result = plan()
    result[1].joint_names = names
    with pytest.raises(AxisError):
        trajectory(result, LIMITS, START, GOAL)


@pytest.mark.parametrize("field", ["velocity", "position", "effort"])
def test_bad_sensor_array(field: str) -> None:
    msg = sample()
    setattr(msg, field, [0.0])
    with pytest.raises(VectorError):
        angles(msg, LIMITS, NOW)
    setattr(msg, field, [nan, 0.0])
    with pytest.raises(VectorError):
        angles(msg, LIMITS, NOW)


def test_refuse_out_of_range_goal_before_planning() -> None:
    msg = sample()
    msg.position[1] = 1.1
    with pytest.raises(JointLimitError, match="waist"):
        angles(msg, LIMITS, NOW)


@pytest.mark.parametrize("stamp", [0, NOW.ros - MAX_AGE_NS - 1, NOW.ros + 1])
def test_stale_unstamped_future(stamp: int) -> None:
    msg = sample()
    sec, ns = divmod(stamp, 1_000_000_000)
    msg.header.stamp = Time(sec=sec, nanosec=ns)
    with pytest.raises(ClockError):
        angles(msg, LIMITS, NOW)


@pytest.mark.parametrize("timestamp", [None, nan, inf, -0.1, 0.0, 0.4e-9, float(2**31)])
def test_bad_or_unrepresentable_time(timestamp: float | None) -> None:
    result = plan()
    result[1].time = timestamp
    with pytest.raises(TimingError):
        trajectory(result, LIMITS, START, GOAL)


def test_check_both_endpoints_even_if_solver_succeeded() -> None:
    for i in (0, 1):
        result = plan()
        result[i].positions[0] += 0.01
        with pytest.raises(EndpointError):
            trajectory(result, LIMITS, START, GOAL)


def test_plan_failure_or_missing_motion() -> None:
    for result in (PlanningResult(False, "no path"), PlanningResult(True)):
        with pytest.raises(PlanError):
            trajectory(result, LIMITS, START, GOAL)


def test_never_drop_a_bad_intermediate_point() -> None:
    result = plan()
    result.trajectory.insert(1, TrajectoryPoint(list(LIMITS), np.array(START), time=1.0))
    assert len(trajectory(result, LIMITS, START, GOAL).points) == 3
    result[1].velocities = np.array([nan, 0.1])
    with pytest.raises(VectorError):
        trajectory(result, LIMITS, START, GOAL)


def test_stale_at_completion_even_if_ros_time_paused() -> None:
    state = StateWindow(LIMITS)
    state.observe(sample(), NOW)
    assert state.begin(NOW) == START
    with pytest.raises(ClockError):
        state.confirm(Instant(NOW.ros, SteadyNs(MAX_AGE_NS + 1)))


def test_moved_then_returned_still_invalidates_a_solve() -> None:
    state = StateWindow(LIMITS)
    state.observe(sample(), NOW)
    assert state.begin(NOW) == START
    for ns, angle in enumerate([0.3, 0.1], start=1):
        msg = sample()
        msg.header.stamp.nanosec = ns
        msg.position[0] = angle
        state.observe(msg, Instant(RosNs(NOW.ros + ns), SteadyNs(ns)))
    with pytest.raises(MotionChanged):
        state.confirm(Instant(RosNs(NOW.ros + 2), SteadyNs(2)))


def test_bad_update_cannot_resurrect_a_previous_state() -> None:
    state = StateWindow(LIMITS)
    state.observe(sample(), NOW)
    msg = sample()
    msg.name = ["waist"]
    with pytest.raises(AxisError):
        state.observe(msg, NOW)
    with pytest.raises(NoState):
        state.begin(NOW)


def test_reset_prevents_use_across_clock_epochs() -> None:
    state = StateWindow(LIMITS)
    state.observe(sample(), NOW)
    state.begin(NOW)
    state.reset()
    with pytest.raises(NoState):
        state.begin(NOW)
    state.observe(sample(), NOW)
    with pytest.raises(MotionChanged):
        state.confirm(NOW)


def test_delayed_sample_cannot_bridge_a_tracking_gap() -> None:
    state = StateWindow(LIMITS)
    state.observe(sample(), NOW)
    state.begin(NOW)
    delayed = sample()
    delayed.header.stamp.nanosec = MAX_AGE_NS // 2
    after_gap = Instant(RosNs(NOW.ros + MAX_AGE_NS + 1), SteadyNs(1))
    state.observe(delayed, after_gap)
    with pytest.raises(MotionChanged):
        state.confirm(after_gap)


def test_replaying_a_conflicting_state_does_not_restore_tracking() -> None:
    state = StateWindow(LIMITS)
    state.observe(sample(), NOW)
    conflicting = sample()
    conflicting.position[0] += 0.1
    paused = Instant(NOW.ros, SteadyNs(MAX_AGE_NS + 1))
    for msg in (conflicting, conflicting, sample()):
        with pytest.raises(ClockError):
            state.observe(msg, paused)
        with pytest.raises(NoState):
            state.begin(paused)
    newer = sample()
    newer.header.stamp.nanosec = 1
    resumed = Instant(RosNs(NOW.ros + 1), SteadyNs(paused.steady + 1))
    state.observe(newer, resumed)
    assert state.begin(resumed) == START


def test_clock_rejection_identifies_the_measured_error() -> None:
    msg = sample()
    age = MAX_AGE_NS + 1
    with pytest.raises(ClockError, match=f"age {age} ns exceeds {MAX_AGE_NS} ns"):
        angles(msg, LIMITS, Instant(RosNs(NOW.ros + age), NOW.steady))
    with pytest.raises(ClockError, match="future by 1 ns"):
        angles(msg, LIMITS, Instant(RosNs(NOW.ros - 1), NOW.steady))
    msg.header.stamp = Time()
    with pytest.raises(ClockError, match="positive ROS stamp"):
        angles(msg, LIMITS, NOW)
