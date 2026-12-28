"""Independent joint timing bounds for imported and planned states."""

from dataclasses import replace
from typing import cast

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning import Robot, TrajectoryPoint
from tesseract_robotics.planning.errors import (
    DuplicateJointError,
    JointCountMismatchError,
    JointNotFoundError,
    JointValueTypeError,
    NonFiniteJointValueError,
)
from tesseract_robotics.planning.timing import (
    InvalidTimingError,
    JointRateLimits,
    TimingViolation,
    UnsupportedTimingError,
)
from tests.tesseract_time_parameterization.test_relative_tcp_kinematics import SRDF, URDF


@pytest.fixture
def robot() -> Robot:
    env = Environment()
    assert env.init(URDF, SRDF, GeneralResourceLocator())
    return Robot.build(env)


def point(q: float, time_s: float | None) -> TrajectoryPoint:
    return TrajectoryPoint(["wrist"], np.array([q]), time=time_s)


def test_unequal_intervals_with_forged_derivatives(robot: Robot) -> None:
    # Interval means +0.5 and -0.5 rad/s, midpoints 0.5 s apart.
    path = [point(0, 0), point(0.125, 0.25), point(-0.25, 1)]
    limits = {"wrist": JointRateLimits("rad", 1, 1.5)}
    for row in path:
        row.velocities = np.zeros(1)
        row.accelerations = np.zeros(1)
    with pytest.raises(TimingViolation, match=r"0\.\.2.*wrist.*2.*1\.5 rad/s²"):
        robot.check_timing(path, limits)


def test_reorder_all_fields_and_keep_units(robot: Robot) -> None:
    limits = {"slide": JointRateLimits("m", 1, 2), "wrist": JointRateLimits("rad", 3, 5)}
    a = TrajectoryPoint(["wrist", "slide"], np.zeros(2), time=0)
    b = TrajectoryPoint(["slide", "wrist"], np.array([0.5, 1.0]), time=0.5)
    b.velocities = np.array([1.0, 2.0])
    b.accelerations = np.array([0.0, 4.0])
    robot.check_timing([a, b], limits)
    assert b.joint_names == ["slide", "wrist"]
    np.testing.assert_array_equal(b.positions, [0.5, 1.0])
    with pytest.raises(TimingViolation, match="slide.*speed.*2.*1 m/s"):
        robot.check_timing([a, replace(b, positions=np.array([1.0, 1.0]))], limits)
    with pytest.raises(TimingViolation, match="slide.*sample.*2.*1 m/s"):
        robot.check_timing([a, replace(b, velocities=np.array([-2, 0]))], limits)
    with pytest.raises(TimingViolation, match="wrist.*sample.*6.*5 rad/s²"):
        robot.check_timing(
            [a, replace(b, velocities=None, accelerations=np.array([0, -6]))], limits
        )


def test_dwell_keeps_elapsed_time_and_requires_rest(robot: Robot) -> None:
    limits = {"wrist": JointRateLimits("rad", 1, 2)}
    path = [point(0, 0), point(0.5, 1), point(0.5, 4), point(1, 5)]
    robot.check_timing(path, limits)
    for i in (1, 2):
        bad = path.copy()
        bad[i] = replace(path[i], velocities=np.array([0.1]))
        with pytest.raises(TimingViolation, match="wrist.*dwell"):
            robot.check_timing(bad, limits)
    with pytest.raises(TimingViolation, match="wrist.*dwell"):
        robot.check_timing([path[1], replace(path[2], accelerations=np.ones(1))], limits)
    with pytest.raises(InvalidTimingError, match="time"):
        robot.check_timing([path[1], path[1]], limits)
    # A long wait cannot fund the ramp out of the dwell.
    with pytest.raises(TimingViolation, match="wrist.*endpoint"):
        robot.check_timing([path[1], path[2], replace(path[3], time=4.5)], limits)


@pytest.mark.parametrize("time_s", [None, -1.0, 0.0, 0.5, np.nan, np.inf])
def test_bad_clock(robot: Robot, time_s: float | None) -> None:
    with pytest.raises(InvalidTimingError, match="time"):
        robot.check_timing(
            [point(0, 1), point(0.1, time_s)], {"wrist": JointRateLimits("rad", 1, 2)}
        )


def test_names_vectors_and_limits(robot: Robot) -> None:
    a, b = point(0, 0), point(1, 2)
    cap = JointRateLimits("rad", 1, 2)
    limits = {"wrist": cap}
    with pytest.raises(InvalidTimingError):
        robot.check_timing([], limits)
    with pytest.raises(InvalidTimingError, match="sample 1"):
        robot.check_timing([a, cast(TrajectoryPoint, object())], limits)
    with pytest.raises(DuplicateJointError):
        robot.check_timing([a, replace(b, joint_names=["wrist", "wrist"])], limits)
    with pytest.raises(JointNotFoundError):
        robot.check_timing([a, replace(b, joint_names=["missing"])], limits)
    with pytest.raises(JointNotFoundError):
        robot.check_timing([replace(a, joint_names=["missing"]), b], {"missing": cap})
    with pytest.raises(JointCountMismatchError):
        robot.check_timing([a, replace(b, velocities=np.zeros(2))], limits)
    with pytest.raises(JointValueTypeError):
        robot.check_timing([a, replace(b, positions=np.array([True]))], limits)
    with pytest.raises(NonFiniteJointValueError):
        robot.check_timing([a, replace(b, accelerations=np.array([np.nan]))], limits)
    with pytest.raises(NonFiniteJointValueError):
        robot.check_timing([a, point(np.inf, 2)], limits)
    for bad in (
        {},
        {**limits, "slide": cap},
        {"wrist": replace(cap, unit="m")},
        {"wrist": replace(cap, velocity=0)},
        {"wrist": replace(cap, acceleration=np.inf)},
    ):
        with pytest.raises(InvalidTimingError):
            robot.check_timing([a, b], bad)
    with pytest.raises(UnsupportedTimingError):
        robot.check_timing([a, b], limits, continuous=True)


def test_invalid_types_do_not_turn_into_scalar_rates(robot: Robot) -> None:
    limits = {"wrist": JointRateLimits("rad", 1, 2)}
    with pytest.raises(InvalidTimingError, match="time"):
        robot.check_timing([point(0, 0), point(0.5, True)], limits)
    with pytest.raises(InvalidTimingError, match="time"):
        robot.check_timing([point(0, 0), point(0.5, 10**400)], limits)
    with pytest.raises(InvalidTimingError, match="wrist"):
        robot.check_timing([point(0, 0), point(0.5, 1)], {"wrist": JointRateLimits("rad", True, 2)})


@pytest.mark.parametrize("field", ["positions", "velocities", "accelerations"])
@pytest.mark.parametrize(
    "values",
    [
        pytest.param([True, 0.0], id="promoted-flag"),
        pytest.param(np.ma.array([0.0, 0.0], mask=[True, False]), id="missing-coordinate"),
    ],
)
def test_missing_or_boolean_samples_cannot_pass_as_numbers(
    robot: Robot, field: str, values: NDArray[np.float64]
) -> None:
    limits = {"slide": JointRateLimits("m", 1, 2), "wrist": JointRateLimits("rad", 3, 5)}
    a = TrajectoryPoint(["slide", "wrist"], np.zeros(2), time=0)
    b = TrajectoryPoint(["slide", "wrist"], np.full(2, 0.5), time=2)
    setattr(b, field, values)
    with pytest.raises(JointValueTypeError, match=field + ".*sample 1"):
        robot.check_timing([a, b], limits)


def test_rest_to_rest_speed_and_acceleration_together(robot: Robot) -> None:
    # One radian at 1 rad/s with ramps at 2.5 rad/s² needs 1 + 1/2.5 seconds.
    limits = {"wrist": JointRateLimits("rad", 1, 2.5)}
    a, b = point(0, 0), point(1, 1.4)
    a.velocities = np.zeros(1)
    b.velocities = np.zeros(1)
    robot.check_timing([a, b], limits)
    with pytest.raises(TimingViolation, match="wrist.*rest.*1.4"):
        robot.check_timing([a, replace(b, time=1.2)], limits)


@pytest.mark.parametrize("velocity", [1.0, np.float32(1)])
@pytest.mark.parametrize("acceleration", [3.0, np.float32(3), 25.0, np.float32(25)])
def test_rest_to_rest_limit_precision(robot: Robot, velocity: float, acceleration: float) -> None:
    # For 1 rad at 1 rad/s, Tmin = 1 + 1/a. Float32 rounds 1/3 up and 1/25 down.
    limits = {"wrist": JointRateLimits("rad", velocity, acceleration)}
    start = replace(point(0, 0), velocities=np.zeros(1))
    end = replace(point(1, 1 + 1 / float(acceleration)), velocities=np.zeros(1))
    robot.check_timing([start, end], limits)

    short = 1 + float(np.float32(1 / 25))
    with pytest.raises(TimingViolation, match="wrist.*rest-to-rest minimum"):
        robot.check_timing([start, replace(end, time=short)], limits)


def test_nonzero_endpoint_velocities_also_need_ramp_time(robot: Robot) -> None:
    limits = {"wrist": JointRateLimits("rad", 1, 2)}
    # Two 0.4 s ramps at 2 rad/s² from 0.2 to 1 rad/s cover 0.48 rad.
    # Only 0.2 s remains at top speed. A mean speed below 1 is insufficient.
    start = replace(point(0, 0), velocities=np.array([0.2]))
    end = replace(point(0.68, 1), velocities=np.array([0.2]))
    robot.check_timing([start, end], limits)
    with pytest.raises(TimingViolation, match="wrist.*bound"):
        robot.check_timing([start, replace(end, positions=np.array([0.9]))], limits)


@pytest.mark.parametrize("direction", [-1, 1])
def test_joint_displacement_respects_the_sign_of_both_velocities(
    robot: Robot, direction: int
) -> None:
    limits = {"wrist": JointRateLimits("rad", 1, 1)}
    # In 1 s the best possible reversal adds 0.25 rad to the signed
    # displacement at the initial velocity (-0.1 rad/s in the direction of travel).
    v = np.array([-0.1 * direction])
    start = replace(point(0, 0), velocities=v)
    end = replace(point(0.15 * direction, 1), velocities=v)
    robot.check_timing([start, end], limits)
    with pytest.raises(TimingViolation, match="wrist.*bound"):
        robot.check_timing([start, replace(end, positions=np.array([0.3 * direction]))], limits)


def test_rate_roundoff_does_not_scale_up_tiny_caps(robot: Robot) -> None:
    # Use a binary fraction so the interval speed lands exactly at its limit.
    speed = 2.0**-40
    limits = {"wrist": JointRateLimits("rad", speed, 1)}
    robot.check_timing([point(0, 0), point(speed, 1)], limits)
    with pytest.raises(TimingViolation, match="wrist.*rad/s"):
        robot.check_timing([point(0, 0), point(2 * speed, 1)], limits)


def test_unrepresentable_interval_speed_fails_explicitly(robot: Robot) -> None:
    limits = {"wrist": JointRateLimits("rad", 1, 1)}
    shortest_positive_time = float(np.nextafter(0.0, 1.0))
    with pytest.raises(InvalidTimingError, match="Nonfinite"):
        robot.check_timing([point(0, 0), point(1, shortest_positive_time)], limits)


@pytest.mark.parametrize(("steps", "harmonic"), [(72, 0.0), (144, 0.01)])
def test_pipe_lead_from_geometry(robot: Robot, steps: int, harmonic: float) -> None:
    # Original and corrected 12 mm lead-ins on a tube of radius 100 mm (#581).
    theta = np.linspace(-np.pi, 0, steps + 1)
    x = 0.012 * (np.sin(theta) + harmonic * np.sin(3 * theta))
    y = 0.012 * (1 - np.cos(theta))
    z = np.sqrt(0.1**2 - x**2)
    length = np.r_[0, np.cumsum(np.linalg.norm(np.diff([x, y, z]), axis=0))]
    # The 0.4 m/s² ramp reaches 0.08 m/s after 8 mm. The rim follows at speed.
    t = np.where(length < 0.008, np.sqrt(2 * length / 0.4), length / 0.08 + 0.1)
    q = -np.arcsin(x / 0.1)
    means = np.diff(q) / np.diff(t)
    bounds = 2 * abs(np.diff(means)) / (t[2:] - t[:-2])
    path = [point(float(angle), float(time)) for angle, time in zip(q, t, strict=True)]
    limits = {"wrist": JointRateLimits("rad", 1, 5)}
    if harmonic:
        assert bounds.max() < 5
        robot.check_timing(path, limits)
    else:
        assert (bounds > 5).sum() == 17
        assert round(float(bounds.max()), 6) == 5.372078
        i = int(bounds.argmax())
        with pytest.raises(TimingViolation, match=r"5\.372078.*5 rad/s²"):
            robot.check_timing(path[i : i + 3], limits)
