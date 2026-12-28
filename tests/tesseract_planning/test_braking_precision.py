"""Distinguish exact braking boundaries from genuinely excessive rates (#588)."""

import numpy as np
import pytest

from tesseract_robotics.planning import JointRateLimits, TCPLimits, TimingViolation, TrajectoryPoint
from tests.tesseract_time_parameterization.test_relative_tcp_kinematics import URDF

from .test_check_timing_tcp import cell


@pytest.mark.parametrize("direction", [-1, 1])
def test_braking_to_zero_cannot_make_progress_in_reverse(direction: int) -> None:
    robot = cell()
    limits = {"wrist": JointRateLimits("rad", 1, 1)}
    # Starting and ending at +1/4 rad/s, maximum braking for half a second
    # then accelerating back integrates to exactly zero in one second.
    velocity = np.array([direction / 4])
    start = TrajectoryPoint(["wrist"], np.zeros(1), velocity, time=0)
    # A binary step smaller than 128 ulps of the two cancelling rates.
    step = direction * 2.0**-48
    forward = TrajectoryPoint(["wrist"], np.array([step]), velocity, time=1)
    reverse = TrajectoryPoint(["wrist"], np.array([-step]), velocity, time=1)
    robot.check_timing([start, forward], limits)
    with pytest.raises(TimingViolation, match=r"0\.\.1 wrist mean rate bound .*rad/s"):
        robot.check_timing([start, reverse], limits)


@pytest.mark.parametrize("direction", [-1, 1])
def test_small_endpoint_excess_cannot_close_a_tcp_chord(direction: int) -> None:
    robot = cell(URDF.replace("revolute", "prismatic").replace("0 0 1", "1 0 0"))
    frame = robot.get_manipulator_info("cell", "flange", "part")
    names = ["slide", "wrist"]
    limits = {name: JointRateLimits("m", 2, 10) for name in names}
    tcp = TCPLimits(frame, acceleration_m_s2=972 / 1024)

    def check(extra: float) -> None:
        # The two signed ramp areas cancel at the exact limit. Increasing
        # both endpoint rates shifts the whole braking profile by extra/1024 m/s.
        unit = direction / 1024
        start = TrajectoryPoint(names, np.zeros(2), np.array([512, 851 + extra]) * unit, time=0)
        end = TrajectoryPoint(
            names, np.full(2, 512 * unit), np.array([512, 635 + extra]) * unit, time=1
        )
        robot.check_timing([start, end], limits, tcp=tcp)

    check(0)
    with pytest.raises(
        TimingViolation, match=r"0\.\.1 TCP flange in part linear travel bound mean rate"
    ):
        check(2.0**-38)


@pytest.mark.parametrize("direction", [-1, 1])
def test_shifted_braking_bound_preserves_the_last_bit(direction: int) -> None:
    robot = cell()
    limits = {"wrist": JointRateLimits("rad", 1, 972 / 1024)}
    # Brake from 339 to -255 for 11/18 s, then reach 123 in 7/18 s
    # (rates in 1/1024 rad/s). The two signed areas cancel. Adding a
    # common rate gives exactly that many radians of travel over one second.
    shift = 2.0**-18
    start = TrajectoryPoint(
        ["wrist"], np.zeros(1), np.array([direction * (339 / 1024 + shift)]), time=0
    )

    def check(distance: float) -> None:
        end = TrajectoryPoint(
            ["wrist"],
            np.array([direction * distance]),
            np.array([direction * (123 / 1024 + shift)]),
            time=1,
        )
        robot.check_timing([start, end], limits)

    check(shift)
    with pytest.raises(TimingViolation, match=r"0\.\.1 wrist mean rate bound .*rad/s"):
        check(np.nextafter(shift, 0.0))


@pytest.mark.parametrize("direction", [-1, 1])
def test_braking_uses_both_absolute_timestamps(direction: int) -> None:
    robot = cell()
    limits = {"wrist": JointRateLimits("rad", 1, 1)}
    velocity = np.array([direction / 4])

    # Both durations round to 1 s. The minimum signed distance is dt*(1-dt)/4.
    # A shift of 2**-54 s moves that boundary by almost 2**-56 rad.
    def check(sign: int) -> None:
        start = TrajectoryPoint(["wrist"], np.zeros(1), velocity, time=3 / 8 + sign * 2.0**-54)
        end = TrajectoryPoint(
            ["wrist"], np.array([direction * sign * 2.0**-57]), velocity, time=11 / 8
        )
        robot.check_timing([start, end], limits)

    check(-1)
    with pytest.raises(TimingViolation, match=r"0\.\.1 wrist mean rate bound .*rad/s"):
        check(1)


@pytest.mark.parametrize("direction", [-1, 1])
def test_signed_ramp_accounts_for_unequal_endpoint_rates(direction: int) -> None:
    robot = cell()
    limits = {"wrist": JointRateLimits("rad", 1, 1)}
    # The unequal rates reduce maximum displacement by the squared offset.
    # At this scale our relative allowance covers 1.125 * 2**-54 rad.
    shift, offset = 9 / 4096, 2.0**-28
    rate = shift - 1 / 4
    start = TrajectoryPoint(["wrist"], np.zeros(1), np.array([direction * (rate + offset)]), time=0)

    def check(distance: float) -> None:
        end = TrajectoryPoint(
            ["wrist"],
            np.array([direction * distance]),
            np.array([direction * (rate - offset)]),
            time=1,
        )
        robot.check_timing([start, end], limits)

    check(shift - offset**2)
    with pytest.raises(TimingViolation, match=r"0\.\.1 wrist mean rate bound .*rad/s"):
        check(shift + 2.0**-54)
