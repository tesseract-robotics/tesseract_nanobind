"""Independent TCP ramp limits with a translating tool or working frame (#588)."""

from dataclasses import replace

import numpy as np
import pytest

from tesseract_robotics.planning import JointRateLimits, TCPLimits, TimingViolation, TrajectoryPoint
from tesseract_robotics.planning.timing import UnsupportedTimingError
from tests.tesseract_time_parameterization.test_relative_tcp_kinematics import URDF

from .test_check_timing_tcp import cell

# Allow the joints to complete every trial. Only the relative TCP caps should trip.
SLIDE = JointRateLimits("m", 2, 10)
WRIST = JointRateLimits("rad", 2, 10)


@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize(("tool", "base"), [("part", "base"), ("flange", "part")])
def test_signed_progress_and_braking(direction: int, tool: str, base: str) -> None:
    robot = cell()
    frame = robot.get_manipulator_info("cell", tool, base)

    def check(distance_m: float, start_m_s: float, end_m_s: float, cap_m_s2: float) -> None:
        start = TrajectoryPoint(["slide"], np.zeros(1), np.array([direction * start_m_s]), time=0)
        end = TrajectoryPoint(
            ["slide"], np.array([direction * distance_m]), np.array([direction * end_m_s]), time=1
        )
        tcp = TCPLimits(frame, speed_m_s=1, acceleration_m_s2=cap_m_s2)
        robot.check_timing([start, end], {"slide": SLIDE}, tcp=tcp)

    # In 1 s at 2 m/s² the triangular velocity increment contributes at most 0.5 m.
    check(0.1, -0.4, -0.4, 2)
    with pytest.raises(TimingViolation, match=rf"0\.\.1 TCP {tool} in {base} linear.*m/s"):
        check(0.4, -0.4, -0.4, 2)

    # With opposite endpoint rates, the ramps to and from 1 m/s take 1/4 and 3/4 s.
    for rate in (-0.5, 0.5):
        check(3 / 8, rate, -rate, 2)
        with pytest.raises(TimingViolation, match="linear travel bound"):
            check(0.5, rate, -rate, 2)

    # Braking from 0.75 m/s and returning to it at 1 m/s² consumes at least 0.5 m.
    # Going via the speed cap allows at most 15/16 m.
    check(0.5, 0.75, 0.75, 1)
    check(15 / 16, 0.75, 0.75, 1)
    for outside_m in (3 / 8, 31 / 32):
        with pytest.raises(TimingViolation, match="linear travel bound"):
            check(outside_m, 0.75, 0.75, 1)


def test_lateral_velocity_is_not_progress_along_the_chord() -> None:
    # Two orthogonal slides. Relative position in the part frame is [-slide, wrist, 0].
    robot = cell(URDF.replace("revolute", "prismatic").replace("0 0 1", "0 1 0"))
    frame = robot.get_manipulator_info("cell", "flange", "part")
    limits = {"slide": SLIDE, "wrist": SLIDE}
    # Constant acceleration [0.4, -0.3] m/s². Reverse the joint order on the last row.
    start = TrajectoryPoint(["slide", "wrist"], np.zeros(2), np.array([-0.1, 0.55]), time=0)
    end = TrajectoryPoint(["wrist", "slide"], np.array([0.4, -0.3]), np.array([0.25, -0.5]), time=1)
    robot.check_timing([start, end], limits, tcp=TCPLimits(frame, acceleration_m_s2=0.5))

    # Both velocities are now perpendicular to the 0.5 m chord. A 1.5 m/s²
    # cap permits at most 0.375 m of progress along it in one second.
    sideways = [
        replace(start, velocities=np.array([0.2, 0.15])),
        replace(end, velocities=np.array([-0.15, -0.2])),
    ]
    with pytest.raises(TimingViolation, match="flange in part linear travel bound"):
        robot.check_timing(sideways, limits, tcp=TCPLimits(frame, acceleration_m_s2=1.5))


def test_zero_relative_displacement_does_not_make_common_motion_a_dwell() -> None:
    robot = cell(URDF.replace("revolute", "prismatic").replace("0 0 1", "1 0 0"))
    tcp = TCPLimits(robot.get_manipulator_info("cell", "flange", "part"), acceleration_m_s2=1)
    limits = {"slide": SLIDE, "wrist": SLIDE}
    start = TrajectoryPoint(["slide", "wrist"], np.zeros(2), np.full(2, 0.5), time=0)
    end = replace(start, positions=np.full(2, 0.5), time=1)
    robot.check_timing([start, end], limits, tcp=tcp)

    # A relative velocity of +0.4 m/s can reverse to -0.4 and close the chord.
    # Returning to +0.4 instead requires at least 0.15 m of signed progress.
    moving = replace(start, velocities=np.array([0.5, 0.9]))
    robot.check_timing([moving, replace(end, velocities=np.array([0.5, 0.1]))], limits, tcp=tcp)
    with pytest.raises(TimingViolation, match="linear travel bound"):
        robot.check_timing([moving, replace(end, velocities=moving.velocities)], limits, tcp=tcp)


@pytest.mark.parametrize("cap", ["linear", "feed", "angular"])
def test_dwell_rates_bound_motion_on_both_sides(cap: str) -> None:
    robot = cell()
    frame = robot.get_manipulator_info("cell", "flange", "part")
    joint = "wrist" if cap == "angular" else "slide"
    limits = {joint: WRIST if cap == "angular" else SLIDE}
    tcp = {
        "linear": TCPLimits(frame, acceleration_m_s2=1),
        "feed": TCPLimits(frame, feed_acceleration_m_s2=1),
        "angular": TCPLimits(frame, angular_acceleration_rad_s2=1),
    }[cap]

    def traverse(duration_s: float) -> list[TrajectoryPoint]:
        # A ten-second dwell at either end establishes rest without supplied derivatives.
        times_s = (0, 10, 10 + duration_s, 20 + duration_s)
        return [
            TrajectoryPoint([joint], np.array([q]), time=t)
            for q, t in zip((0, 0, 1, 1), times_s, strict=True)
        ]

    # Rest to rest over one metre or radian needs two one-second ramps.
    valid = traverse(2)
    robot.check_timing(valid, limits, tcp=tcp)
    assert all(p.velocities is None and p.accelerations is None for p in valid)
    with pytest.raises(TimingViolation, match=r"1\.\.2 TCP flange in part"):
        robot.check_timing(traverse(1), limits, tcp=tcp)
    with pytest.raises(TimingViolation, match=rf"1\.\.2 TCP flange in part {cap}.*rest.*2.*s"):
        robot.check_timing(traverse(1.75), limits, tcp=tcp)
    # Removing both dwells makes the boundary rates unknown.
    with pytest.raises(UnsupportedTimingError):
        robot.check_timing(valid[1:3], limits, tcp=tcp)


def test_one_dwell_constrains_only_its_own_endpoint() -> None:
    robot = cell()
    frame = robot.get_manipulator_info("cell", "flange", "part")
    tcp = TCPLimits(frame, acceleration_m_s2=1)
    # From rest in 1 s, constant acceleration reaches 0.5 m at 1 m/s.
    a = TrajectoryPoint(["slide"], np.zeros(1), time=0)
    b = replace(a, time=10)
    c = replace(b, positions=np.array([0.5]), time=11)
    robot.check_timing([a, b, c], {"slide": SLIDE}, tcp=tcp)
    with pytest.raises(TimingViolation, match=r"1\.\.2 TCP flange in part.*m/s²"):
        robot.check_timing([a, b, replace(c, positions=np.ones(1))], {"slide": SLIDE}, tcp=tcp)
