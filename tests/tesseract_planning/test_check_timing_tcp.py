"""Timing controls with a moving workpiece and an offset TCP."""

from dataclasses import replace

import numpy as np
import pytest

from tesseract_robotics.common import GeneralResourceLocator, Isometry3d, ManipulatorInfo
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning import Robot, TrajectoryPoint
from tesseract_robotics.planning.timing import (
    InvalidTimingError,
    JointRateLimits,
    TCPLimits,
    TimingViolation,
    UnsupportedTimingError,
)
from tests.tesseract_time_parameterization.test_relative_tcp_kinematics import SRDF, URDF


def cell(urdf: str = URDF) -> Robot:
    env = Environment()
    assert env.init(urdf, SRDF, GeneralResourceLocator())
    return Robot.build(env)


def turn(q: float, t: float, v: float, a: float) -> TrajectoryPoint:
    return TrajectoryPoint(["wrist"], np.array([q]), np.array([v]), np.array([a]), t)


@pytest.mark.parametrize("start", [-2.9, 2.9])
@pytest.mark.parametrize("samples", [2, 3, 11])
def test_one_rotary_axis_uses_the_bounded_wrist_travel(start: float, samples: int) -> None:
    robot = cell()
    limits = {"wrist": JointRateLimits("rad", 3, 100)}
    tcp = TCPLimits(robot.get_manipulator_info("cell", "flange", "part"), angular_speed_rad_s=1)
    # No endpoint rates are specified. At constant speed the full 5.8 rad take 5.8 s,
    # even with only two poses whose shortest rotation is just 2π - 5.8 rad.
    points = [
        TrajectoryPoint(["wrist"], np.array([q]), time=abs(float(q) - start))
        for q in np.linspace(start, -start, samples)
    ]
    robot.check_timing(points, limits, tcp=tcp)
    fast = [replace(p, time=abs(float(p.positions[0]) - start) / 2) for p in points]
    with pytest.raises(TimingViolation, match="flange.*part.*angular speed.*2.*1 rad/s"):
        robot.check_timing(fast, limits, tcp=tcp)


def test_two_rotary_axes_can_cancel_in_the_working_frame() -> None:
    # A rotating workpiece follows the flange exactly, including the long turn.
    urdf = URDF.replace("prismatic", "revolute").replace("1 0 0", "0 0 1")
    urdf = urdf.replace('lower="-1" upper="1" velocity="1"', 'lower="-3" upper="3" velocity="3"')
    robot = cell(urdf)
    limits = {name: JointRateLimits("rad", 3, 10) for name in ("slide", "wrist")}
    tcp = TCPLimits(robot.get_manipulator_info("cell", "flange", "part"), angular_speed_rad_s=0.1)
    points = [
        TrajectoryPoint(["slide", "wrist"], np.full(2, q), time=t)
        for q, t in ((-2.9, 0), (2.9, 2.9))
    ]
    robot.check_timing(points, limits, tcp=tcp)


@pytest.mark.parametrize(("distance", "alpha"), [(1.0, 10.0), (1.0, 2.5), (5.8, 2.5)])
def test_two_sample_turn_needs_time_for_both_ramps(distance: float, alpha: float) -> None:
    robot = cell()
    limits = {"wrist": JointRateLimits("rad", 3, 100)}
    tcp = TCPLimits(
        robot.get_manipulator_info("cell", "flange", "part"),
        angular_speed_rad_s=1,
        angular_acceleration_rad_s2=alpha,
    )
    # The two ramps cover 1/alpha rad and take 2/alpha s. The rest is at 1 rad/s.
    start = turn(-distance / 2, 0, 0, 0)
    end = turn(distance / 2, distance + 1 / alpha, 0, 0)
    robot.check_timing([start, end], limits, tcp=tcp)
    fast = replace(end, time=distance + 0.5 / alpha)
    with pytest.raises(TimingViolation, match="flange.*part.*angular.*rest"):
        robot.check_timing([start, fast], limits, tcp=tcp)


@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize("tcp_limited", [False, True], ids=["joint", "tcp"])
def test_signed_wrist_ramps(direction: int, tcp_limited: bool) -> None:
    robot = cell()
    frame = robot.get_manipulator_info("cell", "flange", "part")
    # Keep one constraint loose enough that only the other can reject the move.
    error = "flange.*part.*angular.*bound" if tcp_limited else "wrist.*bound"

    def check(points: list[TrajectoryPoint], alpha: float) -> None:
        joint = JointRateLimits("rad", 3, 100) if tcp_limited else JointRateLimits("rad", 1, alpha)
        tcp = TCPLimits(
            frame,
            angular_speed_rad_s=1 if tcp_limited else 3,
            angular_acceleration_rad_s2=alpha if tcp_limited else 100,
        )
        robot.check_timing(points, {"wrist": joint}, tcp=tcp)

    d = direction
    # Moving at the cap for 1 s covers exactly 1 rad. Reversing both rates
    # cannot give the same displacement, even though their magnitudes match.
    check([turn(0, 0, d, 0), turn(d, 1, d, 0)], 1)
    with pytest.raises(TimingViolation, match=error):
        check([turn(0, 0, -d, 0), turn(d, 1, -d, 0)], 1)

    # At 2 rad/s² the best reversal adds the area of a triangle of height
    # 1 rad/s in 1 s. Starting and ending at -0.4 gives at most +0.1 rad.
    start = turn(0, 0, -0.4 * d, 2 * d)
    check([start, turn(0.1 * d, 1, -0.4 * d, -2 * d)], 2)
    with pytest.raises(TimingViolation, match=error):
        check([start, turn(0.4 * d, 1, -0.4 * d, -2 * d)], 2)

    # At +0.75 rad/s at both ends, braking then accelerating at 1 rad/s²
    # covers at least 0.5 rad. Two 0.25 s ramps to the speed cap leave
    # 0.5 s of cruise and give at most 15/16 rad. Both bounds are tight.
    for sign, boundary, outside in [(-1, 0.5, 0.375), (1, 15 / 16, 31 / 32)]:
        start = turn(0, 0, 0.75 * d, sign * d)
        check([start, turn(boundary * d, 1, 0.75 * d, -sign * d)], 1)
        with pytest.raises(TimingViolation, match=error):
            check([start, turn(outside * d, 1, 0.75 * d, -sign * d)], 1)


def test_angular_acceleration_compares_vectors_not_only_speeds() -> None:
    robot = cell()
    limits = {"wrist": JointRateLimits("rad", 3, 100)}
    tcp = TCPLimits(
        robot.get_manipulator_info("cell", "flange", "part"), angular_acceleration_rad_s2=1.5
    )
    path = [turn(0, 0, 1, 0), turn(0.1, 1, -1, 0)]
    with pytest.raises(TimingViolation, match="flange.*part.*angular.*2.*1.5 rad/s²"):
        robot.check_timing(path, limits, tcp=tcp)


def test_zero_derivatives_cannot_hide_missing_time_for_the_feed_ramps() -> None:
    robot = cell()
    limits = {"slide": JointRateLimits("m", 1, 10)}
    frame = robot.get_manipulator_info("cell", "flange", "part")
    # A 0.5 m traverse requires two 0.5 s ramps and 0.5 s at 0.5 m/s.
    a = TrajectoryPoint(["slide"], np.zeros(1), np.zeros(1), np.zeros(1), 0)
    b = replace(a, positions=np.array([0.5]), time=1.5)
    for cap in (
        TCPLimits(frame, speed_m_s=0.5, feed_acceleration_m_s2=1),
        TCPLimits(frame, speed_m_s=0.5, acceleration_m_s2=1),
    ):
        robot.check_timing([a, b], limits, tcp=cap)
        with pytest.raises(TimingViolation, match="flange.*part.*rest"):
            robot.check_timing([a, replace(b, time=1.25)], limits, tcp=cap)


@pytest.mark.parametrize(("speed", "alpha", "duration"), [(2, 10, 0.7), (1, 2.5, 1.2)])
def test_unequal_ratios(speed: float, alpha: float, duration: float) -> None:
    robot = cell()
    # Loose joint caps isolate TCP checks even after forging all sample rates.
    limits = {"wrist": JointRateLimits("rad", 3, 100)}
    tcp = TCPLimits(
        robot.get_manipulator_info("cell", "flange", "part"),
        angular_speed_rad_s=1,
        angular_acceleration_rad_s2=alpha,
    )

    # Symmetric ramps. Halfway through the first ramp q = a*t²/2.
    def profile(peak: float, total: float) -> list[TrajectoryPoint]:
        ramp = total - 1 / peak
        a = peak / ramp
        return [
            turn(0, 0, 0, a),
            turn(peak * ramp / 8, ramp / 2, peak / 2, a),
            turn(0.5, total / 2, peak, 0),
            turn(1, total, 0, -a),
        ]

    robot.check_timing(profile(1, 1 + 1 / alpha), limits, tcp=tcp)
    bad = profile(speed, duration)
    with pytest.raises(TimingViolation, match="flange.*part.*rad/s"):
        robot.check_timing(bad, limits, tcp=tcp)
    for row in bad:
        row.velocities = np.zeros(1)
        row.accelerations = np.zeros(1)
    with pytest.raises(TimingViolation, match="flange.*angular.*bound"):
        robot.check_timing(bad, limits, tcp=tcp)


def test_offset_centripetal_and_feed_acceleration() -> None:
    robot = cell()
    offset = Isometry3d.Identity().translate([0.25, 0, 0])
    frame = robot.get_manipulator_info("cell", "flange", "part", tcp_offset=offset)
    limits = {"wrist": JointRateLimits("rad", 3, 10)}
    path = [turn(0, 0, 2, 0), turn(1, 0.5, 2, 0)]
    # At radius 0.25 m, constant speed 0.5 m/s gives 1 m/s² normal to the tangent.
    tcp = TCPLimits(frame, speed_m_s=0.5, feed_acceleration_m_s2=0.1)
    robot.check_timing(path, limits, tcp=tcp)
    with pytest.raises(TimingViolation, match="flange.*part.*1.*0.9 m/s²"):
        robot.check_timing(path, limits, tcp=replace(tcp, acceleration_m_s2=0.9))
    with pytest.raises(TimingViolation, match="feed"):
        robot.check_timing([replace(path[0], accelerations=np.ones(1)), path[1]], limits, tcp=tcp)
    with pytest.raises(UnsupportedTimingError):
        robot.check_timing([replace(path[0], velocities=None), path[1]], limits, tcp=tcp)
    with pytest.raises(InvalidTimingError):
        robot.check_timing(path, limits, tcp=TCPLimits(frame))
    missing = robot.get_manipulator_info("cell", "flange", "part", tcp_offset="absent")
    with pytest.raises(InvalidTimingError, match="absent"):
        robot.check_timing(path, limits, tcp=replace(tcp, frame=missing))


def test_named_tcp_uses_the_environment_and_leaves_the_scene_unchanged() -> None:
    robot = cell()
    robot.env.setState({"slide": 0.25, "wrist": 0.125})
    before = robot.get_state().as_dict()
    frame = robot.get_manipulator_info("cell", "flange", "part", tcp_offset="probe")
    offset = Isometry3d.Identity().translate([0.25, 0, 0])
    robot.env.addFindTCPOffsetCallback(lambda _: offset)
    limits = {"wrist": JointRateLimits("rad", 3, 10)}
    path = [turn(0, 0, 2, 0), turn(1, 0.5, 2, 0)]
    robot.check_timing(path, limits, tcp=TCPLimits(frame, speed_m_s=0.5))
    with pytest.raises(TimingViolation, match="flange.*part.*0.5.*0.4 m/s"):
        robot.check_timing(path, limits, tcp=TCPLimits(frame, speed_m_s=0.4))
    assert robot.get_state().as_dict() == before


def test_bad_tcp_context_is_explicit() -> None:
    robot = cell()
    limits = {"wrist": JointRateLimits("rad", 3, 10)}
    path = [turn(0, 0, 2, 0), turn(1, 0.5, 2, 0)]
    for frame in (
        robot.get_manipulator_info("absent", "flange", "part"),
        robot.get_manipulator_info("cell", "absent", "part"),
        robot.get_manipulator_info("cell", "flange", "absent"),
    ):
        with pytest.raises(InvalidTimingError, match="absent"):
            robot.check_timing(path, limits, tcp=TCPLimits(frame, speed_m_s=1))


def test_callback_cannot_supply_a_left_handed_tool() -> None:
    robot = cell()

    def mirror(_: ManipulatorInfo) -> Isometry3d:
        return Isometry3d(np.diag([-1.0, 1.0, 1.0, 1.0]))

    robot.env.addFindTCPOffsetCallback(mirror)
    frame = robot.get_manipulator_info("cell", "flange", "part", tcp_offset="mirror")
    limits = {"wrist": JointRateLimits("rad", 3, 10)}
    path = [turn(0, 0, 2, 0), turn(1, 0.5, 2, 0)]
    with pytest.raises(InvalidTimingError, match="mirror"):
        robot.check_timing(path, limits, tcp=TCPLimits(frame, speed_m_s=1))


def test_common_motion_and_part_only_motion() -> None:
    robot = cell(URDF.replace("revolute", "prismatic").replace("0 0 1", "1 0 0"))
    frame = robot.get_manipulator_info("cell", "flange", "part")
    tcp = TCPLimits(frame, speed_m_s=0.1)
    limits = {name: JointRateLimits("m", 1, 4) for name in ("slide", "wrist")}
    path = [
        TrajectoryPoint(["wrist", "slide"], np.array([x, x]), time=float(x))
        for x in np.linspace(0, 0.5, 11)
    ]
    robot.check_timing(path, limits, tcp=tcp)
    with pytest.raises(InvalidTimingError, match="0.*1.*time"):
        robot.check_timing([replace(p, time=0) for p in path], limits, tcp=tcp)
    with pytest.raises(TimingViolation, match="m/s"):
        robot.check_timing(
            [replace(p, time=i / 40) for i, p in enumerate(path)],
            limits,
            tcp=tcp,
        )
    path[-1] = replace(path[-1], positions=np.array([0, 0.5]))
    with pytest.raises(TimingViolation, match="flange.*part.*m/s"):
        robot.check_timing([path[0], path[-1]], limits, tcp=tcp)
    # Reversing the part gives opposite velocity vectors of equal magnitude.
    reversal = [path[0], path[-1], replace(path[0], time=1)]
    with pytest.raises(UnsupportedTimingError):
        robot.check_timing(reversal[:2], limits, tcp=TCPLimits(frame, acceleration_m_s2=3))
    with pytest.raises(TimingViolation, match="flange.*part.*4.*3 m/s²"):
        robot.check_timing(reversal, limits, tcp=TCPLimits(frame, acceleration_m_s2=3))


def test_each_repaired_pipe_lead_including_dwell_and_rim() -> None:
    from tesseract_robotics.examples import pipe_cut_example as pipe

    robot = Robot.build(pipe.build_cell())
    path, cuts = pipe.plan(robot.env)
    limits = {
        name: JointRateLimits("rad", cap["velocity"], cap["acceleration"])
        for name, cap in robot.get_joint_limits("cut").items()
    }
    assert len(cuts) == 5
    for cut in cuts:
        span = slice(cut.pierce, cut.rim + 2)
        points = [
            TrajectoryPoint(list(path.joint_names), np.asarray(q), time=float(t))
            for q, t in zip(path.positions[span], path.times_s[span], strict=True)
        ]
        robot.check_timing(points, limits)
