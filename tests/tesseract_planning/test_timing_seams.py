"""A shared segment boundary is one instant for timing and two original samples."""

from dataclasses import replace

import numpy as np
import pytest

from tesseract_robotics.command_language import (
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionType,
    StateWaypoint,
    StateWaypointPoly,
)
from tesseract_robotics.planning import (
    JointRateLimits,
    TaskComposer,
    TCPLimits,
    TimingViolation,
    TrajectoryPoint,
)
from tesseract_robotics.planning.errors import UnsupportedTrajectoryWaypointError
from tesseract_robotics.planning.timing import InvalidTimingError

from .test_check_timing_tcp import cell


def test_restarted_segment_clock_preserves_moving_wrist() -> None:
    program = CompositeInstruction("DEFAULT")
    for endpoints in ((0.0, 0.5), (0.5, 1.0)):
        segment = CompositeInstruction("DEFAULT")
        for local_s, angle_rad in enumerate(endpoints):
            state = StateWaypoint(["wrist"], [angle_rad])
            state.setVelocity([0.5])
            state.setTime(local_s)
            segment.push_back(MoveInstruction(StateWaypointPoly(state), MoveInstructionType.LINEAR))
        program.push_back(segment)
    points = TaskComposer.from_config(num_threads=1)._extract_trajectory(program)
    robot = cell()
    frame = robot.get_manipulator_info("cell", "flange", "part")
    robot.check_timing(
        points,
        {"wrist": JointRateLimits("rad", 0.5, 1)},
        tcp=TCPLimits(frame, angular_speed_rad_s=0.5),
    )
    assert [p.time for p in points] == [0, 1, 1, 2]
    np.testing.assert_array_equal([p.positions for p in points], [[0], [0.5], [0.5], [1]])
    np.testing.assert_array_equal([p.velocities for p in points], [[0.5]] * 4)
    assert all(p.accelerations is None for p in points)


@pytest.mark.parametrize("child_start_s", [0.0, 0.004], ids=["restart", "elapsed"])
def test_parent_clock_limits_final_wrist_step(child_start_s: float) -> None:
    robot = cell()
    composer = TaskComposer.from_config(num_threads=1)
    limits = {"wrist": JointRateLimits("rad", velocity=0.5, acceleration=500)}

    def move(time_s: float, angle_rad: float = 0.0) -> MoveInstruction:
        state = StateWaypoint(["wrist"], [angle_rad], [0.0], [0.0], time_s)
        return MoveInstruction(StateWaypointPoly(state), MoveInstructionType.LINEAR)

    def samples(last_rad: float) -> list[TrajectoryPoint]:
        parent = CompositeInstruction("DEFAULT")
        parent.push_back(move(0.0))
        parent.push_back(move(0.004))
        child = CompositeInstruction("DEFAULT")
        child.push_back(move(child_start_s))
        child.push_back(move(child_start_s + 0.004))
        parent.push_back(child)
        parent.push_back(move(0.012, last_rad))
        return composer._extract_trajectory(parent)

    # The parent resumes at 12 ms. The final step gets one 4 ms cycle.
    robot.check_timing(samples(0.001), limits)
    fast = samples(0.003)
    with pytest.raises(TimingViolation, match=r"3\.\.4 wrist speed bound"):
        robot.check_timing(fast, limits)
    assert [point.time for point in fast] == [0.0, 0.004, 0.004, 0.008, 0.012]


def test_inherited_clock_checks_local_time_before_adding_offset() -> None:
    def move(time_s: float) -> MoveInstruction:
        point = StateWaypoint(["wrist"], [0.0], [0.0], [0.0], time_s)
        return MoveInstruction(StateWaypointPoly(point), MoveInstructionType.LINEAR)

    def program(last_s: float) -> CompositeInstruction:
        parent = CompositeInstruction()
        parent.push_back(move(2.0))
        child = CompositeInstruction()
        child.push_back(move(0.0))
        child.push_back(move(1.0))
        inner = CompositeInstruction()
        inner.push_back(move(last_s))
        child.push_back(inner)
        parent.push_back(child)
        return parent

    composer = TaskComposer.from_config(num_threads=1)
    previous = np.nextafter(1.0, 0.0)
    assert 2.0 + previous == 3.0
    with pytest.raises(UnsupportedTrajectoryWaypointError, match="time decreases"):
        composer._extract_trajectory(program(previous))
    assert [p.time for p in composer._extract_trajectory(program(1.0))] == [2.0, 2.0, 3.0, 3.0]


def test_align_positions_and_both_derivatives_before_comparing() -> None:
    # Wrist rotates at 0.5 rad/s. Slide starts at rest with acceleration 0.25 m/s².
    points = [
        TrajectoryPoint(
            ["wrist", "slide"],
            np.array([0.5 * t, 0.125 * t**2]),
            np.array([0.5, 0.25 * t]),
            np.array([0, 0.25]),
            time=t,
        )
        for t in (0, 1, 2)
    ]
    seam = TrajectoryPoint(
        ["slide", "wrist"], np.array([0.125, 0.5]), np.array([0.25, 0.5]), np.array([0.25, 0]), 1
    )
    limits = {"wrist": JointRateLimits("rad", 1, 1), "slide": JointRateLimits("m", 1, 1)}
    cell().check_timing([*points[:2], seam, points[1], points[2]], limits)
    assert seam.joint_names == ["slide", "wrist"]
    np.testing.assert_array_equal(seam.positions, [0.125, 0.5])
    np.testing.assert_array_equal(seam.velocities, [0.25, 0.5])
    np.testing.assert_array_equal(seam.accelerations, [0.25, 0])


@pytest.mark.parametrize("field", ["positions", "velocities", "accelerations"])
def test_same_time_forbids_any_difference(field: str) -> None:
    # Even one representable step is a discrepancy over zero elapsed time.
    seam = TrajectoryPoint(["wrist"], np.array([0.5]), np.array([0.5]), np.array([0.0]), 1)
    other = replace(seam)
    setattr(other, field, np.nextafter(getattr(seam, field), np.inf))
    with pytest.raises(InvalidTimingError, match=rf"1\.\.2.*wrist.*{field}"):
        cell().check_timing(
            [replace(seam, time=0, positions=np.zeros(1)), seam, other],
            {"wrist": JointRateLimits("rad", 1, 1)},
        )


@pytest.mark.parametrize("field", ["velocities", "accelerations"])
@pytest.mark.parametrize("missing", [1, 2])
def test_omitted_derivative_differs_from_zero(field: str, missing: int) -> None:
    points = [
        TrajectoryPoint(["wrist"], np.array([0.5 * t]), np.zeros(1), np.zeros(1), t)
        for t in (0, 1, 1, 2)
    ]
    setattr(points[missing], field, None)
    with pytest.raises(InvalidTimingError, match=rf"1\.\.2.*{field}"):
        cell().check_timing(points, {"wrist": JointRateLimits("rad", 2, 4)})


@pytest.mark.parametrize("tcp_limited", [False, True], ids=["joint", "tcp"])
def test_bounds_span_the_seam_and_keep_original_indices(tcp_limited: bool) -> None:
    robot = cell()
    frame = robot.get_manipulator_info("cell", "flange", "part")
    label = "TCP flange in part" if tcp_limited else "slide"

    def check(distances_m: list[float], speed_m_s: float, acceleration_m_s2: float) -> None:
        rows = [
            TrajectoryPoint(["slide"], np.array([x]), time=t)
            for x, t in zip(distances_m, (0, 1, 1, 2), strict=True)
        ]
        limits = (
            JointRateLimits("m", 2, 2)
            if tcp_limited
            else JointRateLimits("m", speed_m_s, acceleration_m_s2)
        )
        tcp = TCPLimits(frame, speed_m_s=speed_m_s, acceleration_m_s2=acceleration_m_s2)
        robot.check_timing(rows, {"slide": limits}, tcp=tcp if tcp_limited else None)

    # Mean speeds +0.5 and -0.5 m/s, one second between interval midpoints.
    check([0, 0.5, 0.5, 0], 1, 1)
    with pytest.raises(TimingViolation, match=rf"0\.\.3 {label} .*acceleration"):
        check([0, 0.5, 0.5, 0], 1, 0.75)
    with pytest.raises(TimingViolation, match=rf"0\.\.1 {label} .*speed"):
        check([0, 0.75, 0.75, 1], 0.5, 2)
    with pytest.raises(TimingViolation, match=rf"2\.\.3 {label} .*speed"):
        check([0, 0.25, 0.25, 1], 0.5, 2)


def test_last_sample_keeps_its_number_after_a_repeated_instant() -> None:
    robot = cell()
    frame = robot.get_manipulator_info("cell", "flange", "part")
    rows = [TrajectoryPoint(["wrist"], np.array([0.5 * t]), time=t) for t in (0, 1, 1, 2)]
    rows[-1].velocities = np.array([1.5])
    with pytest.raises(TimingViolation, match=r"3\.\.3 wrist sample speed"):
        robot.check_timing(rows, {"wrist": JointRateLimits("rad", 1, 4)})
    with pytest.raises(TimingViolation, match=r"3\.\.3 TCP flange in part sample angular speed"):
        robot.check_timing(
            rows,
            {"wrist": JointRateLimits("rad", 2, 4)},
            tcp=TCPLimits(frame, angular_speed_rad_s=1),
        )


def test_seam_cannot_hide_a_dwell_or_a_reversed_clock() -> None:
    robot = cell()
    limits = {"wrist": JointRateLimits("rad", 1, 2)}
    seam = TrajectoryPoint(["wrist"], np.array([0.5]), np.array([0.5]), time=1)
    with pytest.raises(InvalidTimingError, match="distinct times"):
        robot.check_timing([seam] * 3, limits)
    with pytest.raises(InvalidTimingError, match=r"1\.\.2.*time"):
        robot.check_timing([seam, seam, replace(seam, time=0)], limits)
    with pytest.raises(TimingViolation, match="wrist dwell"):
        robot.check_timing([seam, seam, replace(seam, time=2)], limits)
