"""Use one timed trajectory for TCP sampling, rate checks and contact queries."""

from dataclasses import replace
from typing import assert_type

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import (
    JointRateLimits,
    MotionProgram,
    Pose,
    Robot,
    TCPLimits,
    TCPPath,
    TimingViolation,
    TrajectoryPoint,
    create_obstacle,
    sphere,
)
from tesseract_robotics.planning.collision import Metres
from tesseract_robotics.planning.path_contacts import Radians
from tesseract_robotics.planning.timing import Seconds

# Round-off across six arm joints, the base transform and one metre-scale offset.
FK_ATOL = 128 * np.finfo(np.float64).eps


def test_joint_order_and_offsets_across_motion_queries() -> None:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    names = robot.get_joint_names("manipulator")
    # Clear endpoints with a stop at the halfway flange pose.
    middle = robot.fk("manipulator", np.zeros(len(names)), "tool0")
    create_obstacle(robot, "stop", sphere(0.03), middle)
    before = robot.get_state().as_dict()
    offset = Pose.from_xyz(0, 0, 0.1)
    program = MotionProgram("manipulator", "tool0", "base_link", tcp_offset=offset)
    points = [
        TrajectoryPoint(names, np.array([-0.25, 0, 0, 0, 0, 0]), time=0),
        TrajectoryPoint(names[::-1], np.array([0, 0, 0, 0, 0, 0.25]), time=2),
    ]
    path: TCPPath = robot.tcp_path(program, points)
    assert_type(path.points[0].time, Seconds | None)
    for point, sample in zip(points, path.points, strict=True):
        world = robot.env.getState(point.as_dict()).link_transforms
        expected = world["base_link"].inverse() * world["tool0"] * offset
        np.testing.assert_allclose(sample.pose.matrix, expected.matrix, rtol=0, atol=FK_ATOL)
        assert point.time == sample.time

    frame = robot.get_manipulator_info(
        program.group_name, program.tcp_frame, program.working_frame, tcp_offset=program.tcp_offset
    )
    limits = {name: JointRateLimits("rad", 1, 3) for name in names}
    # The only moving axis turns by 0.5 rad in 2 s.
    cap = TCPLimits(frame, angular_speed_rad_s=0.25)
    robot.check_timing(points, limits, tcp=cap)
    with pytest.raises(TimingViolation, match="tool0.*base_link.*rad/s"):
        robot.check_timing(points, limits, tcp=replace(cap, angular_speed_rad_s=0.2))

    # Chord speeds are r sin(0.25) m/s for flange and tip radii 0.94 and 1.04 m.
    # The same cap must distinguish the two without changing the robot state.
    flange = robot.get_manipulator_info("manipulator", "tool0", "base_link")
    linear = TCPLimits(flange, speed_m_s=0.245)
    robot.check_timing(points, limits, tcp=linear)
    with pytest.raises(TimingViolation, match="tool0.*base_link.*m/s"):
        robot.check_timing(points, limits, tcp=replace(linear, frame=frame))

    states = [p.as_dict() for p in points]
    rows = [[state[name] for name in names] for state in states]
    assert robot.contacts_each(rows, joint_names=names) == ((), ())
    report = robot.contacts_along(
        points,
        max_revolute_step=Radians(0.01),
        max_prismatic_step=Metres(0.005),
        margin=Metres(0),
    )
    assert any("stop" in (hit.contact.link_a, hit.contact.link_b) for hit in report.contacts)
    assert robot.get_state().as_dict() == before
