"""Recheck a planned chuck rotation when a new stop enters the cell (#583)."""

from dataclasses import replace

import numpy as np
import pytest

from tesseract_robotics.examples.pipe_cut_example import CHUCK_SPEED, build_cell
from tesseract_robotics.examples.pipe_cut_geometry import FOCAL_LENGTH, HALF_LENGTH, TUBE_RADIUS
from tesseract_robotics.planning import (
    GoalConfigurationError,
    JointRateLimits,
    JointTarget,
    MotionProgram,
    Pose,
    Robot,
    TaskComposer,
    TCPLimits,
    TimingViolation,
    create_obstacle,
    sphere,
)
from tesseract_robotics.planning.collision import Metres
from tesseract_robotics.planning.path_contacts import PathContactReport, Radians

# The pipe guide budgets one micrometre for the focus after forward kinematics.
FOCUS_ATOL_M = Metres(1e-6)


@pytest.mark.planning
def test_planned_rotation_past_a_stop() -> None:
    robot = Robot.build(build_cell())
    pin = Pose.from_xyz(0, HALF_LENGTH, TUBE_RADIUS)
    radius = Metres(0.0015)
    create_obstacle(robot, "pin", sphere(radius), pin, parent_link="pipe")
    stop_pose = Pose(robot.env.getState().link_transforms["pin"])

    # Supply the full joint seed for this group without an IK plugin. The chuck
    # passes zero halfway between targets 5 and 6 while the arm stays parked.
    angles_rad = np.linspace(Radians(-0.55), Radians(0.45), 11)
    robot.set_joints({"chuck": float(angles_rad[0])})
    before = robot.get_state().as_dict()
    names = robot.get_joint_names("cut")
    offset = Pose.from_xyz(0, 0, FOCAL_LENGTH)
    program = MotionProgram("cut", "tool0", "pipe", tcp_offset=offset).set_joint_names(names)
    for angle in angles_rad:
        joints = {**before, "chuck": angle}
        program.move_to(JointTarget([joints[name] for name in names]))
    result = TaskComposer.from_config(num_threads=1).plan(robot, program)
    assert result, result.message
    robot.check_goals(program, result)

    # The focus is stationary in the cell. In the pipe it moves on a circle
    # with the opposite rotation about Y, including the tool's focal length.
    path = robot.tcp_path(program, result.trajectory)
    xyz = np.stack([point.pose.translation for point in path.points])
    expected = TUBE_RADIUS * np.column_stack(
        (-np.sin(angles_rad), np.zeros_like(angles_rad), np.cos(angles_rad))
    )
    np.testing.assert_allclose(xyz, expected, rtol=0, atol=FOCUS_ATOL_M)

    limits = {
        name: JointRateLimits("rad", cap["velocity"], cap["acceleration"])
        for name, cap in robot.get_joint_limits("cut").items()
    }
    frame = robot.get_manipulator_info("cut", "tool0", "pipe", tcp_offset=offset)
    speed_m_s = TUBE_RADIUS * CHUCK_SPEED
    tcp = TCPLimits(frame, speed_m_s=speed_m_s, angular_speed_rad_s=CHUCK_SPEED)
    robot.check_timing(result.trajectory, limits, tcp=tcp)
    with pytest.raises(TimingViolation, match="tool0.*pipe.*m/s"):
        robot.check_timing(result.trajectory, limits, tcp=replace(tcp, speed_m_s=speed_m_s / 2))

    def inspect() -> PathContactReport:
        rows = robot.contacts_each(result.to_numpy(), joint_names=result[0].joint_names)
        assert rows == ((),) * len(result)
        return robot.contacts_along(
            result.trajectory,
            max_revolute_step=Radians(0.01),
            max_prismatic_step=Metres(0.005),
            margin=Metres(0),
        )

    assert not inspect().contacts
    # At ±0.05 rad the centres are 5 mm apart, more than the 3 mm combined
    # radii. At zero they coincide. Only a connected check sees the stop.
    create_obstacle(robot, "stop", sphere(radius), stop_pose)
    with pytest.raises(GoalConfigurationError, match="scene has changed"):
        robot.check_goals(program, result)
    hits = inspect().contacts
    assert {(hit.segment, hit.contact.link_a, hit.contact.link_b) for hit in hits} == {
        (5, "pin", "stop")
    }
    assert any(hit.begin <= 0.5 <= hit.end and hit.contact.distance < 0 for hit in hits)
    assert robot.get_state().as_dict() == before
