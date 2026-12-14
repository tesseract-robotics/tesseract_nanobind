"""diff_drive_mobile_manipulator_example: the base drives within its limits; without the rules it slides."""

from __future__ import annotations

import importlib

import numpy as np
import pytest

example = importlib.import_module(
    "tesseract_robotics.examples.diff_drive_mobile_manipulator_example"
)

pytestmark = pytest.mark.planning

# The holonomic plan's slip is the contrast: two orders of magnitude above the tolerance.
HOLONOMIC_MIN_SLIP_SPEED = 100 * example.SLIP_SPEED_TOL
# The start is a JointPosConstraint, which the SQP holds to its constraint tolerance
# (opt_params.cnt_tolerance, 1e-4), not exactly; a plan lands a few 1e-6 off.
START_TOL = 1e-4


@pytest.fixture(scope="module")
def driven():
    return example.run()


@pytest.fixture(scope="module")
def holonomic():
    return example.run(holonomic=True)


def _within_limits(metrics):
    slack = 1.0 + example.LIMIT_TOL
    assert metrics.slip_speed <= example.SLIP_SPEED_TOL
    assert metrics.wheel_speed <= example.MAX_WHEEL_SPEED * slack
    assert metrics.accel <= example.MAX_ACCEL * slack
    assert metrics.yaw_accel <= example.MAX_YAW_ACCEL * slack


def test_the_plan_drives_like_a_differential_drive(driven):
    assert driven["success"]
    _within_limits(driven["metrics"])


def test_the_plan_reaches_the_tool_goal_without_contact(driven):
    assert driven["tool_error_m"] <= example.TOOL_POSITION_TOL
    assert driven["contacts"] == 0


def test_the_plan_starts_where_the_seed_does_at_rest(driven):
    positions = driven["positions"]
    np.testing.assert_allclose(positions[0], driven["seed"][0], atol=START_TOL)
    # From rest: the first step is no longer than one step at the acceleration limit allows.
    first_step = np.linalg.norm(positions[1, :2] - positions[0, :2])
    assert first_step <= example.MAX_ACCEL * driven["dt"] ** 2 * (1.0 + example.LIMIT_TOL)


def test_the_waypoints_are_one_time_step_apart(driven):
    times = driven["times_s"]
    assert len(times) == example.N_WAYPOINTS
    np.testing.assert_allclose(np.diff(times), driven["dt"])


def test_the_base_ends_facing_the_table(driven):
    # The goal is the tool's alone; the base's heading is the optimizer's, near the approach.
    yaw = driven["positions"][-1, 2]
    assert abs(yaw - example.APPROACH_POSE[2]) < np.radians(30)


def test_the_flat_seed_barely_slips(driven):
    # The seed's heading is the flat curve's tangent: between waypoints it slips only by the
    # chord's departure from the curve, far less than a straight line in joint space.
    flat = example.DriveMetrics.measure(driven["seed"], driven["dt"])
    line = np.linspace(driven["seed"][0], driven["seed"][-1], len(driven["seed"]))
    straight = example.DriveMetrics.measure(line, driven["dt"])
    assert flat.slip_speed < 0.1 * straight.slip_speed


def test_without_the_rules_the_base_slides(holonomic):
    assert holonomic["success"]
    assert holonomic["contacts"] == 0
    assert holonomic["tool_error_m"] <= example.TOOL_POSITION_TOL
    assert holonomic["metrics"].slip_speed > HOLONOMIC_MIN_SLIP_SPEED
    assert not holonomic["metrics"].within_limits()


def test_the_robot_is_ten_joints_from_world_to_tool():
    from tesseract_robotics import get_tesseract_resource_path
    from tesseract_robotics.common import GeneralResourceLocator

    robot = example.build_robot(GeneralResourceLocator(paths=[get_tesseract_resource_path()]))
    group = robot.env.getJointGroup(example.GROUP)
    names = [joint.name() for joint in group.getJointIds()]
    assert names[:3] == ["base_x", "base_y", "base_theta"]
    assert names[3:] == [f"joint_a{i}" for i in range(1, 8)]
    # The tucked arm clears the chassis: the start is collision-free at zero margin.
    assert example.count_contacts(robot, example.flat_seed()[:2]) == 0
