"""diff_drive_mobile_manipulator_example: the base drives within its limits, also retimed."""

from __future__ import annotations

import importlib

import numpy as np
import pytest

example = importlib.import_module(
    "tesseract_robotics.examples.diff_drive_mobile_manipulator_example"
)

pytestmark = pytest.mark.planning

# The start is a JointPosConstraint, which the SQP holds to its constraint tolerance
# (opt_params.cnt_tolerance, 1e-4), not exactly; a plan lands a few 1e-6 off.
START_TOL = 1e-4


@pytest.fixture(scope="module")
def driven():
    return example.run()


def _within_limits(metrics):
    slack = 1.0 + example.LIMIT_TOL
    assert metrics.slip_speed <= example.SLIP_SPEED_TOL
    assert metrics.wheel_speed <= example.MAX_WHEEL_SPEED * slack
    assert metrics.accel <= example.MAX_ACCEL * slack
    assert metrics.yaw_accel <= example.MAX_YAW_ACCEL * slack


def test_the_plan_drives_like_a_differential_drive(driven):
    assert driven["success"]
    _within_limits(driven["fixed_metrics"])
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


def test_trajopt_plans_the_waypoints_one_time_step_apart(driven):
    times = driven["fixed_times_s"]
    assert len(times) == example.N_WAYPOINTS
    np.testing.assert_allclose(np.diff(times), driven["dt"])


def test_toppra_retimes_every_waypoint_in_order(driven):
    times = driven["times_s"]
    assert len(times) == example.N_WAYPOINTS
    assert times[0] == 0.0
    assert np.all(np.diff(times) > 0.0)
    assert driven["duration_s"] == times[-1]


def test_toppra_shortens_the_plan_within_its_limits(driven):
    report = driven["retime_report"]
    assert report.success
    assert report.worst_limit_ratio <= 1.0 + example.LIMIT_TOL
    assert driven["duration_s"] < driven["fixed_duration_s"]


def test_measure_with_uniform_times_matches_one_time_step(driven):
    # Per-step durations generalize the fixed step: one dt everywhere gives the rules' values.
    positions, dt = driven["positions"], driven["dt"]
    dx, dy = np.diff(positions[:, 0]), np.diff(positions[:, 1])
    mid = 0.5 * (positions[:-1, 2] + positions[1:, 2])
    forward = np.concatenate([[0.0], dx * np.cos(mid) + dy * np.sin(mid), [0.0]])
    metrics = example.DriveMetrics.measure(positions, dt * np.arange(len(positions)))
    assert metrics.accel == pytest.approx(np.abs(np.diff(forward)).max() / dt**2)


def test_the_base_ends_facing_the_table(driven):
    # The goal is the tool's alone; the base's heading is the optimizer's, near the approach.
    yaw = driven["positions"][-1, 2]
    assert abs(yaw - example.APPROACH_POSE[2]) < np.radians(30)


def test_the_seed_runs_from_the_start_to_the_approach_pose(driven):
    # The curve is clamped to both headings, so the seed's ends are the poses OMPL planned between.
    seed = driven["seed"]
    np.testing.assert_allclose(seed[0], example.START_STATE, atol=1e-12)
    np.testing.assert_allclose(seed[-1, :3], example.APPROACH_POSE, atol=1e-9)


def _distance_along(xy):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])


def test_the_flat_seed_barely_slips(driven):
    # OMPL plans the base as three free joints, so its states slide the base sideways. The
    # seed's heading is the tangent of a curve through them: between waypoints it slips only by
    # the chord's departure from the curve, most where OMPL's path turns sharply. Measured over
    # 40 OMPL paths, the seed slipped at most 9% as fast as OMPL's states, 1.4% at the median.
    times = driven["fixed_times_s"]
    seed, path = driven["seed"], driven["base_path"]
    flat = example.DriveMetrics.measure(seed, times)
    # OMPL's states at the seed's waypoints: at the same fraction of the distance along.
    seed_along, path_along = _distance_along(seed[:, :2]), _distance_along(path[:, :2])
    at = seed_along / seed_along[-1] * path_along[-1]
    ompl = np.column_stack([np.interp(at, path_along, path[:, i]) for i in range(3)])
    assert flat.slip_speed < 0.2 * example.DriveMetrics.measure(ompl, times).slip_speed


def test_the_robot_is_ten_joints_from_world_to_tool():
    from tesseract_robotics import get_tesseract_resource_path
    from tesseract_robotics.common import GeneralResourceLocator

    robot = example.build_robot(GeneralResourceLocator(paths=[get_tesseract_resource_path()]))
    group = robot.env.getJointGroup(example.GROUP)
    names = [joint.name() for joint in group.getJointIds()]
    assert names[:3] == ["base_x", "base_y", "base_theta"]
    assert names[3:] == [f"joint_a{i}" for i in range(1, 8)]
    # The tucked arm clears the chassis: the start is collision-free at zero margin.
    assert example.count_contacts(robot, np.array([example.START_STATE] * 2)) == 0
