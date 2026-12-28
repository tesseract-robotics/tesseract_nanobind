"""RobotState snapshots keep their joint order and own their samples."""

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import Robot, RobotState
from tesseract_robotics.planning.errors import (
    DuplicateJointError,
    JointCountMismatchError,
    JointValueTypeError,
)


def test_joint_lookup_and_mapping_must_have_one_value_per_name() -> None:
    with pytest.raises(DuplicateJointError, match="joint_1"):
        RobotState(["joint_1", "joint_1"], np.array([0.25, -0.5]))


def test_empty_state_has_no_implied_samples() -> None:
    state = RobotState([], np.empty(0))
    assert state.as_dict() == {}
    assert state.joint_velocities is None
    assert state.joint_accelerations is None


def test_copy_cannot_turn_a_missing_measurement_into_a_position() -> None:
    missing = np.ma.array([0.25, -0.5], mask=[False, True])
    with pytest.raises(JointValueTypeError, match="masked"):
        RobotState(["joint_1", "joint_2"], missing)


def test_snapshot_retains_nonfinite_readings_for_diagnosis() -> None:
    sample = np.array([np.nan, np.inf, -np.inf])
    state = RobotState(["joint_1"], sample[:1], sample[1:2], sample[2:])
    sample.fill(0.0)
    assert np.isnan(state["joint_1"])
    assert state.joint_velocities is not None and np.isposinf(state.joint_velocities[0])
    assert state.joint_accelerations is not None and np.isneginf(state.joint_accelerations[0])


@pytest.mark.parametrize("shape", [(1,), (2, 1)])
def test_optional_samples_require_one_value_per_joint(shape: tuple[int, ...]) -> None:
    names = ["joint_1", "joint_2"]
    with pytest.raises(JointCountMismatchError, match="joint_velocities"):
        RobotState(names, np.zeros(2), joint_velocities=np.zeros(shape))
    with pytest.raises(JointCountMismatchError, match="joint_accelerations"):
        RobotState(names, np.zeros(2), joint_accelerations=np.zeros(shape))


def test_get_state_keeps_requested_joint_order() -> None:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    positions_rad = {"joint_1": 0.25, "joint_2": -0.5}
    robot.set_joints(positions_rad)
    names = ["joint_2", "joint_1"]

    state = robot.get_state(names)
    other = robot.get_state(names)
    assert names == ["joint_2", "joint_1"]
    names.reverse()
    robot.set_joints({"joint_2": 0.125})

    assert state.as_dict() == positions_rad
    assert state.joint_names == ["joint_2", "joint_1"]
    assert state["joint_2"] == positions_rad["joint_2"]

    state.joint_positions[0] = 0.0
    assert state["joint_2"] == 0.0
    assert state.as_dict() == {"joint_2": 0.0, "joint_1": 0.25}
    assert other.as_dict() == positions_rad
    assert robot.get_state(names)["joint_2"] == 0.125


def test_snapshots_own_reused_buffers() -> None:
    names = ["joint_1", "joint_2"]
    # Each row holds one joint's position (rad), velocity (rad/s) and acceleration (rad/s²).
    sample = np.array([[0.25, 1.0, 3.0], [-0.5, -2.0, -4.0]])
    original = sample.copy()
    positions, velocities, accelerations = sample.T
    first = RobotState(names, positions, velocities, accelerations)
    sample *= -1
    sample.flags.writeable = False
    positions, velocities, accelerations = sample.T
    second = RobotState(names, positions, velocities, accelerations)
    assert first.as_dict() == {"joint_1": 0.25, "joint_2": -0.5}

    for earlier, later, source in (
        (first.joint_positions, second.joint_positions, positions),
        (first.joint_velocities, second.joint_velocities, velocities),
        (first.joint_accelerations, second.joint_accelerations, accelerations),
    ):
        assert earlier is not None and later is not None
        np.testing.assert_array_equal(earlier, -source, strict=True)
        assert not np.shares_memory(earlier, source)
        earlier.fill(0.0)
        np.testing.assert_array_equal(later, source, strict=True)
        assert not source.flags.writeable
        assert not np.shares_memory(later, source)
        later.fill(0.0)

    np.testing.assert_array_equal(sample, -original, strict=True)


def test_velocity_and_acceleration_own_independent_copies() -> None:
    shared = np.array([1.0, -2.0])
    state = RobotState(["joint_1", "joint_2"], np.zeros(2, dtype=np.float32), shared, shared)
    assert state.joint_positions.dtype == np.float64
    assert state.joint_velocities is not None
    assert state.joint_accelerations is not None

    state.joint_velocities[0] = 0.0
    state.joint_accelerations[1] = 0.0

    np.testing.assert_array_equal(state.joint_velocities, [0.0, -2.0])
    np.testing.assert_array_equal(state.joint_accelerations, [1.0, 0.0])
    np.testing.assert_array_equal(shared, [1.0, -2.0])
