"""Joint input validation and scene preservation through the public Robot API."""

from __future__ import annotations

from collections.abc import Callable
from types import MappingProxyType

import numpy as np
import pytest

from tesseract_robotics.common import JointId
from tesseract_robotics.planning import Robot
from tesseract_robotics.planning.errors import (
    AmbiguousJointNamesError,
    DuplicateJointError,
    JointCountMismatchError,
    JointNamesRequiredError,
    JointNamesTypeError,
    JointNotFoundError,
    JointValueTypeError,
    NonFiniteJointValueError,
)
from tesseract_robotics.scene_graph import SceneState

from .test_robot_contacts import LOCATOR, active_plugin, build_robot, normalize_high, rows_match
from .test_robot_contacts import robot as robot


def assert_same_state(actual: SceneState, expected: SceneState) -> None:
    assert actual.joints == expected.joints
    assert actual.link_transforms.keys() == expected.link_transforms.keys()
    for link, transform in expected.link_transforms.items():
        np.testing.assert_array_equal(actual.link_transforms[link].matrix, transform.matrix)


@pytest.mark.parametrize("operation", ["set_joints", "contacts"])
@pytest.mark.parametrize(
    ("values", "names", "error"),
    [
        pytest.param({"joint_1": 0.25}, ["joint_2"], AmbiguousJointNamesError, id="ambiguous"),
        pytest.param([0.25], None, JointNamesRequiredError, id="missing-names"),
        pytest.param(None, ["joint_1"], JointCountMismatchError, id="missing-values"),
        pytest.param([0.25], ["joint_1", "joint_2"], JointCountMismatchError, id="length"),
        pytest.param([[0.25, 0.75]], ["joint_1", "joint_2"], JointCountMismatchError, id="shape"),
        pytest.param([0.25], "joint_1", JointNamesTypeError, id="names-string"),
        pytest.param([0.25, 0.75], {"joint_1", "joint_2"}, JointNamesTypeError, id="unordered"),
        pytest.param({1: 0.25}, None, JointNamesTypeError, id="key-type"),
        pytest.param([0.25, 0.75], ["joint_1", "joint_1"], DuplicateJointError, id="duplicate"),
        pytest.param(
            [0.25, 0.75], ["joint_1", JointId("joint_1")], DuplicateJointError, id="duplicate-id"
        ),
        pytest.param([0.25, 0.75], ["joint_1", "absent"], JointNotFoundError, id="unknown"),
        pytest.param(
            {"joint_1": 0.25, "joint_2": float("nan")}, None, NonFiniteJointValueError, id="nan"
        ),
        pytest.param(
            [0.25, float("inf")], ["joint_1", "joint_2"], NonFiniteJointValueError, id="infinite"
        ),
        pytest.param([True, 0.75], ["joint_1", "joint_2"], JointValueTypeError, id="mixed-bool"),
        pytest.param(
            np.ma.array([0.25, 0.75], mask=[False, True]),
            ["joint_1", "joint_2"],
            JointValueTypeError,
            id="masked-vector",
        ),
        pytest.param(
            {"joint_1": 0.25, "joint_2": np.ma.array(0.75, mask=True)},
            None,
            JointValueTypeError,
            id="masked-mapping",
        ),
        pytest.param(
            [0.25, np.array(True)], ["joint_1", "joint_2"], JointValueTypeError, id="mixed-0d-bool"
        ),
        pytest.param(
            {"joint_1": 0.25, "joint_2": np.bool_(False)},
            None,
            JointValueTypeError,
            id="mixed-numpy-bool",
        ),
        pytest.param([0.25, "0.75"], ["joint_1", "joint_2"], JointValueTypeError, id="string"),
    ],
)
def test_rejected_joint_inputs_preserve_scene(
    robot: Robot, operation: str, values: object, names: object, error: type[Exception]
) -> None:
    before = robot.env.getState()
    contacts = robot.contacts()
    assert contacts

    call: Callable[..., object] = getattr(robot, operation)
    with pytest.raises(error):
        if names is None:
            call(values)
        else:
            call(values, joint_names=names)

    assert_same_state(robot.env.getState(), before)
    # Coal can vary its last digits on an unchanged scene. Apply the same
    # per-manager comparison as the scalar differential tests.
    assert rows_match(
        normalize_high(robot.contacts()), normalize_high(contacts), active_plugin(robot.env)
    )


def test_partial_track_and_arm_updates_follow_names() -> None:
    robot = Robot.from_tesseract_support("abb_irb2400_on_positioner", LOCATOR)
    track, arm, omitted = "positioner_joint_1", "joint_1", "joint_2"
    robot.set_joints({omitted: -0.125})
    by_array = Robot(robot.env.clone())
    track_m, arm_rad = 0.5, 0.25
    expected = robot.env.getState([track, arm], np.array([track_m, arm_rad]))

    robot.set_joints(MappingProxyType({track: track_m, arm: arm_rad}))
    by_array.set_joints(np.array([arm_rad, track_m]), joint_names=(arm, track))

    assert expected.joints[track] == track_m
    assert expected.joints[arm] == arm_rad
    assert expected.joints[omitted] == -0.125
    assert_same_state(robot.env.getState(), expected)
    assert_same_state(by_array.env.getState(), expected)


def test_empty_updates_and_already_numeric_arrays() -> None:
    robot = build_robot()
    before = robot.env.getState()
    robot.set_joints({})
    robot.set_joints([], joint_names=[])
    assert_same_state(robot.env.getState(), before)

    values = np.array([True, 0.75], dtype=np.float64)
    names = [JointId("joint_1"), JointId("joint_2")]
    expected = robot.contacts(values, names)
    robot.set_joints(values, names)
    assert robot.get_state([name.name() for name in names]).joint_positions.tolist() == [1.0, 0.75]
    assert robot.contacts() == expected
