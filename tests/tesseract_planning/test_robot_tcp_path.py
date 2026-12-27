"""Measure the offset tool independently with scene-state FK (#586)."""

from __future__ import annotations

import math

import numpy as np
import numpy.testing as npt
import pytest
from numpy.typing import NDArray

from tesseract_robotics.common import GeneralResourceLocator, Isometry3d, LinkId, ManipulatorInfo
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning import MotionProgram, Pose, Robot, TrajectoryPoint, errors
from tesseract_robotics.time_parameterization import TCPChainParseError

# Two parallel slides in a translated, rotated base. Only the tool has a wrist.
URDF = """<robot name="cell" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">
  <link name="world"/><link name="base"/><link name="part"/>
  <link name="carriage"/><link name="flange"/>
  <joint name="mount" type="fixed">
    <parent link="world"/><child link="base"/><origin xyz="0.8 -0.5 0.1" rpy="0 0 0.6"/>
  </joint>
  <joint name="feed" type="prismatic">
    <parent link="base"/><child link="carriage"/><axis xyz="1 0 0"/>
    <limit lower="-1" upper="1" velocity="1" effort="100"/>
  </joint>
  <joint name="wrist" type="revolute">
    <parent link="carriage"/><child link="flange"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" velocity="3" effort="10"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="base"/><child link="part"/><axis xyz="1 0 0"/>
    <limit lower="-1" upper="1" velocity="1" effort="100"/>
  </joint>
</robot>"""
SRDF = """<robot name="cell">
  <group name="arm"><chain base_link="base" tip_link="flange"/></group>
  <group name="cell"><joint name="feed"/><joint name="wrist"/><joint name="slide"/></group>
  <group_tcps group="arm"><tcp name="laser" xyz="0.2 0 0.1" rpy="0.3 0 0"/></group_tcps>
</robot>"""

# Round-off through the base, two branches and tool, all at unit scale.
FK_ATOL = 128 * np.finfo(np.float64).eps


@pytest.fixture
def robot() -> Robot:
    env = Environment()
    assert env.init(URDF, SRDF, GeneralResourceLocator())
    return Robot(env)


def _check_pose(actual: Pose, expected: Isometry3d) -> None:
    npt.assert_allclose(actual.translation, expected.translation, rtol=0, atol=FK_ATOL)
    npt.assert_allclose(actual.rotation, expected.rotation, rtol=0, atol=FK_ATOL)


@pytest.mark.parametrize("named", [True, False])
def test_one_arm_rotates_offset_in_non_root_base(robot: Robot, named: bool) -> None:
    offset = Pose.from_xyz_rpy(0.2, 0, 0.1, 0.3, 0, 0)
    program = MotionProgram("arm", "flange", "base", tcp_offset="laser" if named else offset)
    states = [
        TrajectoryPoint(["wrist", "feed"], np.array([math.pi / 2, 0.3]), time=0.0),
        TrajectoryPoint(["feed", "wrist"], np.array([-0.2, -0.5])),
        TrajectoryPoint(["wrist", "feed"], np.array([math.pi / 2, 0.3]), time=1.5),
    ]

    path = robot.tcp_path(program, states)

    assert path.group_name == "arm"
    assert path.working_frame == LinkId("base")
    assert path.tcp_frame == LinkId("flange")
    assert path.tcp_offset_name == ("laser" if named else None)
    _check_pose(path.tcp_offset, offset)
    assert [point.time for point in path.points] == [0.0, None, 1.5]
    for state, point in zip(states, path.points, strict=True):
        world = robot.env.getState(state.as_dict()).link_transforms
        _check_pose(point.pose, world["base"].inverse() * world["flange"] * offset)
    npt.assert_allclose(path.points[0].pose.translation, [0.3, 0.2, 0.1], rtol=0, atol=FK_ATOL)


def test_stationary_tool_and_matching_slide_motion(robot: Robot) -> None:
    program = MotionProgram("cell", "flange", "part")
    states = [
        TrajectoryPoint(["wrist", "slide", "feed"], np.array([0.5, 0.0, 0.1])),
        TrajectoryPoint(["slide", "feed", "wrist"], np.array([0.25, 0.1, 0.5])),
        TrajectoryPoint(["feed", "wrist", "slide"], np.array([0.35, 0.5, 0.5])),
    ]
    before = robot.env.getState().joints
    path = robot.tcp_path(program, states)
    assert robot.env.getState().joints == before
    assert path.working_frame == LinkId("part")
    _check_pose(path.tcp_offset, Isometry3d.Identity())
    for state, point in zip(states, path.points, strict=True):
        world = robot.env.getState(state.as_dict()).link_transforms
        _check_pose(point.pose, world["part"].inverse() * world["flange"])
    start, part_only, together = path.points
    npt.assert_allclose(
        part_only.pose.translation - start.pose.translation, [-0.25, 0, 0], rtol=0, atol=FK_ATOL
    )
    _check_pose(together.pose, part_only.pose)
    # The scene-root answer for the stationary flange must fail the same pose check.
    with pytest.raises(AssertionError):
        _check_pose(
            Pose(robot.env.getState(states[1].as_dict()).link_transforms["flange"]), part_only.pose
        )


def test_parked_axis_is_sampled_again_on_the_next_call(robot: Robot) -> None:
    program = MotionProgram("arm", "flange", "part", tcp_offset="laser")
    point = TrajectoryPoint(["feed", "wrist"], np.array([0.3, math.pi / 2]))
    for parked_m in (0.1, 0.4):
        robot.set_joints({"slide": parked_m})
        before = robot.env.getState().joints
        path = robot.tcp_path(program, [point])
        assert robot.env.getState().joints == before
        npt.assert_allclose(
            path.points[0].pose.translation, [0.3 - parked_m, 0.2, 0.1], rtol=0, atol=FK_ATOL
        )


def test_named_tool_is_resolved_once_for_the_whole_path(robot: Robot) -> None:
    requests: list[tuple[str, LinkId, LinkId]] = []

    def locate(info: ManipulatorInfo) -> Isometry3d:
        requests.append((info.manipulator, info.working_frame, info.tcp_frame))
        return Pose.from_xyz(0, 0, 0.12)

    robot.env.addFindTCPOffsetCallback(locate)
    program = MotionProgram("arm", "flange", "part", tcp_offset="probe")
    point = TrajectoryPoint(["feed", "wrist"], np.zeros(2))
    path = robot.tcp_path(program, [point, point])
    assert requests == [("arm", LinkId("part"), LinkId("flange"))]
    assert path.tcp_offset_name == "probe"
    _check_pose(path.tcp_offset, Pose.from_xyz(0, 0, 0.12))
    assert len(path.points) == 2
    for sample in path.points:
        _check_pose(sample.pose, path.tcp_offset)


def test_resolve_configuration_even_for_empty_input(robot: Robot) -> None:
    assert robot.tcp_path(MotionProgram("arm", "flange", "base"), []).points == ()
    with pytest.raises(errors.UnknownJointGroupError, match="missing"):
        robot.tcp_path(MotionProgram("missing", "flange", "base"), [])
    for tcp, work in (("missing", "base"), ("flange", "missing")):
        with pytest.raises(TCPChainParseError, match="missing"):
            robot.tcp_path(MotionProgram("arm", tcp, work), [])
    for name in ("missing", "flange"):
        with pytest.raises(errors.TCPOffsetError, match=name):
            robot.tcp_path(MotionProgram("arm", "flange", "part", tcp_offset=name), [])


@pytest.mark.parametrize(
    ("names", "positions", "error"),
    [
        (["feed", "feed"], [0.0, 0.0], errors.DuplicateJointError),
        (["feed"], [0.0], errors.JointCountMismatchError),
        (["feed", "slide"], [0.0, 0.0], errors.JointNotFoundError),
        (["feed", "wrist"], [0.0], errors.JointCountMismatchError),
        (["feed", "wrist"], [0.0, np.inf], errors.NonFiniteJointValueError),
    ],
)
def test_inconsistent_second_state(
    robot: Robot, names: list[str], positions: list[float], error: type[Exception]
) -> None:
    first = TrajectoryPoint(["wrist", "feed"], np.zeros(2))
    second = TrajectoryPoint(names, np.array(positions))
    with pytest.raises(error):
        robot.tcp_path(MotionProgram("arm", "flange", "part"), [first, second])


@pytest.mark.parametrize("time_s", [-1.0, np.nan, np.inf, pytest.param(10**400, id="overflow")])
def test_invalid_timestamp(robot: Robot, time_s: float) -> None:
    point = TrajectoryPoint(["wrist", "feed"], np.zeros(2), time=time_s)
    with pytest.raises(errors.InvalidTrajectoryPointError, match="time"):
        robot.tcp_path(MotionProgram("arm", "flange", "part"), [point])


@pytest.mark.parametrize(
    "values",
    [
        pytest.param([True, 0.2], id="promoted-flag"),
        pytest.param(np.ma.array([0.9, 0.2], mask=[True, False]), id="missing-coordinate"),
    ],
)
def test_missing_or_boolean_feed_is_not_an_actual_position(
    robot: Robot, values: NDArray[np.float64]
) -> None:
    point = TrajectoryPoint(["feed", "wrist"], values)
    with pytest.raises(errors.JointValueTypeError, match="index 0"):
        robot.tcp_path(MotionProgram("arm", "flange", "part"), [point])


def test_callback_cannot_supply_a_left_handed_tool(robot: Robot) -> None:
    def mirror(_: ManipulatorInfo) -> Isometry3d:
        return Isometry3d(np.diag([-1.0, 1.0, 1.0, 1.0]))

    robot.env.addFindTCPOffsetCallback(mirror)
    program = MotionProgram("arm", "flange", "part", tcp_offset="mirror")
    point = TrajectoryPoint(["feed", "wrist"], np.zeros(2))
    with pytest.raises(errors.TCPOffsetError, match="mirror"):
        robot.tcp_path(program, [point])


def test_nonfinite_offset_or_parked_axis(robot: Robot) -> None:
    point = TrajectoryPoint(["wrist", "feed"], np.zeros(2))
    offset = Pose().translate([np.nan, 0, 0])
    with pytest.raises(errors.TCPOffsetError):
        robot.tcp_path(MotionProgram("arm", "flange", "part", tcp_offset=offset), [point])
    with pytest.raises(errors.NonFiniteJointValueError, match="slide"):
        robot.set_joints({"slide": np.nan})
    # A native scene writer can still corrupt an axis outside the queried group.
    robot.env.setState({"slide": np.nan})
    with pytest.raises(errors.NonFiniteJointValueError):
        robot.tcp_path(MotionProgram("arm", "flange", "part"), [point])


def test_uninitialized_environment() -> None:
    with pytest.raises(errors.UninitializedEnvironmentError):
        Robot(Environment()).tcp_path(MotionProgram("arm", "flange", "part"), [])
