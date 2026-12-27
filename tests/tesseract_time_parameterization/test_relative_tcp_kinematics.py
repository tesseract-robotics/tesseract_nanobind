"""Motion relative to a translating workpiece, with a rotating tool on a separate branch."""

from __future__ import annotations

import math

import numpy as np
import numpy.testing as npt
import pytest

from tesseract_robotics import time_parameterization as tp
from tesseract_robotics.command_language import (
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionPoly,
    MoveInstructionType,
    ProfileDictionary,
    StateWaypoint,
    StateWaypointPoly,
)
from tesseract_robotics.common import GeneralResourceLocator, Isometry3d, ManipulatorInfo
from tesseract_robotics.environment import Environment

# The only geometry is a slide along world X and a wrist about world Z.
URDF = """<robot name="cell" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">
  <link name="base"/><link name="part"/><link name="flange"/>
  <joint name="slide" type="prismatic">
    <parent link="base"/><child link="part"/><axis xyz="1 0 0"/>
    <limit lower="-1" upper="1" velocity="1" effort="100"/>
  </joint>
  <joint name="wrist" type="revolute">
    <parent link="base"/><child link="flange"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" velocity="3" effort="10"/>
  </joint>
</robot>"""
SRDF = """<robot name="cell">
  <group name="cell"><joint name="slide"/><joint name="wrist"/></group>
</robot>"""

# Round-off through a few rigid transforms and ten subtractions on unit-scale inputs.
ABS_TOL = 128 * np.finfo(np.float64).eps
TRAVEL_M = 0.5
SPEED_M_S = 0.1
ACCEL_M_S2 = 0.5
LEVER_M = 0.25


@pytest.fixture
def cell() -> Environment:
    env = Environment()
    assert env.init(URDF, SRDF, GeneralResourceLocator())
    return env


def test_constant_speed_times_the_stationary_tool_in_the_moving_frame(cell: Environment) -> None:
    program = CompositeInstruction("DEFAULT")
    program.setManipulatorInfo(ManipulatorInfo("cell", "part", "flange"))
    ids = cell.getJointGroup("cell").getJointIds()
    slide = [joint.name() for joint in ids].index("slide")
    segments = 10
    for distance in np.linspace(0, TRAVEL_M, segments + 1):
        q = np.zeros(len(ids))
        q[slide] = distance
        state = StateWaypointPoly(StateWaypoint(ids, q))
        program.push_back(
            MoveInstructionPoly(MoveInstruction(state, MoveInstructionType.FREESPACE, "DEFAULT"))
        )
    timer = tp.ConstantTCPSpeedParameterization()
    # Angular limits set the KDL rotation scale. This particular path has no rotation.
    profile = tp.ConstantTCPSpeedParameterizationCompositeProfile(SPEED_M_S, 1.0, ACCEL_M_S2, 5.0)
    profiles = ProfileDictionary()
    profiles.addProfile(timer.getName(), "DEFAULT", profile)
    assert timer.compute(program, cell, profiles)

    timed = tp.InstructionsTrajectory(program)
    # The two ramps together cover v²/a, with the remaining distance traversed at v.
    expected_s = TRAVEL_M / SPEED_M_S + SPEED_M_S / ACCEL_M_S2
    assert timed.getTimeFromStart(segments) == pytest.approx(expected_s, rel=0, abs=ABS_TOL)
    assert timed.getVelocity(segments // 2)[slide] == pytest.approx(SPEED_M_S, rel=0, abs=ABS_TOL)


def test_offset_tcp_uses_supplied_joint_order_and_working_frame(cell: Environment) -> None:
    offset = Isometry3d.Identity()
    offset.translate([LEVER_M, 0.0, 0.0])
    # Deliberately reverse the order encountered from the part to the flange.
    kin = tp.RelativeTCPKinematics.build(cell, ["wrist", "slide"], "part", "flange", offset)
    assert kin.numJoints() == 2
    q = np.array([math.pi / 2, TRAVEL_M])
    pose = kin.calcPose(q)
    jacobian = kin.calcJacobian(q)
    npt.assert_allclose(pose.translation, [-TRAVEL_M, LEVER_M, 0], rtol=0, atol=ABS_TOL)
    npt.assert_allclose(pose.rotation, [[0, -1, 0], [1, 0, 0], [0, 0, 1]], rtol=0, atol=ABS_TOL)
    npt.assert_allclose(jacobian[:, 0], [-LEVER_M, 0, 0, 0, 0, 1], rtol=0, atol=ABS_TOL)
    npt.assert_allclose(jacobian[:, 1], [-1, 0, 0, 0, 0, 0], rtol=0, atol=ABS_TOL)
    # Constant rates leave only the centripetal acceleration of the offset point.
    omega_rad_s = 2.0
    npt.assert_allclose(
        kin.calcJacobianDotQDot(q, [omega_rad_s, SPEED_M_S]),
        [0, -LEVER_M * omega_rad_s**2, 0, 0, 0, 0],
        rtol=0,
        atol=ABS_TOL,
    )


def test_parked_slide_is_captured_at_build_and_off_chain_column_is_zero(cell: Environment) -> None:
    cell.setState({"slide": TRAVEL_M})
    offset = Isometry3d.Identity()
    parked = tp.RelativeTCPKinematics.build(cell, ["wrist"], "part", "flange", offset)
    cell.setState({"slide": 0.0})
    npt.assert_allclose(parked.calcPose([0.0]).translation, [-TRAVEL_M, 0, 0], rtol=0, atol=ABS_TOL)
    fixed_base = tp.RelativeTCPKinematics.build(cell, ["slide", "wrist"], "base", "flange", offset)
    npt.assert_array_equal(fixed_base.calcJacobian([TRAVEL_M, 0.0])[:, 0], np.zeros(6))


def test_bad_chain_or_vector_raises_a_named_error(cell: Environment) -> None:
    build = tp.RelativeTCPKinematics.build
    offset = Isometry3d.Identity()
    with pytest.raises(tp.DuplicateGroupJointError, match="wrist"):
        build(cell, ["wrist", "wrist"], "part", "flange", offset)
    with pytest.raises(tp.UnknownGroupJointError, match="absent"):
        build(cell, ["absent"], "part", "flange", offset)
    with pytest.raises(tp.TCPChainParseError, match="missing"):
        build(cell, ["wrist"], "missing", "flange", offset)
    kin = build(cell, ["wrist"], "part", "flange", offset)
    with pytest.raises(tp.JointVectorSizeError, match="q has 2"):
        kin.calcPose([0.0, 0.0])
    with pytest.raises(tp.JointVectorSizeError, match="q_dot has 2"):
        kin.calcJacobianDotQDot([0.0], [0.0, 0.0])
