"""Rest-to-rest TCP timing on independent slide and wrist axes (#580).

In the part frame the flange translates by -slide along X and turns by wrist about Z.
The joint derivative magnitudes therefore measure the two TCP rates directly.
"""

from __future__ import annotations

from math import sqrt
from typing import NewType

import numpy as np
import numpy.testing as npt
import pytest

from tesseract_robotics import time_parameterization as tp
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning import MotionProgram, StateTarget
from tesseract_robotics.planning.collision import Metres

from .test_relative_tcp_kinematics import ACCEL_M_S2, SPEED_M_S, SRDF, URDF

Radians = NewType("Radians", float)
RadiansPerSecond = NewType("RadiansPerSecond", float)
RadiansPerSecondSquared = NewType("RadiansPerSecondSquared", float)
Seconds = NewType("Seconds", float)

# Ten equal steps put a waypoint at peak speed, including for a triangular profile.
STEPS = 10
# Round-off in pose differences, path summation and profile inversion over ten steps.
ROUND_OFF = 512 * np.finfo(float).eps


def _check_motion(
    slide: Metres,
    wrist: Radians,
    alpha: RadiansPerSecondSquared,
    *,
    omega: RadiansPerSecond = RadiansPerSecond(1.0),
    speed_scale: float = 1.0,
    acceleration_scale: float = 1.0,
    reverse_order: bool = False,
) -> None:
    env = Environment()
    assert env.init(URDF, SRDF, GeneralResourceLocator())
    names = [joint.name() for joint in env.getJointGroup("cell").getJointIds()]
    if reverse_order:
        names.reverse()
    axes = [names.index("slide"), names.index("wrist")]
    end = np.zeros(len(names))
    end[axes] = slide, wrist
    rows = np.linspace(np.zeros_like(end), end, STEPS + 1)
    path = MotionProgram("cell", "flange", "part").set_joint_names(names)
    program = path.add_targets([StateTarget(row) for row in rows]).to_composite_instruction()
    timer = tp.ConstantTCPSpeedParameterization()
    limits = tp.ConstantTCPSpeedParameterizationCompositeProfile(
        SPEED_M_S, omega, ACCEL_M_S2, alpha, speed_scale, acceleration_scale
    )
    profiles = ProfileDictionary()
    profiles.addProfile(timer.getName(), "DEFAULT", limits)
    assert timer.compute(program, env, profiles)
    timed = tp.InstructionsTrajectory(program)
    assert timed.size() == len(rows)
    assert timed.getTimeFromStart(0) == 0
    assert timed.isTimeStrictlyIncreasing()
    for i, row in enumerate(rows):
        state = program[i].asMoveInstruction().getWaypoint().asStateWaypoint()
        assert [joint.name() for joint in state.getJointIds()] == names
        npt.assert_array_equal(state.getPosition(), row)

    # Both coordinates follow the same fraction s of a unit path. Each axis sets
    # an independent bound on ds/dt and d²s/dt². Taking reciprocals handles a parked axis.
    inverse_speed = max(slide / SPEED_M_S, wrist / omega) / speed_scale
    inverse_accel = max(slide / ACCEL_M_S2, wrist / alpha) / acceleration_scale
    # Two equal ramps cover speed² / acceleration. If that reaches one, omit the cruise.
    peak_speed = min(1 / inverse_speed, 1 / sqrt(inverse_accel))
    duration = Seconds(1 / peak_speed + peak_speed * inverse_accel)
    speeds = np.stack([timed.getVelocity(i) for i in range(timed.size())])[:, axes]
    accels = np.stack([timed.getAcceleration(i) for i in range(timed.size())])[:, axes]
    npt.assert_allclose(speeds[[0, -1]], 0, atol=ROUND_OFF, rtol=0)
    npt.assert_allclose(
        [timed.getTimeFromStart(STEPS), *np.abs(speeds).max(0), *np.abs(accels).max(0)],
        [
            duration,
            slide * peak_speed,
            wrist * peak_speed,
            slide / inverse_accel,
            wrist / inverse_accel,
        ],
        atol=ROUND_OFF,
        rtol=ROUND_OFF,
    )


@pytest.mark.parametrize("alpha", [2.5, 5.0, 10.0], ids=["acceleration", "equal", "speed"])
@pytest.mark.parametrize("turn", [0.05, 1.0], ids=["triangle", "trapezoid"])
def test_pure_turn(turn: Radians, alpha: RadiansPerSecondSquared) -> None:
    _check_motion(Metres(0), turn, alpha)


@pytest.mark.parametrize("start", [Radians(-2.9), Radians(2.9)], ids=["positive", "negative"])
def test_wrist_timing_preserves_the_commanded_turn(start: Radians) -> None:
    """The wrist is bounded to ±3 rad. A shorter wrap through ±π is impossible."""
    env = Environment()
    assert env.init(URDF, SRDF, GeneralResourceLocator())
    names = [joint.name() for joint in env.getJointGroup("cell").getJointIds()][::-1]
    wrist = names.index("wrist")
    omega = RadiansPerSecond(1.0)
    alpha = RadiansPerSecondSquared(5.0)
    # Both ramps together cover omega² / alpha, less than the commanded travel.
    travel = Radians(2 * abs(start))
    duration = Seconds(travel / omega + omega / alpha)
    timer = tp.ConstantTCPSpeedParameterization()
    limits = tp.ConstantTCPSpeedParameterizationCompositeProfile(
        SPEED_M_S, omega, ACCEL_M_S2, alpha
    )
    profiles = ProfileDictionary()
    profiles.addProfile(timer.getName(), "DEFAULT", limits)
    # With one segment the principal rotation is too short. Adding the centre
    # or the usual ten subdivisions must leave the time and acceleration intact.
    for segments in (1, 2, STEPS):
        rows = np.zeros((segments + 1, len(names)))
        rows[:, wrist] = np.linspace(start, -start, segments + 1)
        path = MotionProgram("cell", "flange", "part").set_joint_names(names)
        program = path.add_targets([StateTarget(row) for row in rows]).to_composite_instruction()
        assert timer.compute(program, env, profiles)
        timed = tp.InstructionsTrajectory(program)
        assert timed.size() == len(rows)
        npt.assert_allclose(
            [timed.getTimeFromStart(segments), timed.getAcceleration(0)[wrist]],
            [duration, np.copysign(alpha, -start)],
            atol=ROUND_OFF,
            rtol=ROUND_OFF,
        )
        for i, row in enumerate(rows):
            npt.assert_array_equal(timed.getPosition(i), row)
            assert abs(timed.getVelocity(i)[wrist]) <= omega + ROUND_OFF
            assert abs(timed.getAcceleration(i)[wrist]) <= alpha + ROUND_OFF
        if segments > 1:
            npt.assert_allclose(
                timed.getVelocity(segments // 2)[wrist],
                np.copysign(omega, -start),
                atol=ROUND_OFF,
                rtol=ROUND_OFF,
            )


def test_unrepresentable_final_slide_fails_before_writing() -> None:
    """A positive duration must survive addition to the accumulated clock."""
    env = Environment()
    assert env.init(URDF, SRDF, GeneralResourceLocator())
    names = [joint.name() for joint in env.getJointGroup("cell").getJointIds()]
    # The preceding turn takes so long that a one-second slide is below one
    # representable clock increment. Keep every joint position within bounds.
    tiny_omega = RadiansPerSecond(np.finfo(float).eps / 16)
    turn = Radians(1.0)
    slide = Metres(SPEED_M_S * Seconds(1.0))
    path = MotionProgram("cell", "flange", "part").set_joint_names(names)
    for position in (
        {"slide": 0.0, "wrist": 0.0},
        {"slide": 0.0, "wrist": turn},
        {"slide": 0.0, "wrist": 0.0},
        {"slide": slide, "wrist": 0.0},
    ):
        path.move_to(StateTarget([position[name] for name in names]))
    program = path.to_composite_instruction()
    timer = tp.ConstantTCPSpeedParameterization()
    limits = tp.ConstantTCPSpeedParameterizationCompositeProfile(
        SPEED_M_S, tiny_omega, ACCEL_M_S2, RadiansPerSecondSquared(5.0)
    )
    profiles = ProfileDictionary()
    profiles.addProfile(timer.getName(), "DEFAULT", limits)
    assert not timer.compute(program, env, profiles)
    for instruction in program:
        state = instruction.asMoveInstruction().getWaypoint().asStateWaypoint()
        assert state.getTime() == 0
        assert state.getVelocity().size == state.getAcceleration().size == 0


def test_scaled_translation() -> None:
    _check_motion(
        Metres(0.5),
        Radians(0),
        RadiansPerSecondSquared(2.5),
        speed_scale=0.5,
        acceleration_scale=0.8,
    )


def test_permuted_slide_keeps_its_linear_limits() -> None:
    # Interpreting the slide as a wrist gives a triangular move peaking at 0.707 m/s.
    _check_motion(Metres(0.1), Radians(0), RadiansPerSecondSquared(5), reverse_order=True)


@pytest.mark.parametrize("names", [["wrist", "slide"], ["slide", "other"]])
def test_inconsistent_rows_fail_before_any_timing_is_written(names: list[str]) -> None:
    env = Environment()
    assert env.init(URDF, SRDF, GeneralResourceLocator())
    group = [joint.name() for joint in env.getJointGroup("cell").getJointIds()]
    path = MotionProgram("cell", "flange", "part").set_joint_names(group)
    path.move_to(StateTarget([0, 0])).move_to(StateTarget([0.05, 0]))
    path.move_to(StateTarget([0, 0.1], names=names))
    program = path.to_composite_instruction()
    timer = tp.ConstantTCPSpeedParameterization()
    limits = tp.ConstantTCPSpeedParameterizationCompositeProfile(SPEED_M_S, 1, ACCEL_M_S2, 5)
    profiles = ProfileDictionary()
    profiles.addProfile(timer.getName(), "DEFAULT", limits)
    assert not timer.compute(program, env, profiles)
    for instruction in program:
        state = instruction.asMoveInstruction().getWaypoint().asStateWaypoint()
        assert state.getTime() == 0
        assert state.getVelocity().size == state.getAcceleration().size == 0


@pytest.mark.parametrize(
    ("slide", "alpha"),
    [
        pytest.param(0.15, 2.5, id="slide-speed-wrist-acceleration"),
        pytest.param(0.075, 10.0, id="wrist-speed-slide-acceleration"),
    ],
)
def test_distinct_axes_limit_speed_and_acceleration(
    slide: Metres, alpha: RadiansPerSecondSquared
) -> None:
    _check_motion(slide, Radians(1), alpha, speed_scale=0.6, acceleration_scale=0.4)


def test_submicrometre_slide_steps_set_duration() -> None:
    _check_motion(Metres(9e-6), Radians(10e-6), RadiansPerSecondSquared(2.5))


def test_submicroradian_wrist_steps_set_duration() -> None:
    _check_motion(
        Metres(20e-6), Radians(4e-6), RadiansPerSecondSquared(0.01), omega=RadiansPerSecond(0.0001)
    )
