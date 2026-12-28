"""Repeated endpoints in rest-to-rest wrist timing."""

from itertools import pairwise
from math import sqrt

import numpy as np
import numpy.testing as npt
import pytest

from tesseract_robotics import time_parameterization as tp
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning import MotionProgram, StateTarget

from .test_constant_tcp_limits import Radians, RadiansPerSecond, RadiansPerSecondSquared, Seconds
from .test_relative_tcp_kinematics import ABS_TOL, ACCEL_M_S2, SPEED_M_S
from .test_relative_tcp_kinematics import cell as cell

OMEGA = RadiansPerSecond(1.0)
ALPHA = RadiansPerSecondSquared(5.0)


@pytest.mark.parametrize(
    ("travel", "duration"),
    [
        pytest.param(0.07, 2 * sqrt(0.07 / ALPHA), id="triangular"),
        pytest.param(1.0, 1.0 / OMEGA + OMEGA / ALPHA, id="trapezoidal"),
    ],
)
@pytest.mark.parametrize("sign", [1, -1], ids=["positive", "negative"])
@pytest.mark.parametrize(
    "fractions",
    [(0.0, 1.0), (0.0, 0.0, 1.0), (0.0, 1.0, 1.0)],
    ids=["unpadded", "leading-duplicate", "trailing-duplicate"],
)
def test_constant_tcp_times_repeated_endpoints(
    cell: Environment, travel: Radians, duration: Seconds, sign: int, fractions: tuple[float, ...]
) -> None:
    rows = [(0.0, sign * travel * fraction) for fraction in fractions]
    path = MotionProgram("cell", "flange", "part").set_joint_names(["slide", "wrist"])
    program = path.add_targets([StateTarget(row) for row in rows]).to_composite_instruction()
    timer = tp.ConstantTCPSpeedParameterization()
    profile = tp.ConstantTCPSpeedParameterizationCompositeProfile(
        SPEED_M_S, OMEGA, ACCEL_M_S2, ALPHA
    )
    profiles = ProfileDictionary()
    profiles.addProfile(timer.getName(), "DEFAULT", profile)

    assert timer.compute(program, cell, profiles)

    timed = tp.InstructionsTrajectory(program)
    assert timed.size() == len(rows)
    times = [timed.getTimeFromStart(i) for i in range(timed.size())]
    assert times[0] == 0.0
    assert times == sorted(times)
    npt.assert_allclose(
        times, [duration * fraction for fraction in fractions], rtol=0, atol=ABS_TOL
    )
    for i, row in enumerate(rows):
        npt.assert_array_equal(timed.getPosition(i), row)
        npt.assert_allclose(timed.getVelocity(i), [0.0, 0.0], rtol=0, atol=ABS_TOL)

    accelerations = np.stack([timed.getAcceleration(i) for i in range(timed.size())])
    npt.assert_allclose(accelerations[:, 0], 0.0, rtol=0, atol=ABS_TOL)
    assert np.abs(accelerations[:, 1]).max() <= ALPHA + ABS_TOL
    for i, (start, end) in enumerate(pairwise(rows)):
        if start == end:
            assert times[i] == times[i + 1]
            npt.assert_array_equal(accelerations[i], accelerations[i + 1])
            npt.assert_array_equal(timed.getVelocity(i), timed.getVelocity(i + 1))
    move_end = fractions.index(1.0)
    npt.assert_allclose(
        accelerations[[move_end - 1, move_end], 1],
        [sign * ALPHA, -sign * ALPHA],
        rtol=0,
        atol=ABS_TOL,
    )
