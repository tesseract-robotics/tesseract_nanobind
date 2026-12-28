"""Signed braking at a closed TCP chord in a translating frame."""

import numpy as np
import pytest

from tesseract_robotics.planning import JointRateLimits, TCPLimits, TimingViolation, TrajectoryPoint
from tests.tesseract_time_parameterization.test_relative_tcp_kinematics import URDF

from .test_check_timing_tcp import cell


@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize("scale", [1.0, 2.0**-50])
def test_closed_chord_braking_boundary(scale: float, direction: int) -> None:
    robot = cell(URDF.replace("revolute", "prismatic").replace("0 0 1", "1 0 0"))
    frame = robot.get_manipulator_info("cell", "flange", "part")
    names = ["slide", "wrist"]
    limits = {name: JointRateLimits("m", 2, 10) for name in names}
    unit = direction * scale / 1024
    tcp = TCPLimits(frame, acceleration_m_s2=972 * abs(unit))

    def check(extra: int) -> None:
        start = TrajectoryPoint(names, np.zeros(2), np.array([512, 851 + extra]) * unit, time=0)
        end = TrajectoryPoint(
            names, np.full(2, 512 * unit), np.array([512, 635 + extra]) * unit, time=1
        )
        robot.check_timing([start, end], limits, tcp=tcp)

    # In units of direction * scale/1024, brake from 339 to -255 for 11/18 s, then reach
    # 123 in 7/18 s. The signed areas cancel: (339 - 255)*11 + (123 - 255)*7 = 0.
    check(0)
    # Increasing both endpoint speeds in the same direction makes return impossible.
    with pytest.raises(
        TimingViolation, match=r"0\.\.1 TCP flange in part linear travel bound mean rate"
    ):
        check(1)
