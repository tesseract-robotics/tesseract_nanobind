"""What the mobile manipulation demo's mean-heading check can guarantee."""

from math import cos, pi, sin

import pytest

from tesseract_robotics.emitters.core.units import Metres, MPerSec, Radians, Seconds
from tesseract_robotics.examples.diff_drive_mobile_manipulator_example import (
    BASE_JOINTS,
    SLIP_SPEED_TOL,
    DriveMetrics,
)
from tesseract_robotics.viewer import Trajectory


def test_mean_heading_allows_lateral_speed_during_linear_playback() -> None:
    distance, duration, yaw = Metres(1.0), Seconds(4.0), Radians(pi / 4)
    path = Trajectory.build(BASE_JOINTS, [(0, 0, -yaw), (distance, 0, yaw)], [0, duration])
    metrics = DriveMetrics.measure(path.positions, path.times_s)
    assert metrics.within_limits()
    assert metrics.slip_speed == 0.0

    # Linear playback has constant world velocity. Project it onto the base's lateral axis.
    half = Seconds(duration / 2)
    vx, vy = (path.sample(half)[:2] - path.sample(0)[:2]) / half
    heading = Radians(path.sample(duration / 4)[2])
    lateral = MPerSec(abs(vy * cos(heading) - vx * sin(heading)))
    assert heading == pytest.approx(-pi / 8)
    assert lateral == pytest.approx(distance / duration * sin(pi / 8))
    assert lateral > SLIP_SPEED_TOL
