"""Time from start shared by path samples and timing checks."""

import math
from typing import NewType

import numpy as np

from tesseract_robotics.planning.errors import InvalidTrajectoryPointError

Seconds = NewType("Seconds", float)


def trajectory_time(time: float | None, index: int) -> Seconds | None:
    if time is None:
        return None
    if isinstance(time, bool) or not isinstance(time, (float, int, np.floating, np.integer)):
        raise InvalidTrajectoryPointError(f"Expected a real time at index {index}")
    try:
        seconds = float(time)
    except OverflowError as error:
        raise InvalidTrajectoryPointError(f"Unrepresentable time at index {index}") from error
    if not math.isfinite(seconds) or time < 0:
        raise InvalidTrajectoryPointError(f"Invalid time at index {index}: {time!r} s")
    return Seconds(seconds)
