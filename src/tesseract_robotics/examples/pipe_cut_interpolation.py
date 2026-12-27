"""Fit the pipe-cut playback motion and bound all seven axes between waypoints."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise
from typing import NewType

import numpy as np
from numpy.typing import NDArray
from scipy.interpolate import BPoly, CubicSpline, PPoly

from tesseract_robotics.examples.failures import TimeParameterizationFailedError
from tesseract_robotics.examples.pipe_cut_viewer import Cut
from tesseract_robotics.kinematics import JointGroup
from tesseract_robotics.viewer import Trajectory

RadiansPerSecond = NewType("RadiansPerSecond", float)


class PipeJointLimitError(TimeParameterizationFailedError):
    """The playback curve could not be bounded within the model's joint limits."""


@dataclass(frozen=True)
class _PipeTrajectory(Trajectory):
    _curve: PPoly

    def sample(self, t_s: float) -> NDArray[np.float64]:
        """Evaluate the checked cubic, clamping seeks to the cycle endpoints."""
        if t_s <= 0:
            return np.array(self.positions[0], dtype=np.float64)
        if t_s >= self.duration_s:
            return np.array(self.positions[-1], dtype=np.float64)
        return np.asarray(self._curve(t_s), dtype=np.float64)


def _check_limits(curve: PPoly, names: tuple[str, ...], group: JointGroup) -> None:
    model_names = [joint.name() for joint in group.getJointIds()]
    order = [model_names.index(name) for name in names]
    limits = group.getLimits()
    # Each polynomial stays in the convex hull of its Bernstein coefficients.
    # The acceleration is linear, so its two coefficients are its exact extrema.
    for derivative, quantity, bounds in (
        (0, "position (rad)", limits.joint_limits[order]),
        (1, "velocity (rad/s)", limits.velocity_limits[order]),
        (2, "acceleration (rad/s²)", limits.acceleration_limits[order]),
    ):
        controls = BPoly.from_power_basis(curve.derivative(derivative)).c
        inside = (controls >= bounds[:, 0]) & (controls <= bounds[:, 1])
        if not np.all(inside):
            point, interval, axis = np.argwhere(~inside)[0]
            raise PipeJointLimitError(
                f"{names[axis]} {quantity} on interval {interval}: Bernstein coefficient "
                f"{controls[point, interval, axis]} outside {bounds[axis]}"
            )


def interpolate_cycle(
    path: Trajectory,
    cuts: Sequence[Cut],
    return_start: int,
    rim_rate: RadiansPerSecond,
    group: JointGroup,
) -> Trajectory:
    """Fit clamped cubics with continuous joint velocity at every phase change."""
    rest = np.zeros(len(path.joint_names))
    tangent = rest.copy()
    tangent[path.joint_names.index("chuck")] = rim_rate
    boundaries = [(0, rest)]
    for cut in cuts:
        # The pulse and dark dwell have identical positions and zero end slopes.
        boundaries.extend(
            ((cut.pierce, rest), (cut.lead, rest), (cut.rim, tangent), (cut.end, rest))
        )
    boundaries.extend(((return_start, rest), (len(path.times_s) - 1, rest)))
    pieces = []
    for (first, v0), (last, v1) in pairwise(boundaries):
        span = slice(first, last + 1)
        spline = CubicSpline(path.times_s[span], path.positions[span], bc_type=((1, v0), (1, v1)))
        pieces.append(spline.c)
    curve = PPoly(np.concatenate(pieces, axis=1), path.times_s)
    _check_limits(curve, path.joint_names, group)
    return _PipeTrajectory(path.joint_names, path.positions, path.times_s, path.move_types, curve)
