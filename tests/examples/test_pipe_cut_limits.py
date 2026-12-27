"""Independent checks on the seven-axis pipe-cut path, including every transition (#581)."""

from __future__ import annotations

import numpy as np
import numpy.testing as npt
import pytest

from tesseract_robotics.common import Isometry3d
from tesseract_robotics.environment import Environment
from tesseract_robotics.examples import pipe_cut_example as pipe
from tesseract_robotics.examples.pipe_cut_geometry import CENTRES, HOLE_RADIUS, TUBE_RADIUS
from tesseract_robotics.examples.pipe_cut_interpolation import PipeJointLimitError
from tesseract_robotics.examples.pipe_cut_viewer import Cut
from tesseract_robotics.time_parameterization import RelativeTCPKinematics
from tesseract_robotics.viewer import Trajectory

type Cycle = tuple[Trajectory, tuple[Cut, ...], Environment]

# Use the same one-micrometre budget as the independent FK check at waypoints.
POSITION_TOL_M = 1e-6


@pytest.fixture(scope="module")
def cycle() -> Cycle:
    env = pipe.build_cell()
    path, cuts = pipe.plan(env)
    return path, cuts, env


def test_every_three_consecutive_positions_allow_the_modelled_acceleration(cycle: Cycle) -> None:
    """The difference of interval means is bounded by acceleration times midpoint spacing."""
    path, cuts, env = cycle
    group = env.getJointGroup("cut")
    times = path.times_s
    dt = np.diff(times)
    assert np.all(dt > 0)
    mean_rates = np.diff(path.positions, axis=0) / dt[:, None]
    required = 2 * np.diff(mean_rates, axis=0) / (times[2:] - times[:-2])[:, None]
    limits = group.getLimits().acceleration_limits
    for axis, joint in enumerate(group.getJointIds()):
        rates = required[:, path.joint_names.index(joint.name())]
        lower, upper = limits[axis]
        violations = np.flatnonzero(~((rates >= lower) & (rates <= upper))) + 1
        assert not violations.size, (
            joint.name(),
            violations.size,
            [np.max(np.abs(rates[cut.lead : cut.rim - 1])) for cut in cuts],
            (lower, upper),
        )


def test_playback_rates_and_stops(cycle: Cycle) -> None:
    """Recover each cubic from the viewer's samples and test both sides of every knot."""
    path, cuts, env = cycle
    group = env.getJointGroup("cut")
    t = path.times_s
    h = np.diff(t)[:, None]
    npt.assert_array_equal(np.stack([path.sample(s) for s in t]), path.positions)
    # Four equispaced values give the exact endpoint slopes of a cubic.
    q0, q3 = path.positions[:-1], path.positions[1:]
    q1 = np.stack([path.sample(s) for s in t[:-1] + h[:, 0] / 3])
    q2 = np.stack([path.sample(s) for s in t[1:] - h[:, 0] / 3])
    v0 = (-11 * q0 + 18 * q1 - 9 * q2 + 2 * q3) / (2 * h)
    v1 = (11 * q3 - 18 * q2 + 9 * q1 - 2 * q0) / (2 * h)
    limits = group.getLimits()
    # Two four-point stencils of coefficient 1-norm 20. Propagate one ulp in
    # position and in sample time (at the largest model speed) into rad/s.
    dq = (
        np.spacing(abs(path.positions).max())
        + np.spacing(t[-1]) * abs(limits.velocity_limits).max()
    )
    slope_tol = 2 * 20 * dq / h.min()
    npt.assert_allclose(v0[1:], v1[:-1], rtol=0, atol=slope_tol)
    npt.assert_allclose([v0[0], v1[-1]], 0, rtol=0, atol=slope_tol)
    tangent = np.zeros(len(path.joint_names))
    tangent[path.joint_names.index("chuck")] = -pipe.FEED / TUBE_RADIUS
    for cut in cuts:
        npt.assert_allclose(v0[[cut.pierce, cut.off, cut.lead, cut.end]], 0, rtol=0, atol=slope_tol)
        npt.assert_allclose(v0[cut.rim], tangent, rtol=0, atol=slope_tol)

    # Acceleration is linear. Velocity extrema occur at an end or a zero of acceleration.
    mean = (q3 - q0) / h
    a0 = (6 * mean - 4 * v0 - 2 * v1) / h
    a1 = (2 * v0 + 4 * v1 - 6 * mean) / h
    zero = np.divide(-a0, a1 - a0, out=np.zeros_like(a0), where=a1 != a0)
    u = np.clip(zero, 0, 1)
    interior = v0 + h * u * (a0 + (a1 - a0) * u / 2)
    names = [joint.name() for joint in group.getJointIds()]
    order = [names.index(name) for name in path.joint_names]
    # Hermite endpoint slopes give the inner Bézier controls of the position curve.
    positions = np.stack([q0, q0 + h * v0 / 3, q3 - h * v1 / 3, q3])
    for values, bounds in (
        (positions, limits.joint_limits[order]),
        (np.stack([v0, v1, interior]), limits.velocity_limits[order]),
        (np.stack([a0, a1]), limits.acceleration_limits[order]),
    ):
        assert np.all((values >= bounds[:, 0]) & (values <= bounds[:, 1]))


def test_playback_midpoints_follow_the_pipe_and_rim(cycle: Cycle) -> None:
    """Spot-check FK between waypoints, particularly the last interval before rest."""
    path, cuts, env = cycle
    kin = RelativeTCPKinematics.build(env, path.joint_names, "pipe", "focus", Isometry3d.Identity())
    for centre, cut in zip(CENTRES, cuts, strict=True):
        times = path.times_s[cut.lead : cut.end + 1]
        midpoints = (times[:-1] + times[1:]) / 2
        x, y, z = np.stack([kin.calcPose(path.sample(s)).translation for s in midpoints]).T
        npt.assert_allclose(np.hypot(x, z), TUBE_RADIUS, rtol=0, atol=POSITION_TOL_M)
        radii = np.hypot(x, y - centre)
        rim = cut.rim - cut.lead
        assert np.all(radii[:rim] < HOLE_RADIUS)
        npt.assert_allclose(radii[rim:], HOLE_RADIUS, rtol=0, atol=POSITION_TOL_M)


def test_infeasible_circular_lead_is_rejected(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(pipe, "LEAD_THIRD_HARMONIC", 0.0)
    with pytest.raises(PipeJointLimitError, match=r"chuck.*acceleration"):
        pipe.plan(pipe.build_cell())
