"""Cross-check a six-axis arm and one-axis positioner against the desired bores."""

from __future__ import annotations

import math

import numpy as np
import numpy.testing as npt

from tesseract_robotics.common import Isometry3d
from tesseract_robotics.examples.pipe_cut_example import build_cell, main, plan
from tesseract_robotics.time_parameterization import RelativeTCPKinematics

# The ABB tool0 transform uses rounded angles in the URDF. One micrometre
# at the TCP covers that rounding and the OPW inverse/forward round trip.
POSITION_TOL_M = 1e-6
# One micrometre of path-length error at the commanded feed speed, expressed in seconds.
FEED_M_S = 0.080
ACCEL_M_S2 = 0.40
TIMING_TOL_S = POSITION_TOL_M / FEED_M_S


def test_five_circles_on_the_pipe_require_both_motions() -> None:
    env = build_cell()
    path, cuts = plan(env)
    assert len(cuts) == 5
    assert np.all(np.diff(path.times_s) > 0)
    # Check every cut against the independent scene-state FK as well as the new API.
    kin = RelativeTCPKinematics.build(env, path.joint_names, "pipe", "focus", Isometry3d.Identity())
    for centre, cut in zip(np.linspace(-0.28, 0.28, 5), cuts, strict=True):
        points = []
        assert cut.pierce < cut.off < cut.lead < cut.rim < cut.end
        npt.assert_array_equal(path.positions[cut.pierce], path.positions[cut.off])
        npt.assert_array_equal(path.positions[cut.off], path.positions[cut.lead])
        for q in path.positions[cut.lead : cut.end + 1]:
            state = env.getState(path.joint_names, q).link_transforms
            expected = state["pipe"].inverse() * state["focus"]
            tcp = kin.calcPose(q)
            npt.assert_allclose(tcp.matrix, expected.matrix, rtol=0, atol=POSITION_TOL_M)
            points.append(tcp.translation)
        track = np.stack(points)
        rim = cut.rim - cut.lead
        x, y, _ = track[rim:].T
        # The pierce is inside the slug, 24 mm from the finished edge.
        npt.assert_allclose(track[0], [0, centre - 0.014, 0.100], rtol=0, atol=POSITION_TOL_M)
        r = np.hypot(track[:rim, 0], track[:rim, 1] - centre)
        assert np.all(r < 0.038)
        assert np.all(np.diff(r) > 0)
        # Chords on either side of tangency differ by one 2.5 degree step.
        a, b = np.diff(track[rim - 1 : rim + 2, :2], axis=0)
        cosine = np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b))
        assert cosine > math.cos(math.radians(3))
        npt.assert_allclose(np.hypot(x, y - centre), 0.038, rtol=0, atol=POSITION_TOL_M)
        npt.assert_allclose(np.hypot(track[:, 0], track[:, 2]), 0.100, rtol=0, atol=POSITION_TOL_M)
        assert np.all(track[:, 2] > 0)
        # The angular contribution is shorter than each chord in this model.
        # Check the trapezoid including the two half-ramps against measured FK.
        length = np.linalg.norm(np.diff(points, axis=0), axis=1).sum()
        duration = path.times_s[cut.end] - path.times_s[cut.lead]
        expected_s = length / FEED_M_S + FEED_M_S / ACCEL_M_S2
        npt.assert_allclose(duration, expected_s, rtol=0, atol=TIMING_TOL_S)
        # One complete circuit, with no gaps or duplicate passes.
        turn = np.unwrap(np.arctan2(y - centre, x))
        assert np.all(np.diff(turn) > 0)
        npt.assert_allclose(turn[-1] - turn[0], math.tau)
    npt.assert_array_equal(path.positions[0], path.positions[-1])
    assert np.ptp(path.positions[:, path.joint_names.index("joint_1")]) > 0.5
    assert np.ptp(path.positions[:, path.joint_names.index("chuck")]) > 0.7


def test_headless_example() -> None:
    assert main(["--headless"]) == 0
