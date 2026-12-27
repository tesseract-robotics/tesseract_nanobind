"""The beam and cutouts are functions of time, including on a backward seek."""

from __future__ import annotations

import math

import numpy as np
import numpy.testing as npt
import pytest

from tesseract_robotics.examples.pipe_cut_example import build_cell, plan
from tesseract_robotics.examples.pipe_cut_viewer import CutViewer
from tesseract_robotics.viewer.poses import pose_matrix

# Eight float32 ulps at cell scale cover both transforms in the display.
DISPLAY_TOL = 8 * np.finfo(np.float32).eps
# Bound the centred chord's projection loss by one 2.5 degree angular step.
FEED_REL_TOL = 1 - math.cos(math.radians(2.5))
# A symmetric axial reversal should cancel down to numerical round-off.
STILL_M_S = 1e-9


@pytest.mark.viewer
def test_rocking_chuck_cutouts_and_beam() -> None:
    env = build_cell()
    path, cuts = plan(env)
    viewer = CutViewer(port=0)
    with viewer:
        viewer.load(env, path, cuts, initial_view="Pipe")
        first = cuts[0]
        quarter = first.rim + (first.end - first.rim) // 4
        mid = (first.rim + first.end) // 2
        # Pulse, dark dwell, cutting ignition. The arm and chuck stay put.
        for cut in cuts:
            assert np.all(viewer.pipe_speed[cut.pierce : cut.lead + 1] == 0)
            assert np.all(viewer.cell_speed[cut.pierce : cut.lead + 1] == 0)
            times = path.times_s
            viewer.seek(float((times[cut.pierce] + times[cut.off]) / 2))
            assert viewer.laser.visible and not viewer.trace.visible
            assert "PIERCE" in viewer.metrics.content
            viewer.seek(float((times[cut.off] + times[cut.lead]) / 2))
            assert not viewer.laser.visible and not viewer.trace.visible
            assert viewer.pierce_mark.visible
            viewer.seek(float(times[cut.lead]))
            assert viewer.laser.visible and not viewer.trace.visible
            viewer.seek(float((times[cut.lead] + times[cut.rim]) / 2))
            assert viewer.laser.visible and viewer.trace.visible
            assert "LEAD-IN" in viewer.metrics.content
            viewer.seek(float(times[cut.rim]))
            assert viewer.laser.visible and viewer.trace.visible
            assert viewer.pipe_speed[cut.rim] == pytest.approx(0.080, rel=FEED_REL_TOL)
            viewer.seek(float(times[cut.end]))
            assert not viewer.laser.visible and not viewer.pierce_mark.visible
        assert viewer.cell_speed[mid] < STILL_M_S
        assert viewer.pipe_speed[mid] == pytest.approx(0.080, rel=FEED_REL_TOL)
        assert viewer.pipe_speed[first.pierce] == 0
        assert viewer.pipe_speed[first.end] == 0
        viewer.seek(float(path.times_s[quarter]))
        assert viewer.laser.visible and all(part.visible for part in viewer.slugs)
        root = pose_matrix((viewer.cell.position, viewer.cell.wxyz))
        spun = env.getState(path.joint_names, path.positions[quarter]).link_transforms["pipe"]
        rest = env.getState().link_transforms["pipe"]
        npt.assert_allclose(root @ spun.matrix, rest.matrix, atol=DISPLAY_TOL, rtol=0)
        viewer.seek(float(path.times_s[first.end + 1]))
        assert not viewer.laser.visible
        assert [part.visible for part in viewer.slugs] == [False, True, True, True, True]
        viewer.seek(path.duration_s)
        assert not viewer.laser.visible and not any(part.visible for part in viewer.slugs)
        viewer.seek(0)
        assert not viewer.laser.visible and all(part.visible for part in viewer.slugs)


@pytest.mark.viewer
def test_follow_tracks_the_cut_without_hiding_the_arm() -> None:
    env = build_cell()
    path, cuts = plan(env)
    viewer = CutViewer(port=0)
    with viewer:
        viewer.load(env, path, cuts)
        assert viewer.view.value == "Follow"
        assert all(item.visible for item in viewer.context)
        floor = viewer.server.scene.get_handle_by_name("/floor")
        assert floor is not None
        viewer.seek(float(path.times_s[cuts[0].lead]))
        first = viewer.cell.position.copy()
        grid = floor.position.copy()
        viewer.seek(float(path.times_s[cuts[-1].lead]))
        shift = viewer.cell.position - first
        assert shift[1] < 0
        npt.assert_allclose(floor.position - grid, shift, atol=DISPLAY_TOL, rtol=0)
        npt.assert_allclose(viewer.cell.wxyz, [1, 0, 0, 0], atol=DISPLAY_TOL, rtol=0)
        viewer.seek(path.duration_s)
        npt.assert_allclose(viewer.cell.position, first, atol=DISPLAY_TOL, rtol=0)
