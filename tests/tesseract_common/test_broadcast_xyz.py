"""Batched transforms must read each logical XYZ row, even when strides are zero."""

from collections.abc import Sequence

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics.common import AngleAxisd, Isometry3d, apply_directions_each, norm_each

# Distinct backing values make a broadcast misread visible without reading past the allocation.
XYZ = np.arange(1.0, 10.0).reshape(3, 3)
WIDE = np.arange(1.0, 19.0).reshape(3, 6)
UNALIGNED = np.ndarray(XYZ.shape, dtype=np.float64, buffer=bytearray(XYZ.nbytes + 1), offset=1)
UNALIGNED[:] = XYZ


@pytest.mark.parametrize(
    "xyz",
    [
        pytest.param(XYZ, id="dense"),
        pytest.param(WIDE[:, :3], id="padded"),
        pytest.param(WIDE[:, ::2], id="spaced-columns"),
        pytest.param(np.broadcast_to(XYZ[:1], (0, 3)), id="empty-broadcast"),
        pytest.param(np.broadcast_to(XYZ[:1], (1, 3)), id="single-broadcast"),
        pytest.param(np.broadcast_to(XYZ[:1], XYZ.shape), id="zero-row-stride"),
        pytest.param(np.broadcast_to(XYZ[:, :1], XYZ.shape), id="zero-column-stride"),
        pytest.param(np.broadcast_to(XYZ[:1, :1], XYZ.shape), id="both-strides-zero"),
        pytest.param(np.broadcast_to(XYZ[:1].astype(np.float32), XYZ.shape), id="float32"),
        pytest.param(XYZ[::-1], id="reversed-rows"),
        pytest.param(XYZ[:, ::-1], id="reversed-columns"),
        pytest.param(UNALIGNED, id="unaligned"),
        pytest.param(XYZ.astype(int).tolist(), id="integer-sequence"),
    ],
)
@pytest.mark.parametrize("directions", [False, True], ids=["points", "directions"])
def test_apply_reads_logical_rows(
    xyz: NDArray[np.float64] | Sequence[Sequence[float]], directions: bool
) -> None:
    rotation = Isometry3d(AngleAxisd(0.7, [1.0, -2.0, 3.0]))
    pose = Isometry3d(rotation).pretranslate([0.25, -0.5, 1.0])  # metres
    rows = np.array(xyz, dtype=np.float64, order="C")
    transform = rotation if directions else pose
    expected = np.array([transform * vector for vector in rows]).reshape(rows.shape)
    actual = pose.apply_directions(xyz) if directions else pose.apply_points(xyz)
    np.testing.assert_array_equal(actual, expected, strict=True)


def test_pairwise_directions_repeat_one_vector() -> None:
    stack = np.repeat(np.eye(4)[None], len(XYZ), axis=0)
    repeated = np.broadcast_to(XYZ[:1], XYZ.shape)
    np.testing.assert_array_equal(apply_directions_each(stack, repeated), repeated)


def test_norm_repeats_one_vector() -> None:
    repeated = np.broadcast_to(XYZ[:1], XYZ.shape)
    np.testing.assert_array_equal(norm_each(repeated), norm_each(repeated.copy()))


def test_packed_point_cloud_preserves_xyz_without_reading_color() -> None:
    # Each record is 28 bytes. The start of the next point is 3.5 doubles away.
    cloud = np.zeros(2, dtype=[("xyz", "f8", (3,)), ("rgba", "u4")])
    points = cloud["xyz"]
    points[:] = [[3.0, 4.0, 0.0], [0.0, 0.0, 2.0]]
    cloud["rgba"] = [0x00FF00FF, 0xFF0000FF]
    original = cloud.copy()
    np.testing.assert_array_equal(Isometry3d.Identity().apply_points(points), original["xyz"])
    np.testing.assert_array_equal(norm_each(points), [5.0, 2.0])
    np.testing.assert_array_equal(cloud, original)
