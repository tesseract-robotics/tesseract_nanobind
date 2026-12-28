"""Vertex scaling (#635). Vertices and centers share a mesh frame (m). Scales are dimensionless."""

import numpy as np
import pytest
from numpy.typing import ArrayLike

from tesseract_robotics import collision
from tesseract_robotics.geometry import Mesh

from .test_narrowphase_stats import TRIANGLE_FACES

VERTICES_M = ((1.0, 2.0, 3.0), (5.0, 6.0, 7.0))
ORIGIN_M = (0.0, 0.0, 0.0)
SCALE = (2.0, 0.5, 3.0)
EMPTY_M = np.empty((0, 3))


@pytest.mark.parametrize(
    ("inputs", "expected"),
    [
        pytest.param((VERTICES_M, SCALE), [[-1, 3, -1], [7, 5, 11]], id="centroid"),
        pytest.param((VERTICES_M, ORIGIN_M, SCALE), [[2, 1, 9], [10, 3, 21]], id="origin"),
        pytest.param((VERTICES_M, (2.0, -2.0, 4.0), SCALE), [[0, 0, 1], [8, 2, 13]], id="offset"),
        pytest.param((VERTICES_M[:1], SCALE), VERTICES_M[:1], id="singleton-centroid"),
        pytest.param((VERTICES_M[:1], ORIGIN_M, SCALE), [[2, 1, 9]], id="singleton-origin"),
        pytest.param((EMPTY_M, ORIGIN_M, SCALE), EMPTY_M, id="empty-explicit-center"),
    ],
)
def test_scale_vertices_returns_independent_xyz_rows(
    inputs: tuple[ArrayLike, ...], expected: ArrayLike
) -> None:
    args = [np.array(value) for value in inputs]
    scaled = collision.scaleVertices(*args)
    assert isinstance(scaled, np.ndarray)
    assert scaled.dtype == np.float64
    assert scaled.shape == args[0].shape
    assert scaled.flags.c_contiguous
    np.testing.assert_array_equal(scaled, expected)
    for arg, original in zip(args, inputs, strict=True):
        assert scaled is not arg and not np.shares_memory(scaled, arg)
        np.testing.assert_array_equal(arg, original)


def test_strided_triangle_scaled_about_its_centroid_round_trips_through_mesh() -> None:
    # The vertex mean is (2, 4, 4) m. The bounding box midpoint is (2.5, 5, 4.5) m.
    triangle = np.array([[1.0, 2.0, 3.0], [4.0, 2.0, 3.0], [1.0, 8.0, 6.0]])
    vertices = np.repeat(triangle, 2, axis=1)[:, ::2]
    scale = (-1.0, 2.0, 0.0)
    scaled = collision.scaleVertices(vertices, scale)
    explicit = collision.scaleVertices(vertices, (2.0, 4.0, 4.0), scale)
    assert scaled.flags.c_contiguous and explicit.flags.c_contiguous
    assert not np.shares_memory(scaled, explicit)
    np.testing.assert_array_equal(vertices, triangle)
    np.testing.assert_array_equal(scaled, explicit)

    mesh = Mesh(list(scaled), TRIANGLE_FACES)
    np.testing.assert_array_equal(mesh.getVertices(), [[3, 0, 4], [0, 0, 4], [3, 12, 4]])
    np.testing.assert_array_equal(mesh.getFaces(), TRIANGLE_FACES)


def test_strides_and_readonly_views_preserve_coordinate_order() -> None:
    rows = np.array(VERTICES_M)
    # Every layout views the same two independent points, except the repeated row.
    misaligned = np.ndarray(rows.shape, buffer=bytearray(rows.nbytes + 1), offset=1)
    misaligned[:] = rows
    for vertices in (
        np.asfortranarray(rows),
        rows[::-1, ::-1],
        np.broadcast_to(rows[:1], rows.shape),
        misaligned,
    ):
        vertices.setflags(write=False)
        expected = vertices * SCALE
        result = collision.scaleVertices(vertices, ORIGIN_M, SCALE)
        np.testing.assert_array_equal(result, expected)
        assert result.flags.c_contiguous and not np.shares_memory(vertices, result)


@pytest.mark.parametrize("dtype", [np.int64, np.complex128, np.float32])
def test_vertex_dtype_does_not_convert_silently(dtype: type[np.generic]) -> None:
    with pytest.raises(TypeError, match="scaleVertices"):
        vertices = np.array(VERTICES_M, dtype=dtype)
        collision.scaleVertices(vertices, SCALE)  # ty: ignore[invalid-argument-type]


def test_packed_records_need_whole_element_strides() -> None:
    records = np.zeros(2, dtype=[("tag", "u1"), ("xyz", "f8", (3,))])
    vertices = records["xyz"]
    with pytest.raises(TypeError, match="scaleVertices"):
        collision.scaleVertices(vertices, SCALE)
    np.testing.assert_array_equal(collision.scaleVertices(vertices.copy(), SCALE), vertices)


def test_center_and_scale_follow_their_own_strides() -> None:
    center = np.array([4.0, -2.0, 2.0])[::-1]
    scale = np.broadcast_to(np.array([2.0]), (3,))
    vertices = np.array(VERTICES_M)
    np.testing.assert_array_equal(
        collision.scaleVertices(vertices, center, scale), [[0, 6, 2], [8, 14, 10]]
    )


@pytest.mark.parametrize(
    "shapes",
    [
        pytest.param(((3,), (3,)), id="flat-vertex"),
        pytest.param(((2, 2), (3,)), id="missing-coordinate"),
        pytest.param(((0, 2), (3,), (3,)), id="empty-missing-coordinate"),
        pytest.param(((2, 4), (3,), (3,)), id="extra-coordinate"),
        pytest.param(((1, 2, 3), (3,)), id="extra-axis"),
        pytest.param(((2, 3), (2,)), id="short-scale"),
        pytest.param(((2, 3), (4,), (3,)), id="long-center"),
        pytest.param(((2, 3), (3,), (2,)), id="short-scale-explicit-center"),
    ],
)
def test_malformed_dimensions(shapes: tuple[tuple[int, ...], ...]) -> None:
    args = [np.arange(np.prod(shape), dtype=float).reshape(shape) for shape in shapes]
    before = [arg.copy() for arg in args]
    with pytest.raises(TypeError, match="scaleVertices"):
        collision.scaleVertices(*args)
    for arg, original in zip(args, before, strict=True):
        np.testing.assert_array_equal(arg, original)


# About the origin the first x scales to the largest finite float64 and the second overflows.
OVERFLOW_SCALE = (np.finfo(np.float64).max, 1.0, 1.0)
MAX_M = np.finfo(np.float64).max


@pytest.mark.parametrize(
    "inputs",
    [
        pytest.param((EMPTY_M, SCALE), id="empty-centroid"),
        pytest.param(((VERTICES_M[0], (5.0, 6.0, np.nan)), SCALE), id="nan-vertex"),
        pytest.param(((VERTICES_M[0], (5.0, 6.0, np.inf)), ORIGIN_M, SCALE), id="infinite-vertex"),
        pytest.param((EMPTY_M, (np.nan, 0.0, 0.0), SCALE), id="empty-with-nan-center"),
        pytest.param((VERTICES_M, (0.0, np.inf, 0.0), SCALE), id="infinite-center"),
        pytest.param((VERTICES_M, (1.0, 1.0, -np.inf)), id="infinite-scale"),
        pytest.param((VERTICES_M, ORIGIN_M, (1.0, 1.0, np.nan)), id="nan-scale"),
        pytest.param((VERTICES_M, OVERFLOW_SCALE), id="centroid-overflow"),
        pytest.param((VERTICES_M, ORIGIN_M, OVERFLOW_SCALE), id="origin-overflow"),
        pytest.param((((MAX_M, 0, 0), (MAX_M, 1, 0)), SCALE), id="centroid-sum-overflow"),
        pytest.param((((MAX_M, 0, 0),), (-MAX_M, 0, 0), (0, 1, 1)), id="difference-overflow"),
    ],
)
def test_invalid_scaling_raises_before_mutation(inputs: tuple[ArrayLike, ...]) -> None:
    args = [np.array(value) for value in inputs]
    assert issubclass(collision.InvalidVertexScalingError, ValueError)
    with pytest.raises(collision.InvalidVertexScalingError):
        collision.scaleVertices(*args)
    for arg, original in zip(args, inputs, strict=True):
        np.testing.assert_array_equal(arg, original)
