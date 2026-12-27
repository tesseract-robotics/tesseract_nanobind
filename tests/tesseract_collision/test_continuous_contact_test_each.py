"""Independent continuous sweeps against the scalar cast API on every cast backend (#560)."""

import threading

import numpy as np
import pytest

from tesseract_robotics.collision import (
    ContactArrays,
    ContactRequest,
    ContactResultMap,
    ContactResultValidator,
    ContactTestEach,
    ContactTestType,
    ContinuousCollisionType,
    ThreadCountError,
    TransformCountMismatchError,
)
from tesseract_robotics.common import Isometry3d, NotRotationError
from tesseract_robotics.geometry import Sphere

# Two parallel tracks, 2 m apart. Each moving sphere passes 25 mm inside its own obstacle.
# The two mover names sort on opposite sides of the fixed names, exercising both body slots.
MOVERS = ["z_probe", "a_probe"]
TRACK_Y_M = [-1.0, 1.0]
OBSTACLE_RADIUS_M = 0.1
PROBE_RADIUS_M = 0.05
HEIGHT_M = 0.125
THREADS = 4
SWEEPS = ContactTestEach.inline_below + THREADS * ContactTestEach.chunk


@pytest.fixture
def scene(continuous_manager):
    for i, (name, y) in enumerate(zip(MOVERS, TRACK_Y_M, strict=True)):
        fixed = f"obstacle_{i}"
        assert continuous_manager.addCollisionObject(
            fixed, 0, [Sphere(OBSTACLE_RADIUS_M)], [Isometry3d()]
        )
        pose = np.eye(4)
        pose[1, 3] = y
        continuous_manager.setCollisionObjectsTransform(fixed, Isometry3d(pose))
        assert continuous_manager.addCollisionObject(
            name, i + 1, [Sphere(PROBE_RADIUS_M)], [Isometry3d()]
        )
        pose[0, 3] = -2.0
        continuous_manager.setCollisionObjectsTransform(name, Isometry3d(pose))
    continuous_manager.setActiveCollisionObjects(MOVERS)
    continuous_manager.setDefaultCollisionMargin(0.0)
    return continuous_manager


def _poses(x_m):
    """World poses for each row of x positions in metres, one column per moving probe."""
    x_m = np.asarray(x_m)
    poses = np.tile(np.eye(4), (*x_m.shape, 1, 1))
    poses[..., 0, 3] = x_m
    poses[..., 1, 3] = TRACK_Y_M[: x_m.shape[1]]
    poses[..., 2, 3] = HEIGHT_M
    return poses


def _cast(manager, ids, start, end, request):
    manager.setCollisionObjectsTransform(
        ids, [Isometry3d(t) for t in start], [Isometry3d(t) for t in end]
    )
    results = ContactResultMap()
    manager.contactTest(results, request)
    return results.to_arrays()


def _names(arrays, row):
    return [arrays.links[i].name() for i in arrays.link_index[row]]


def _assert_sweep(arrays, begin, end, scalar):
    """One contact per pair here. Read the scalar slots by name, independently of cast order."""
    assert end - begin == len(scalar.distance)
    by_pair = {tuple(sorted(_names(scalar, i))): i for i in range(len(scalar.distance))}
    assert [tuple(_names(arrays, r)) for r in range(begin, end)] == sorted(by_pair)
    for row in range(begin, end):
        pair = _names(arrays, row)
        i = by_pair[tuple(pair)]
        slots = [_names(scalar, i).index(name) for name in pair]
        assert arrays.distance[row] == scalar.distance[i]
        assert arrays.single_contact_point[row] == scalar.single_contact_point[i]
        normal = scalar.normal[i] if slots[0] == 0 else -scalar.normal[i]
        np.testing.assert_array_equal(arrays.normal[row], normal)
        for field in (
            "type_id",
            "shape_id",
            "subshape_id",
            "nearest_points",
            "nearest_points_local",
            "transform",
            "cc_time",
            "cc_type",
            "cc_transform",
        ):
            np.testing.assert_array_equal(
                getattr(arrays, field)[row], getattr(scalar, field)[i, slots], err_msg=field
            )


@pytest.mark.parametrize("threads", [None, 1, THREADS])
@pytest.mark.parametrize("kind", [ContactTestType.ALL, ContactTestType.CLOSEST])
def test_sweeps_match_scalar_casts(scene, threads, kind):
    # Vary direction, contact time and count (0, 1, 2) across chunk boundaries.
    rng = np.random.default_rng(560)
    starts = _poses(rng.uniform(-2.0, -0.5, (SWEEPS, len(MOVERS))))
    ends = _poses(rng.uniform(0.5, 2.0, (SWEEPS, len(MOVERS))))
    ends[::2, 0, 0, 3] *= -1
    starts[::3, 1, 0, 3] *= -1
    starts[1::3, 1], ends[1::3, 1] = ends[1::3, 1].copy(), starts[1::3, 1].copy()
    request = ContactRequest(kind)
    before = [scene.getCollisionObjectsTransform(name).matrix for name in MOVERS]
    arrays, offsets = scene.contactTest_each(MOVERS, starts, ends, request, threads=threads)
    assert isinstance(arrays, ContactArrays)
    assert offsets.dtype == np.int64 and offsets.shape == (SWEEPS + 1,)
    assert offsets[0] == 0 and offsets[-1] == len(arrays.distance)
    assert set(np.diff(offsets)) == {0, 1, 2}
    for name, pose in zip(MOVERS, before, strict=True):
        np.testing.assert_array_equal(scene.getCollisionObjectsTransform(name).matrix, pose)
    # Match the workers' initial broad phase. Even a scalar Bullet BVH cast can pick a
    # different witness on the original tree than on a fresh clone of the same scene.
    reference = scene.clone()
    for i in range(SWEEPS):
        scalar = _cast(reference, MOVERS, starts[i], ends[i], request)
        _assert_sweep(arrays, offsets[i], offsets[i + 1], scalar)


def test_only_supplied_edges_are_cast(scene):
    # First two edges are free. Only their missing connector, explicitly supplied last, hits.
    ids = MOVERS[:1]
    starts = _poses([[-2.0], [1.0], [-1.0]])
    ends = _poses([[-1.0], [2.0], [1.0]])
    request = ContactRequest(ContactTestType.FIRST)
    for pose in (starts[-1], ends[-1]):
        assert len(_cast(scene, ids, pose, pose, request).distance) == 0
    crossing = _cast(scene, ids, starts[-1], ends[-1], request)
    assert len(crossing.distance) == 1
    arrays, offsets = scene.contactTest_each(ids, starts, ends, request)
    np.testing.assert_array_equal(offsets, [0, 0, 0, 1])
    assert arrays.distance[0] == crossing.distance[0] < 0
    assert _names(arrays, 0) == ["obstacle_0", ids[0]]
    assert arrays.cc_type[0, 1] == ContinuousCollisionType.CCType_Between.value
    assert 0 < arrays.cc_time[0, 1] < 1
    np.testing.assert_array_equal(arrays.transform[0, 1], starts[-1, 0])
    np.testing.assert_array_equal(arrays.cc_transform[0, 1], ends[-1, 0])


def test_two_moving_bodies(continuous_manager):
    # Two probes close to a 2 cm gap, then part. The 3 cm margin reports both sweeps.
    for i, name in enumerate(MOVERS):
        assert continuous_manager.addCollisionObject(
            name, i, [Sphere(PROBE_RADIUS_M)], [Isometry3d()]
        )
    continuous_manager.setActiveCollisionObjects(MOVERS)
    continuous_manager.setDefaultCollisionMargin(0.03)
    starts = _poses([[-1.0, 1.0], [-0.06, 0.06]])
    starts[..., 1, 3] = 0.0
    ends = starts[::-1]
    request = ContactRequest(ContactTestType.ALL)
    arrays, offsets = continuous_manager.contactTest_each(MOVERS, starts, ends, request)
    np.testing.assert_array_equal(offsets, [0, 1, 2])
    assert np.all(arrays.cc_type != ContinuousCollisionType.CCType_None.value)
    for i in range(len(starts)):
        scalar = _cast(continuous_manager, MOVERS, starts[i], ends[i], request)
        _assert_sweep(arrays, offsets[i], offsets[i + 1], scalar)


def test_sweep_workers_honor_the_request(scene):
    workers = set()

    class RejectAll(ContactResultValidator):
        def __call__(self, result):
            workers.add(threading.get_ident())
            return False

    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = RejectAll()
    starts = _poses([[-1.0]] * SWEEPS)
    ends = _poses([[1.0]] * SWEEPS)
    arrays, offsets = scene.contactTest_each(MOVERS[:1], starts, ends, request, threads=THREADS)
    assert workers and threading.get_ident() not in workers
    assert len(arrays.distance) == 0
    np.testing.assert_array_equal(offsets, np.zeros(SWEEPS + 1, dtype=np.int64))


def test_empty_batch(scene):
    empty = np.empty((0, len(MOVERS), 4, 4))
    arrays, offsets = scene.contactTest_each(
        MOVERS, empty, empty, ContactRequest(), threads=THREADS
    )
    np.testing.assert_array_equal(offsets, [0])
    assert arrays.links == () and arrays.distance.shape == (0,)
    assert arrays.cc_type.shape == arrays.cc_time.shape == (0, 2)
    assert arrays.cc_transform.shape == (0, 2, 4, 4)


def test_validate_both_endpoints_before_any_query(scene):
    class UnexpectedQuery(ContactResultValidator):
        def __call__(self, result):
            raise AssertionError("query before all sweeps were validated")

    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = UnexpectedQuery()
    starts = _poses([[-1.0, -1.0]] * SWEEPS)
    ends = _poses([[1.0, 1.0]] * SWEEPS)
    for start, end in ((starts, ends[:-1]), (starts[:, :1], ends), (starts, ends[:, :1])):
        with pytest.raises(TransformCountMismatchError):
            scene.contactTest_each(MOVERS, start, end, request)
    with pytest.raises(ThreadCountError):
        scene.contactTest_each(MOVERS, starts, ends, request, threads=0)
    for label, poses in (("starts", starts), ("ends", ends)):
        poses[-1, 1, 3, 3] = 0.0
        with pytest.raises(NotRotationError, match=rf"{label}\[{SWEEPS - 1}, 1\]"):
            scene.contactTest_each(MOVERS, starts, ends, request, threads=THREADS)
        poses[-1, 1, 3, 3] = 1.0
