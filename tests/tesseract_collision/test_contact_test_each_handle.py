"""ContactTestEach: the persistent contactTest_each handle, against the Python loop.

A handle is bound to one manager. It owns a worker pool and one clone of the manager per worker,
kept between calls, and re-reads the manager at every call: a change the clones lack (objects,
geometry, enabled flags, the active set, margins, the validator) rebuilds them, and a pose change
is applied to them. Every test runs once per discrete backend (tests/contact_manager_backends.py);
the reference is the per-configuration loop of test_contact_test_each.py.
"""

import gc
import os
import threading
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultValidator,
    ContactTestEach,
    ContactTestType,
    ThreadCountError,
    TransformCountMismatchError,
)
from tesseract_robotics.common import (
    ACMContactAllowedValidator,
    AllowedCollisionMatrix,
    CollisionMarginData,
    Isometry3d,
)
from tesseract_robotics.geometry import Box, Sphere, createMeshFromPath

from .test_contact_test_each import (
    CONFIGS,
    MARGIN_M,
    MOVING,
    TEST_TYPES,
    _assert_matches_loop,
    _configurations,
    _float_tolerance,
    _loop,
    _pose_matrix,
    _scene,
)

# Configurations of the large batch, and how many of them are checked against the loop (evenly
# spaced, first and last included): the loop costs a Python round trip per configuration.
LARGE_M = 20_000
LARGE_SAMPLE = 200
# Python threads calling handles at once, and the configurations each one sends.
CALLERS = 6
CALLER_CONFIGS = 64
# Configurations of the scratch-growth check at several workers, and the bound on the growths
# of one call: a per-worker buffer grows geometrically, so a worker grows each of its buffers
# O(log rows) times; one allocation per configuration would give at least LARGE_GROWTH_M.
LARGE_GROWTH_M = 4000
MAX_GROWTHS_PER_WORKER = 64
# The validator call that raises in the error-recovery test: the calls before it accept a pair,
# so a worker holds contacts in its ContactResultMap when the error unwinds its query.
VALIDATOR_RAISES_ON_CALL = 3


@pytest.fixture
def scene(discrete_manager):
    return _scene(discrete_manager)


def _same_result(a, b, tolerance):
    """Two (arrays, offsets) results are the same rows: ids exact, distance, normal and nearest
    points within the backend's `tolerance` (_float_tolerance)."""
    (arrays_a, offsets_a), (arrays_b, offsets_b) = a, b
    if not np.array_equal(offsets_a, offsets_b) or arrays_a.links != arrays_b.links:
        return False
    return all(
        np.array_equal(getattr(arrays_a, f), getattr(arrays_b, f))
        for f in ("link_index", "shape_id", "subshape_id")
    ) and all(
        np.allclose(getattr(arrays_a, f), getattr(arrays_b, f), rtol=0.0, atol=tolerance[f])
        for f in ("distance", "normal", "nearest_points")
    )


@pytest.mark.parametrize("test_type", TEST_TYPES, ids=lambda t: t.name)
@pytest.mark.parametrize("threads", [1, 3, 8])
@pytest.mark.parametrize("full", [False, True], ids=["lean", "full"])
def test_matches_the_per_configuration_loop(scene, test_type, threads, full):
    poses = _configurations(CONFIGS)
    request = ContactRequest(test_type)
    handle = ContactTestEach(scene, threads=threads)
    reference = _loop(scene.clone(), MOVING, poses, request)
    for _ in range(2):  # the second call runs on the kept clones
        arrays, offsets = handle.run(list(MOVING), poses, request, full=full)
        assert offsets[-1] > 0
        _assert_matches_loop(arrays, offsets, reference)


def test_the_free_method_and_the_handle_agree(scene):
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    free = scene.contactTest_each(list(MOVING), poses, request, threads=4, full=True)
    handle = ContactTestEach(scene, threads=4).run(list(MOVING), poses, request, full=True)
    assert _same_result(free, handle, _float_tolerance(scene))


def test_clones_are_kept_between_calls(scene):
    handle = ContactTestEach(scene, threads=4)
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    handle.run(list(MOVING), poses, request)
    assert handle._stats()["clones_built"] == 4
    for _ in range(3):
        handle.run(list(MOVING), poses, request)
    stats = handle._stats()
    assert stats["clones_built"] == 4
    assert stats["clones_live"] == 4


@pytest.mark.parametrize(
    ("count", "lanes"),
    [
        (0, 0),  # an empty batch clones nothing
        (ContactTestEach.inline_below - 1, 1),  # inline: the calling thread's lane
        (ContactTestEach.inline_below, ContactTestEach.inline_below // ContactTestEach.chunk),
    ],
    ids=["empty", "inline", "parallel"],
)
def test_a_call_clones_once_for_each_lane_that_can_get_work(scene, count, lanes):
    """The clones are built before the lanes start, one per lane that can claim a chunk.

    Twice as many threads as chunks: whichever lanes the scheduler wakes, exactly one clone per
    chunk is built, on the calling thread; no lane clones once the batch runs.
    """
    handle = ContactTestEach(
        scene, threads=2 * ContactTestEach.inline_below // ContactTestEach.chunk
    )
    poses = _configurations(count)
    request = ContactRequest(ContactTestType.ALL)
    handle.run(list(MOVING), poses, request)
    stats = handle._stats()
    assert stats["clones_built"] == lanes
    assert stats["clones_live"] == lanes
    assert stats["workers_used"] <= lanes
    assert (stats["clone_ns"] > 0) == (lanes > 0)
    handle.run(list(MOVING), poses, request)
    assert handle._stats()["clones_built"] == lanes
    assert handle._stats()["clone_ns"] == 0, "a warm call built a clone"


@pytest.mark.parametrize("guided", [False, True], ids=["dynamic", "guided"])
def test_largest_chunk_still_claims_the_whole_batch(scene, guided):
    """The largest size_t chunk needs one lane, even at the first parallel batch size."""
    poses = _configurations(ContactTestEach.inline_below)
    request = ContactRequest(ContactTestType.ALL)
    handle = ContactTestEach(scene, threads=2)
    handle._set_schedule(guided=guided, chunk=int(np.iinfo(np.uintp).max))
    arrays, offsets = handle.run(list(MOVING), poses, request)
    _assert_matches_loop(arrays, offsets, _loop(scene.clone(), MOVING, poses, request))
    assert handle._stats()["clones_built"] == 1


def _add_object(manager):
    assert manager.addCollisionObject("added", 20, [Box(0.6, 0.6, 0.6)], [Isometry3d()])


def _remove_object(manager):
    assert manager.removeCollisionObject("fixed_0")


def _disable_object(manager):
    assert manager.disableCollisionObject("fixed_1")


def _enable_object(manager):
    # disabled before the handle is built (see _BEFORE), enabled after
    assert manager.enableCollisionObject("fixed_1")


def _margins(manager):
    manager.setCollisionMarginData(CollisionMarginData(2.0 * MARGIN_M))


def _pair_margin(manager):
    for name in manager.getCollisionObjects():
        if name.name() not in MOVING:
            manager.setCollisionMarginPair("mover_a", name.name(), 3.0 * MARGIN_M)


def _active_set(manager):
    manager.setActiveCollisionObjects(["mover_a", "mover_b"])


def _replace_geometry(manager):
    assert manager.removeCollisionObject("fixed_1")
    assert manager.addCollisionObject("fixed_1", 11, [Sphere(0.3)], [Isometry3d()])
    manager.setCollisionObjectsTransform("fixed_1", Isometry3d(_pose_matrix([-0.35, 0.1, 0.0])))


def _move_a_fixed_object(manager):
    manager.setCollisionObjectsTransform("fixed_2", Isometry3d(_pose_matrix([0.0, 0.0, 0.0])))


def _validator(manager):
    acm = AllowedCollisionMatrix()
    for name in manager.getCollisionObjects():
        if name.name() != "mover_c":
            acm.addAllowedCollision("mover_c", name.name(), "test")
    manager.setContactAllowedValidator(ACMContactAllowedValidator(acm))


# what changes the manager, and whether the handle rebuilds its clones for it (False: the poses
# are applied to the clones it has)
CHANGES = [
    (_add_object, True),
    (_remove_object, True),
    (_disable_object, True),
    (_enable_object, True),
    (_margins, True),
    (_pair_margin, True),
    (_active_set, True),
    (_replace_geometry, True),
    (_validator, True),
    (_move_a_fixed_object, False),
]
_BEFORE = {_enable_object: lambda manager: manager.disableCollisionObject("fixed_1")}


@pytest.mark.parametrize(("change", "rebuilds"), CHANGES, ids=lambda c: getattr(c, "__name__", ""))
def test_a_change_to_the_manager_reaches_the_handle(scene, change, rebuilds):
    """The handle's next call sees the change, as the loop on the changed manager does."""
    if change in _BEFORE:
        _BEFORE[change](scene)
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    handle = ContactTestEach(scene, threads=3)
    before = handle.run(list(MOVING), poses, request)
    built = handle._stats()["clones_built"]
    change(scene)
    after = handle.run(list(MOVING), poses, request)
    assert not _same_result(before, after, _float_tolerance(scene)), (
        "the change must change the result"
    )
    _assert_matches_loop(*after, _loop(scene.clone(), MOVING, poses, request))
    if rebuilds:
        assert handle._stats()["clones_built"] > built
    else:
        assert handle._stats()["clones_built"] <= 3


# [m] A margin change far below CollisionMarginData::operator=='s tolerance (1e-5, relative and
# absolute, in tesseract common): the handle compares margins exactly, so it still rebuilds.
TINY_MARGIN_STEP_M = 1e-9


@pytest.mark.parametrize(
    "change",
    [
        lambda m: m.setDefaultCollisionMargin(MARGIN_M + TINY_MARGIN_STEP_M),
        lambda m: m.setCollisionMarginPair("mover_a", "fixed_0", MARGIN_M + TINY_MARGIN_STEP_M),
    ],
    ids=["default", "pair"],
)
def test_a_margin_change_below_the_upstream_tolerance_rebuilds(scene, change):
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    handle = ContactTestEach(scene, threads=2)
    handle.run(list(MOVING), poses, request)
    built = handle._stats()["clones_built"]
    change(scene)
    after = handle.run(list(MOVING), poses, request)
    assert handle._stats()["clones_built"] > built
    _assert_matches_loop(*after, _loop(scene.clone(), MOVING, poses, request))


def test_other_ids_find_the_previous_ids_at_the_managers_poses(scene):
    """Objects moved by one call and not by the next stand at the manager's poses again."""
    handle = ContactTestEach(scene, threads=1)
    near = _configurations(CONFIGS)[:-2]  # every configuration within the spread
    request = ContactRequest(ContactTestType.ALL)
    handle.run(list(MOVING), near, request)
    only_a = np.ascontiguousarray(near[:, :1])
    arrays, offsets = handle.run(["mover_a"], only_a, request)
    _assert_matches_loop(arrays, offsets, _loop(scene.clone(), ["mover_a"], only_a, request))
    assert "mover_b" not in {link.name() for link in arrays.links}  # at its start, far apart


def test_concurrent_callers_on_one_and_several_handles(scene):
    """Python threads calling the same handle and others at once each get their own result."""
    request = ContactRequest(ContactTestType.ALL)
    shared = ContactTestEach(scene, threads=3)
    own = [ContactTestEach(scene, threads=2) for _ in range(2)]
    batches = [_configurations(CALLER_CONFIGS, seed=100 + c) for c in range(CALLERS)]
    expected = [
        scene.contactTest_each(list(MOVING), b, request, threads=1, full=True) for b in batches
    ]
    handles = [shared] * (CALLERS - len(own)) + own
    start = threading.Barrier(CALLERS)

    def call(c):
        start.wait()
        return [handles[c].run(list(MOVING), batches[c], request, full=True) for _ in range(3)]

    with ThreadPoolExecutor(CALLERS) as pool:
        results = list(pool.map(call, range(CALLERS)))
    tolerance = _float_tolerance(scene)
    for c, runs in enumerate(results):
        for got in runs:
            assert _same_result(got, expected[c], tolerance), f"caller {c}"


def test_concurrent_free_calls_on_one_manager(scene):
    """Python threads calling contactTest_each on one manager at once, each cloning it."""
    request = ContactRequest(ContactTestType.ALL)
    batches = [_configurations(CALLER_CONFIGS * 4, seed=200 + c) for c in range(CALLERS)]
    expected = [
        scene.contactTest_each(list(MOVING), b, request, threads=1, full=True) for b in batches
    ]
    start = threading.Barrier(CALLERS)

    def call(c):
        start.wait()
        return [
            scene.contactTest_each(list(MOVING), batches[c], request, threads=3, full=True)
            for _ in range(3)
        ]

    with ThreadPoolExecutor(CALLERS) as pool:
        results = list(pool.map(call, range(CALLERS)))
    tolerance = _float_tolerance(scene)
    for c, runs in enumerate(results):
        for got in runs:
            assert _same_result(got, expected[c], tolerance), f"caller {c}"


class _RecordThreads(ContactResultValidator):
    """Accepts every contact and records the thread that judged it."""

    def __init__(self):
        super().__init__()
        self.threads = set()
        self.native_ids = set()  # kernel thread ids: not reused while the process lives (macOS)

    def __call__(self, result):
        self.threads.add(threading.get_ident())
        self.native_ids.add(threading.get_native_id())
        return True


def _usable_cpus():
    """The CPUs this process may run on: its affinity mask where the platform has one."""
    if hasattr(os, "sched_getaffinity"):
        return len(os.sched_getaffinity(0))
    return os.cpu_count()


def test_the_default_thread_count_is_the_usable_cpus_and_is_used(scene):
    handle = ContactTestEach(scene)
    assert handle.threads == _usable_cpus()
    recorder = _RecordThreads()
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = recorder
    poses = _configurations(2000)
    arrays, offsets = handle.run(list(MOVING), poses, request)
    stats = handle._stats()
    assert offsets[-1] > 0
    if handle.threads > 1:
        assert threading.get_ident() not in recorder.threads  # the caller only waits
        assert 2 <= len(recorder.threads) <= stats["workers_used"] <= handle.threads
    else:  # one usable CPU: one worker, and it runs inline on the caller
        assert recorder.threads == {threading.get_ident()}
        assert stats["workers_used"] == 1


@pytest.mark.parametrize("guided", [False, True], ids=["dynamic", "guided"])
def test_two_chunks_reach_two_workers_on_a_cold_and_a_warm_handle(scene, guided):
    """Even a fast worker cannot claim both chunks before its peer starts."""
    handle = ContactTestEach(scene, threads=2)
    chunk = ContactTestEach.inline_below // handle.threads
    handle._set_schedule(guided=guided, chunk=chunk)
    poses = _configurations(ContactTestEach.inline_below)
    request = ContactRequest(ContactTestType.ALL)
    for call in ("cold", "warm"):
        recorder = _RecordThreads()
        request.is_valid = recorder
        _, offsets = handle.run(list(MOVING), poses, request)
        assert 0 < offsets[chunk] < offsets[-1], "both chunks must trigger the validator"
        assert len(recorder.native_ids) == handle.threads, call


def test_one_shot_with_one_worker_runs_on_the_caller(scene):
    recorder = _RecordThreads()
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = recorder
    _, offsets = scene.contactTest_each(list(MOVING), _configurations(200), request, threads=1)
    assert offsets[-1] > 0
    assert recorder.threads == {threading.get_ident()}


def test_a_large_batch_matches_the_loop_on_a_sample(scene):
    poses = _configurations(LARGE_M, seed=11)
    request = ContactRequest(ContactTestType.ALL)
    arrays, offsets = ContactTestEach(scene).run(list(MOVING), poses, request)
    assert offsets.shape == (LARGE_M + 1,)
    assert np.all(np.diff(offsets) >= 0)
    assert offsets[-1] == arrays.distance.shape[0]
    sample = np.unique(np.linspace(0, LARGE_M - 1, LARGE_SAMPLE).astype(int))
    reference = _loop(scene.clone(), MOVING, poses[sample], request)
    sampled = scene.contactTest_each(list(MOVING), poses[sample], request)
    _assert_matches_loop(*sampled, reference)
    for i, m in enumerate(sample):
        got = slice(int(offsets[m]), int(offsets[m + 1]))
        want = slice(int(sampled[1][i]), int(sampled[1][i + 1]))
        assert [arrays.links[j].name() for j in arrays.link_index[got].ravel()] == [
            sampled[0].links[j].name() for j in sampled[0].link_index[want].ravel()
        ], f"configuration {m}"
        # FCL does not reproduce its own floats (_float_tolerance); Bullet and Coal do
        np.testing.assert_allclose(
            arrays.distance[got],
            sampled[0].distance[want],
            rtol=0.0,
            atol=_float_tolerance(scene)["distance"],
            err_msg=f"configuration {m}",
        )


def _mesh(path, scale):
    (mesh,) = createMeshFromPath(str(get_tesseract_support_path() / "meshes" / path), scale)
    return mesh


def _mesh_scene(manager):
    """The scene of _scene with every body a triangle mesh."""
    sphere = "sphere_p25m.ply"  # radius 0.25 m
    box = "box_2m.ply"  # 2 m cube
    assert manager.addCollisionObject(
        "mover_a",
        1,
        [_mesh(box, [0.05, 0.05, 0.05]), _mesh(sphere, [0.16, 0.16, 0.16])],
        [Isometry3d(), Isometry3d(_pose_matrix([0, 0, 0.1]))],
    )
    assert manager.addCollisionObject(
        "mover_b", 2, [_mesh(box, [0.02, 0.02, 0.15])], [Isometry3d()]
    )
    assert manager.addCollisionObject(
        "mover_c", 3, [_mesh(sphere, [0.24, 0.24, 0.24])], [Isometry3d()]
    )
    fixed = [
        _mesh(box, [0.1, 0.1, 0.1]),
        _mesh(sphere, [0.4, 0.4, 0.4]),
        _mesh(box, [0.025, 0.025, 0.15]),
        _mesh(box, [0.15, 0.025, 0.05]),
    ]
    for i, shape in enumerate(fixed):
        name = f"fixed_{i}"
        assert manager.addCollisionObject(name, 10 + i, [shape], [Isometry3d()])
        manager.setCollisionObjectsTransform(
            name, Isometry3d(_pose_matrix([0.3 * i - 0.45, 0.1 * (i % 3), 0.0], 0.3 * i))
        )
    for k, name in enumerate(MOVING):
        manager.setCollisionObjectsTransform(name, Isometry3d(_pose_matrix([0.5 * k, -1.0, 0.0])))
    manager.setActiveCollisionObjects(list(MOVING))
    manager.setCollisionMarginData(CollisionMarginData(MARGIN_M))
    return manager


@pytest.mark.parametrize("test_type", TEST_TYPES, ids=lambda t: t.name)
def test_a_mesh_scene_matches_the_loop(discrete_manager, test_type):
    manager = _mesh_scene(discrete_manager)
    poses = _configurations(CONFIGS, seed=5)
    request = ContactRequest(test_type)
    reference = _loop(manager.clone(), MOVING, poses, request)
    handle = ContactTestEach(manager, threads=4)
    for _ in range(2):
        arrays, offsets = handle.run(list(MOVING), poses, request)
        assert offsets[-1] > 0
        assert np.any(np.diff(offsets) == 0)
        _assert_matches_loop(arrays, offsets, reference)
    _assert_matches_loop(
        *manager.contactTest_each(list(MOVING), poses, request, threads=4), reference
    )


def test_a_warm_call_grows_no_scratch(scene):
    """One worker, the same batch again: no buffer of the per-configuration loop grows."""
    handle = ContactTestEach(scene, threads=1)
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    handle.run(list(MOVING), poses, request)
    assert handle._stats()["scratch_growths"] > 0
    handle.run(list(MOVING), poses, request)
    assert handle._stats()["scratch_growths"] == 0


def test_a_worker_past_the_retained_rows_frees_them_after_the_call(scene):
    """A worker that held more than retained_rows rows in a call keeps no capacity: the same
    batch again grows the scratch anew, where a smaller one would grow nothing."""
    request = ContactRequest(ContactTestType.ALL)
    near = _configurations(CONFIGS)[:-2]  # the last two are contact-free
    rows = ContactTestEach(scene, threads=1).run(list(MOVING), near, request)[1][-1]
    handle = ContactTestEach(scene, threads=1, retained_rows=rows)
    poses = np.ascontiguousarray(np.tile(near, (2, 1, 1, 1)))
    handle.run(list(MOVING), poses, request)
    handle.run(list(MOVING), poses, request)
    assert handle._stats()["scratch_growths"] > 0


def _rows_capacity(counts):
    """The capacity of a worker's rows buffer after appending `counts`, grown as
    Engine::reserve_counted grows it: to the size needed, or twice the capacity if larger."""
    capacity = size = 0
    for count in counts:
        size += int(count)
        if capacity < size:
            capacity = max(size, 2 * capacity)
    return capacity


def test_a_worker_below_the_retained_rows_keeps_them_warm(scene):
    """About 40,000 rows on one worker, below the default bound but with a capacity above it
    after geometric growth: the worker keeps its buffers, and the next call grows nothing."""
    handle = ContactTestEach(scene, threads=1)
    bound = handle.retained_rows
    request = ContactRequest(ContactTestType.ALL)
    near = _configurations(CONFIGS)[:-2]  # the last two are contact-free
    counts = np.diff(ContactTestEach(scene, threads=1).run(list(MOVING), near, request)[1])
    # a rotation (it sets the first count, from which the capacity doubles) and a tiling that
    # hold more than half the bound and grow the capacity past it
    found = next(
        (
            (i, r)
            for i in range(len(counts))
            for r in range(bound // (2 * counts.sum()) + 1, bound // counts.sum() + 1)
            if bound // 2 < r * counts.sum()
            and _rows_capacity(np.tile(np.roll(counts, -i), r)) > bound
        ),
        None,
    )
    assert found is not None, (
        f"no rotation and tiling of the counts {counts.tolist()} hold more than half of "
        f"retained_rows={bound} and grow the capacity past it: change the scene or the bound"
    )
    rotation, repeats = found
    poses = np.ascontiguousarray(np.tile(np.roll(near, -rotation, axis=0), (repeats, 1, 1, 1)))
    _, offsets = handle.run(list(MOVING), poses, request)
    assert bound // 2 < offsets[-1] <= bound
    handle.run(list(MOVING), poses, request)
    assert handle._stats()["scratch_growths"] == 0


def test_retained_rows_defaults_to_2_16_and_0_keeps_nothing(scene):
    assert ContactTestEach(scene, threads=1).retained_rows == 1 << 16
    handle = ContactTestEach(scene, threads=1, retained_rows=0)
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    handle.run(list(MOVING), poses, request)
    handle.run(list(MOVING), poses, request)
    assert handle._stats()["scratch_growths"] > 0


def test_scratch_growth_does_not_scale_with_the_batch(scene):
    handle = ContactTestEach(scene, threads=4)
    poses = _configurations(LARGE_GROWTH_M, seed=3)
    _, offsets = handle.run(list(MOVING), poses, ContactRequest(ContactTestType.ALL))
    stats = handle._stats()
    bound = MAX_GROWTHS_PER_WORKER * stats["workers_used"]
    # one allocation per row or configuration would exceed the bound tenfold
    assert offsets[-1] > 10 * bound
    assert 0 < stats["scratch_growths"] <= bound


def test_the_chunk_is_8_to_16_configurations():
    assert 8 <= ContactTestEach.chunk <= 16


def test_the_tests_batch_runs_on_the_pool():
    assert CONFIGS >= ContactTestEach.inline_below


def test_a_small_batch_runs_on_the_caller_and_starts_no_pool(scene):
    recorder = _RecordThreads()
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = recorder
    handle = ContactTestEach(scene, threads=4)
    poses = _configurations(ContactTestEach.inline_below - 1)
    small = handle.run(list(MOVING), poses, request, full=True)
    assert small[1][-1] > 0
    assert recorder.threads == {threading.get_ident()}
    assert not handle._stats()["pool_started"]
    assert handle._stats()["workers_used"] == 1
    _assert_matches_loop(*small, _loop(scene.clone(), MOVING, poses, request))


def test_inline_and_pool_give_the_same_rows(scene):
    """The last inline batch and the first pooled one: the same rows for their common part."""
    request = ContactRequest(ContactTestType.ALL)
    handle = ContactTestEach(scene, threads=4)
    n = ContactTestEach.inline_below
    poses = _configurations(n, seed=21)
    inline = handle.run(list(MOVING), poses[: n - 1], request, full=True)
    assert not handle._stats()["pool_started"]
    pooled = handle.run(list(MOVING), poses, request, full=True)
    assert handle._stats()["pool_started"]
    rows = int(inline[1][-1])
    np.testing.assert_array_equal(pooled[1][:n], inline[1])
    for field in ("link_index", "shape_id", "subshape_id", "distance", "normal", "nearest_points"):
        a = getattr(inline[0], field)
        b = getattr(pooled[0], field)[:rows]
        if field == "link_index":
            a = [[inline[0].links[j].name() for j in row] for row in a]
            b = [[pooled[0].links[j].name() for j in row] for row in b]
            assert a == b
        else:
            np.testing.assert_array_equal(a, b, err_msg=field)


def test_one_thread_never_starts_a_pool(scene):
    handle = ContactTestEach(scene, threads=1)
    handle.run(list(MOVING), _configurations(4 * ContactTestEach.inline_below), ContactRequest())
    assert not handle._stats()["pool_started"]


def test_the_handle_keeps_its_manager_alive(discrete_manager):
    manager = _scene(discrete_manager)
    handle = ContactTestEach(manager, threads=2)
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    want = handle.run(list(MOVING), poses, request)
    tolerance = _float_tolerance(manager)
    del manager, discrete_manager
    gc.collect()
    assert _same_result(handle.run(list(MOVING), poses, request), want, tolerance)


@pytest.mark.parametrize("threads", [0, -2, 1025, 100_000])
def test_thread_count_outside_1_to_1024_is_refused(scene, threads):
    with pytest.raises(ThreadCountError, match="threads must be 1 to 1024"):
        ContactTestEach(scene, threads=threads)


def test_id_count_must_match_axis_1(scene):
    with pytest.raises(TransformCountMismatchError, match="2 ids but 3 transforms"):
        ContactTestEach(scene, threads=1).run(
            ["mover_a", "mover_b"], _configurations(4), ContactRequest()
        )


class _RaiseOnCall(ContactResultValidator):
    """Accepts every pair until its `n`-th call, and raises there and after."""

    def __init__(self, n):
        super().__init__()
        self.n = n
        self.calls = 0

    def __call__(self, result):
        self.calls += 1
        if self.calls >= self.n:
            raise ValueError("validator rejected after accepting")
        return True


@pytest.mark.parametrize("threads", [1, 4])
def test_a_validator_error_after_accepted_pairs_leaves_no_rows_behind(scene, threads):
    """The contacts a worker had found when the error unwound its query reach no later call."""
    handle = ContactTestEach(scene, threads=threads)
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = _RaiseOnCall(VALIDATOR_RAISES_ON_CALL)
    poses = _configurations(CONFIGS)
    with pytest.raises(ValueError, match="validator rejected after accepting"):
        handle.run(list(MOVING), poses, request)
    plain = ContactRequest(ContactTestType.ALL)
    reference = _loop(scene.clone(), MOVING, poses, plain)
    for _ in range(2):
        _assert_matches_loop(*handle.run(list(MOVING), poses, plain), reference)


def test_a_python_validator_error_leaves_the_handle_usable(scene):
    class Raising(ContactResultValidator):
        def __call__(self, result):
            raise ValueError("validator rejected loudly")

    handle = ContactTestEach(scene, threads=4)
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = Raising()
    poses = _configurations(CONFIGS)
    with pytest.raises(ValueError, match="validator rejected loudly"):
        handle.run(list(MOVING), poses, request)
    _assert_matches_loop(
        *handle.run(list(MOVING), poses, ContactRequest(ContactTestType.ALL)),
        _loop(scene.clone(), MOVING, poses, ContactRequest(ContactTestType.ALL)),
    )


# Claim policies the determinism test runs under: (guided, chunk).
SCHEDULES = ((False, 1), (False, 16), (True, 8))
# Calls on one handle per thread count and schedule in the determinism test.
REPEATS = 3


def _exact_fields(arrays):
    return {
        f: np.asarray(getattr(arrays, f)).copy()
        for f in (
            "distance",
            "normal",
            "nearest_points",
            "nearest_points_local",
            "transform",
            "type_id",
            "shape_id",
            "subshape_id",
            "single_contact_point",
            "cc_time",
            "cc_type",
            "cc_transform",
            "link_index",
        )
    }


def test_the_result_is_bit_identical_across_threads_schedules_and_calls(scene):
    """Threads 1, 2, 8 and every usable CPU, three claim policies, three calls each: one result.

    On Bullet and Coal every field bit for bit, and equal to the loop of M contactTest calls
    bit for bit. FCL does not reproduce its own floats between two clones
    (test_contact_test_each.test_fcl_loop_spread_is_bounded); there the floats are left to
    test_threads_do_not_change_the_result and only offsets, links and integer fields are exact.
    """
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    fcl = scene.getName().startswith("FCL")
    want_arrays, want_offsets = ContactTestEach(scene, threads=1).run(
        list(MOVING), poses, request, full=True
    )
    want = _exact_fields(want_arrays)
    if not fcl:
        loop = _loop(scene.clone(), MOVING, poses, request)
        for m, rows in enumerate(loop):
            span = slice(int(want_offsets[m]), int(want_offsets[m + 1]))
            names = [
                (want_arrays.links[i].name(), want_arrays.links[j].name())
                for i, j in want_arrays.link_index[span]
            ]
            assert names == rows["pairs"], f"configuration {m}"
            for field in ("distance", "normal", "nearest_points", "nearest_points_local"):
                np.testing.assert_array_equal(
                    want[field][span], rows[field], err_msg=f"{field}, configuration {m}"
                )
    exact = (
        ("type_id", "shape_id", "subshape_id", "single_contact_point", "cc_type", "link_index")
        if fcl
        else tuple(want)
    )
    for threads in sorted({1, 2, 8, _usable_cpus()}):
        handle = ContactTestEach(scene, threads=threads)
        for guided, chunk in SCHEDULES:
            handle._set_schedule(guided=guided, chunk=chunk)
            for call in range(REPEATS):
                arrays, offsets = handle.run(list(MOVING), poses, request, full=True)
                where = f"threads={threads}, guided={guided}, chunk={chunk}, call {call}"
                np.testing.assert_array_equal(offsets, want_offsets, err_msg=where)
                assert arrays.links == want_arrays.links, where
                got = _exact_fields(arrays)
                for field in exact:
                    if fcl and field != "link_index":
                        continue  # FCL rows of one group may swap: see the docstring
                    np.testing.assert_array_equal(
                        got[field], want[field], err_msg=f"{field}, {where}"
                    )


@pytest.mark.parametrize("change", [_add_object, _disable_object], ids=lambda c: c.__name__)
def test_after_a_structure_change_the_result_is_a_fresh_handles_bit_for_bit(scene, change):
    """A warm handle whose clones a change rebuilt gives what a new handle gives.

    Every field on Bullet and Coal; on FCL offsets, links and the integer fields (its floats
    differ between clones: see test_the_result_is_bit_identical_across_threads_schedules_and_calls).
    """
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    fcl = scene.getName().startswith("FCL")
    handle = ContactTestEach(scene, threads=8)
    handle.run(list(MOVING), poses, request, full=True)
    change(scene)
    got_arrays, got_offsets = handle.run(list(MOVING), poses, request, full=True)
    want_arrays, want_offsets = ContactTestEach(scene, threads=1).run(
        list(MOVING), poses, request, full=True
    )
    np.testing.assert_array_equal(got_offsets, want_offsets)
    assert got_arrays.links == want_arrays.links
    got, want = _exact_fields(got_arrays), _exact_fields(want_arrays)
    for field in ("link_index",) if fcl else tuple(want):
        np.testing.assert_array_equal(got[field], want[field], err_msg=field)
    _assert_matches_loop(got_arrays, got_offsets, _loop(scene.clone(), MOVING, poses, request))


# The stress test's (threads, configurations) sequence on one handle: below and above the
# inline bound, more threads than configurations, an empty batch.
STRESS_SEQUENCE = ((8, 200), (2, 63), (8, 64), (3, 1), (8, 0), (5, 500), (2, 2000), (8, 65))


def test_many_calls_with_varying_threads_and_sizes(scene):
    """One handle per thread count, called in turns with batches of every size class.

    Run under ThreadSanitizer (.github/workflows/tsan.yml), this repeats the lanes' start, the
    numbering and the parallel copy with every shape of call.
    """
    request = ContactRequest(ContactTestType.ALL)
    handles = {}
    for round_ in range(2):
        for threads, count in STRESS_SEQUENCE:
            handle = handles.setdefault(threads, ContactTestEach(scene, threads=threads))
            poses = _configurations(count, seed=100 + count + round_)
            arrays, offsets = handle.run(list(MOVING), poses, request)
            assert offsets.shape == (count + 1,)
            if count in (63, 65):  # either side of the inline bound, checked against the loop
                _assert_matches_loop(arrays, offsets, _loop(scene.clone(), MOVING, poses, request))
            stats = handle._stats()
            assert len(stats["lane_finish_ns"]) == stats["workers_used"]
            assert len(stats["lane_busy_ns"]) == stats["workers_used"]
            assert stats["workers_used"] <= min(threads, max(count, 1))
    # first calls on fresh handles: where the clones are built before the lanes start
    poses = _configurations(200, seed=7)
    want = handles[8].run(list(MOVING), poses, request)
    for threads in (2, 8, 8, 5):
        got = ContactTestEach(scene, threads=threads).run(list(MOVING), poses, request)
        np.testing.assert_array_equal(got[1], want[1])
        assert got[0].links == want[0].links
        np.testing.assert_array_equal(np.asarray(got[0].link_index), np.asarray(want[0].link_index))


# Lanes of each call in the pool test.
POOL_TEST_THREADS = 4


def test_the_free_method_runs_on_threads_it_did_not_start(scene):
    """contactTest_each(threads=t) runs on the process-wide pool of one thread per usable CPU.

    More calls than the pool could serve with new threads each: had a call started its own
    threads, the calls together would have run on more distinct kernel threads than the pool
    holds. Which of the pool's threads a call lands on is the scheduler's.
    """
    calls = _usable_cpus() // POOL_TEST_THREADS + 2
    recorder = _RecordThreads()
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = recorder
    for _ in range(calls):
        scene.contactTest_each(
            list(MOVING), _configurations(2000), request, threads=POOL_TEST_THREADS
        )
    assert threading.get_ident() not in recorder.threads
    assert threading.get_native_id() not in recorder.native_ids
    assert calls * POOL_TEST_THREADS > _usable_cpus()
    assert len(recorder.native_ids) <= _usable_cpus(), "calls ran on threads outside the pool"
