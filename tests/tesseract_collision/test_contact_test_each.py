"""DiscreteContactManager.contactTest_each: M configurations in one call, against the Python loop.

The reference is the per-configuration path it replaces: `setCollisionObjectsTransform(ids,
T[m])`, `contactTest` into a fresh `ContactResultMap`, `to_arrays()`. The batched rows of
configuration m are that path's rows in canonical form (slot 0 the link whose name sorts first,
rows sorted by the two names); the pairs must match exactly, the floating-point fields to
round-off. FIRST reports whichever pair the broad phase meets first, which depends on the
manager's history, so it is checked for which configurations are in contact and for reporting a
pair that ALL reports. Every test runs once per discrete backend (tests/contact_manager_backends.py).
"""

import concurrent.futures
import itertools
import threading

import numpy as np
import pytest

from tesseract_robotics.collision import (
    ContactArrays,
    ContactRequest,
    ContactResultMap,
    ContactResultValidator,
    ContactTestType,
    ThreadCountError,
    TransformCountMismatchError,
)
from tesseract_robotics.common import CollisionMarginData, Isometry3d, NotRotationError
from tesseract_robotics.geometry import Box, Capsule, Cylinder, Sphere

# [m] Contact threshold: wider than most gaps in the scene, so most configurations report pairs
# and some, far out, report none.
MARGIN_M = 0.1
# [m] Round-off allowed between the batched rows and the loop's: both run the same narrow phase
# on the same poses, one on a clone of the manager. 1e-12 m is ~5000 ulps at 1 m (ulp 2.2e-16);
# a wrong pose, pair or slot is off by millimetres or more.
ROUND_OFF_M = 1e-12
# FCL does not reproduce itself: the same Python loop on two clones of one manager, in one
# process, gives other floats for a few configurations (Bullet and Coal: bitwise equal). Measured
# 2026-12-17, 6 loops of 2000 configurations, seeds 3 to 6, ALL and CLOSEST: the pairs always
# agree; the largest spread is 4.6e-7 m in distance, 6.3e-3 in a normal component (unit
# vector; tesseract's FCL clone suite sees off-axis components mirrored, 1.7e-3 to 3.0e-3) and
# 4.7e-4 m in a nearest point. FCL's solver tolerance (eps^(7/8) ~ 2e-14) does not explain it.
# Rows on FCL are compared to the loop within these bounds, about twice the measurement;
# test_fcl_loop_spread_is_bounded keeps it.
FCL_LOOP_SPREAD = {
    "distance": 1e-6,  # m
    "normal": 1e-2,  # unit vector component
    "nearest_points": 1e-3,  # m
    "nearest_points_local": 1e-3,  # m
    "transform": ROUND_OFF_M,  # m, an input: exact
}
# Configurations per batch, and the spread of the moving bodies' positions around the
# obstacles, m. 160 is 20 chunks, at least ContactTestEach.inline_below (64): a batch runs on
# the worker pool, not inline on the caller.
CONFIGS = 160
SPREAD_M = 0.6
FIELDS_FLOAT = ("distance", "normal", "nearest_points", "nearest_points_local")
# Per-pair fields of a full row only (full=True); a lean row (the default) has none of them.
FIELDS_FULL = ("transform", "cc_time", "cc_type", "cc_transform")
FIELDS_EXACT = ("type_id", "shape_id", "subshape_id", "single_contact_point")
# Two-slot fields, swapped with the slots; `normal` is negated instead.
FIELDS_SLOT = (
    "nearest_points",
    "nearest_points_local",
    "transform",
    "type_id",
    "shape_id",
    "subshape_id",
)
MOVING = ("mover_a", "mover_b", "mover_c")
# [m] Where the moving bodies start, apart from each other and from the fixed ones: FCL's
# signed distance does not return for a capsule and a sphere with the same centre.
MOVING_START_M = ([0.0, -1.0, 0.0], [0.5, -1.0, 0.0], [1.0, -1.0, 0.0])
TEST_TYPES = [ContactTestType.CLOSEST, ContactTestType.ALL]


def _pose_matrix(position, angle_rad=0.0):
    c, s = np.cos(angle_rad), np.sin(angle_rad)
    m = np.eye(4)
    m[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    m[:3, 3] = position
    return m


def _scene(manager):
    """Three moving bodies (one with two shapes) among six fixed primitives."""
    assert manager.addCollisionObject(
        "mover_a",
        1,
        [Box(0.1, 0.1, 0.1), Sphere(0.04)],
        [Isometry3d(), Isometry3d(_pose_matrix([0, 0, 0.1]))],
    )
    assert manager.addCollisionObject("mover_b", 2, [Capsule(0.04, 0.2)], [Isometry3d()])
    assert manager.addCollisionObject("mover_c", 3, [Sphere(0.06)], [Isometry3d()])
    fixed = [
        Box(0.2, 0.2, 0.2),
        Sphere(0.1),
        Cylinder(0.05, 0.3),
        Box(0.3, 0.05, 0.1),
        Sphere(0.05),
        Capsule(0.03, 0.2),
    ]
    for i, shape in enumerate(fixed):
        name = f"fixed_{i}"
        assert manager.addCollisionObject(name, 10 + i, [shape], [Isometry3d()])
        manager.setCollisionObjectsTransform(
            name, Isometry3d(_pose_matrix([0.25 * i - 0.6, 0.1 * (i % 3), 0.0], 0.3 * i))
        )
    for name, start in zip(MOVING, MOVING_START_M):
        manager.setCollisionObjectsTransform(name, Isometry3d(_pose_matrix(start)))
    manager.setActiveCollisionObjects(list(MOVING))
    manager.setCollisionMarginData(CollisionMarginData(MARGIN_M))
    return manager


def _configurations(count, seed=7):
    """(count, 3, 4, 4) poses of the moving bodies; the last two far from everything."""
    rng = np.random.default_rng(seed)
    out = np.empty((count, len(MOVING), 4, 4))
    for m in range(count):
        for k in range(len(MOVING)):
            out[m, k] = _pose_matrix(
                rng.uniform(-SPREAD_M, SPREAD_M, 3), rng.uniform(-np.pi, np.pi)
            )
    for m in range(max(0, count - 2), count):
        for k in range(len(MOVING)):
            out[m, k] = _pose_matrix([10.0 + 3.0 * k, 10.0 * m, 0.0])
    return out


def _float_tolerance(manager):
    """{field: how far a float field may be from the loop's} on this manager's backend."""
    if manager.getName().startswith("FCL"):
        return FCL_LOOP_SPREAD
    return dict.fromkeys(FCL_LOOP_SPREAD, ROUND_OFF_M)


def _loop(manager, ids, poses, request):
    """The per-configuration path, each configuration's rows in canonical form.

    Each configuration's dict carries "atol", the float tolerance of the manager's backend.
    """
    out = []
    atol = _float_tolerance(manager)
    for m in range(len(poses)):
        manager.setCollisionObjectsTransform(list(ids), poses[m])
        results = ContactResultMap()
        manager.contactTest(results, request)
        out.append({**_canonical_rows(results.to_arrays(), slice(None)), "atol": atol})
    return out


def _names(arrays, rows):
    return [(arrays.links[i].name(), arrays.links[j].name()) for i, j in arrays.link_index[rows]]


def _canonical_rows(arrays, rows):
    """{field: array} of `rows` in canonical form, as contactTest_each returns them.

    Slot 0 is the smaller link name; swapping slots swaps every two-slot field and negates the
    normal. Rows are sorted by the two names, shape_id and subshape_id of both slots, then
    distance. `transform` is compared only where `arrays` has it (a full row).
    """
    names = _names(arrays, rows)
    full = arrays.transform.shape[0] == arrays.distance.shape[0]
    fields = FIELDS_FLOAT + FIELDS_EXACT + (("transform",) if full else ())
    out = {f: getattr(arrays, f)[rows].copy() for f in fields}
    swap = np.array([b < a for a, b in names], dtype=bool)
    for field in (f for f in FIELDS_SLOT if f in out):
        out[field][swap] = out[field][swap][:, ::-1]
    out["normal"][swap] *= -1.0
    names = [(b, a) if s else (a, b) for (a, b), s in zip(names, swap)]
    shapes = out["shape_id"]
    subshapes = out["subshape_id"]
    distances = out["distance"]
    order = sorted(
        range(len(names)), key=lambda r: (*names[r], *shapes[r], *subshapes[r], distances[r])
    )
    out = {f: v[order] for f, v in out.items()}
    out["pairs"] = [names[r] for r in order]
    out["order"] = order
    return out


# Rows of one (pair, shapes) group matched as a set when a group is at most this big: every
# pairing is tried (6! = 720); a larger group is matched greedily, nearest row first.
GROUP_EXHAUSTIVE_MAX = 6


def _group_order(got, want):
    """The order of `want`'s rows that pairs each with `got`'s row of the same index.

    Within a group of rows with equal pair, shape_id and subshape_id the rows are sorted by
    distance alone; where the backend does not reproduce its floats (FCL), two rows closer than
    its spread may come back in either order. Such a group is matched as a set: the pairing of
    least worst float difference, in units of the field's tolerance. Elsewhere the identity.
    """
    rows = len(want["pairs"])
    if want["atol"]["distance"] <= ROUND_OFF_M or rows != len(got["pairs"]):
        return list(range(rows))

    def key(d, r):
        return (d["pairs"][r], *d["shape_id"][r], *d["subshape_id"][r])

    def cost(g, w):
        return max(
            float(np.max(np.abs(got[f][g] - want[f][w]))) / want["atol"][f]
            for f in FIELDS_FLOAT
            if f in got
        )

    order = list(range(rows))
    start = 0
    while start < rows:
        stop = start + 1
        while stop < rows and key(want, stop) == key(want, start):
            stop += 1
        group = list(range(start, stop))
        if len(group) > 1:
            if len(group) <= GROUP_EXHAUSTIVE_MAX:
                best = min(
                    itertools.permutations(group),
                    key=lambda perm: max(cost(g, w) for g, w in zip(group, perm)),
                )
            else:
                free, best = set(group), []
                for g in group:
                    w = min(free, key=lambda w: cost(g, w))
                    free.remove(w)
                    best.append(w)
            order[start:stop] = best
        start = stop
    return order


def _assert_matches_loop(arrays, offsets, reference):
    assert isinstance(arrays, ContactArrays)
    assert offsets.dtype == np.int64
    assert offsets.shape == (len(reference) + 1,)
    assert offsets[0] == 0
    assert np.all(np.diff(offsets) >= 0)
    assert offsets[-1] == arrays.distance.shape[0]
    for m, want in enumerate(reference):
        rows = slice(int(offsets[m]), int(offsets[m + 1]))
        got = _canonical_rows(arrays, rows)
        # already canonical: no row swaps slots or moves
        assert _names(arrays, rows) == got["pairs"], (
            f"configuration {m}: rows not in canonical form"
        )
        assert got["order"] == list(range(len(got["order"]))), (
            f"configuration {m}: rows not sorted by the total key"
        )
        assert got["pairs"] == want["pairs"], f"configuration {m}"
        for field in FIELDS_EXACT:
            np.testing.assert_array_equal(
                got[field], want[field], err_msg=f"{field}, configuration {m}"
            )
        paired = _group_order(got, want)
        for field in (f for f in (*FIELDS_FLOAT, "transform") if f in got):
            np.testing.assert_allclose(
                got[field],
                want[field][paired],
                rtol=0.0,
                atol=want["atol"][field],
                err_msg=f"{field}, configuration {m}",
            )


@pytest.fixture
def scene(discrete_manager):
    return _scene(discrete_manager)


@pytest.mark.parametrize("test_type", TEST_TYPES, ids=lambda t: t.name)
@pytest.mark.parametrize("threads", [1, 3, 8])
@pytest.mark.parametrize("full", [False, True], ids=["lean", "full"])
def test_matches_the_per_configuration_loop(scene, test_type, threads, full):
    poses = _configurations(CONFIGS)
    request = ContactRequest(test_type)
    arrays, offsets = scene.contactTest_each(
        list(MOVING), poses, request, threads=threads, full=full
    )
    reference = _loop(scene.clone(), MOVING, poses, request)
    assert offsets[-1] > 0, "the scene must report contacts"
    assert np.any(np.diff(offsets) == 0), "and leave some configurations free"
    _assert_matches_loop(arrays, offsets, reference)


@pytest.mark.parametrize("threads", [1, 4])
def test_first_finds_the_configurations_in_contact(scene, threads):
    """FIRST: one row exactly where ALL has rows, and its pair is one of ALL's."""
    poses = _configurations(CONFIGS)
    first, first_offsets = scene.contactTest_each(
        list(MOVING), poses, ContactRequest(ContactTestType.FIRST), threads=threads
    )
    every, every_offsets = scene.contactTest_each(
        list(MOVING), poses, ContactRequest(ContactTestType.ALL), threads=threads
    )
    np.testing.assert_array_equal(np.diff(first_offsets), np.diff(every_offsets) > 0)
    for m in range(len(poses)):
        if first_offsets[m + 1] > first_offsets[m]:
            pair = _names(first, slice(int(first_offsets[m]), int(first_offsets[m + 1])))[0]
            assert pair in _names(every, slice(int(every_offsets[m]), int(every_offsets[m + 1]))), m
            assert pair[0] < pair[1]


def test_threads_do_not_change_the_result(scene):
    """Rows, slots, links and shapes exactly; on Bullet and Coal the floats bit for bit.

    On FCL the floats to FCL_LOOP_SPREAD: FCL does not reproduce its own floats between two
    identical loops (test_fcl_loop_spread_is_bounded).
    """
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    serial, serial_offsets = scene.contactTest_each(
        list(MOVING), poses, request, threads=1, full=True
    )
    atol = {**_float_tolerance(scene), "cc_time": ROUND_OFF_M, "cc_transform": ROUND_OFF_M}
    fcl = scene.getName().startswith("FCL")
    for threads in (2, 5, 18):
        arrays, offsets = scene.contactTest_each(
            list(MOVING), poses, request, threads=threads, full=True
        )
        np.testing.assert_array_equal(offsets, serial_offsets)
        assert arrays.links == serial.links
        # on FCL two rows of one (pair, shapes) group closer than its spread may swap: each
        # configuration's groups are matched as sets (_group_order); elsewhere the identity
        paired = np.arange(len(serial.distance))
        if fcl:
            for m in range(len(offsets) - 1):
                rows = slice(int(offsets[m]), int(offsets[m + 1]))
                got, want = _group_rows(arrays, rows), {**_group_rows(serial, rows), "atol": atol}
                paired[rows] = int(offsets[m]) + np.asarray(_group_order(got, want), dtype=int)
        for field in (*FIELDS_EXACT, "link_index", "cc_type"):
            np.testing.assert_array_equal(
                getattr(arrays, field),
                getattr(serial, field)[paired],
                err_msg=f"{field}, {threads}",
            )
        for field in (*FIELDS_FLOAT, "transform", "cc_time", "cc_transform"):
            if not fcl:
                np.testing.assert_array_equal(
                    getattr(arrays, field), getattr(serial, field), err_msg=f"{field}, {threads}"
                )
                continue
            np.testing.assert_allclose(
                getattr(arrays, field),
                getattr(serial, field)[paired],
                rtol=0.0,
                atol=atol[field],
                err_msg=f"{field}, {threads}",
            )


def _group_rows(arrays, rows):
    """`rows` of canonical `arrays` as _group_order reads them: pairs, shapes and floats."""
    out = {f: getattr(arrays, f)[rows] for f in (*FIELDS_FLOAT, "shape_id", "subshape_id")}
    return {**out, "pairs": _names(arrays, rows)}


def test_contact_free_configurations(scene):
    far = np.stack([_configurations(2, seed=1)[-1]] * 5)  # five copies of a far configuration
    arrays, offsets = scene.contactTest_each(
        list(MOVING), far, ContactRequest(ContactTestType.ALL), threads=4
    )
    np.testing.assert_array_equal(offsets, np.zeros(6, dtype=np.int64))
    assert arrays.distance.shape == (0,)
    assert arrays.nearest_points.shape == (0, 2, 3)
    assert arrays.links == ()


def test_empty_batch(scene):
    empty = np.empty((0, len(MOVING), 4, 4))
    arrays, offsets = scene.contactTest_each(
        list(MOVING), empty, ContactRequest(ContactTestType.ALL), threads=4
    )
    np.testing.assert_array_equal(offsets, np.zeros(1, dtype=np.int64))
    assert arrays.distance.shape == (0,)


def test_no_ids_checks_the_current_poses(scene):
    """K = 0: every configuration is the manager's current state."""
    request = ContactRequest(ContactTestType.ALL)
    arrays, offsets = scene.contactTest_each([], np.empty((3, 0, 4, 4)), request, threads=2)
    results = ContactResultMap()
    scene.contactTest(results, request)
    reference = [
        {**_canonical_rows(results.to_arrays(), slice(None)), "atol": _float_tolerance(scene)}
    ] * 3
    _assert_matches_loop(arrays, offsets, reference)


def test_more_threads_than_configurations(scene):
    poses = _configurations(3)
    request = ContactRequest(ContactTestType.CLOSEST)
    arrays, offsets = scene.contactTest_each(list(MOVING), poses, request, threads=64)
    _assert_matches_loop(arrays, offsets, _loop(scene.clone(), MOVING, poses, request))


def test_the_manager_is_not_changed(scene):
    before = {name: scene.getCollisionObjectsTransform(name).matrix for name in MOVING}
    scene.contactTest_each(
        list(MOVING), _configurations(5), ContactRequest(ContactTestType.ALL), threads=2
    )
    for name in MOVING:
        np.testing.assert_array_equal(scene.getCollisionObjectsTransform(name).matrix, before[name])


def test_python_validator_runs_from_worker_threads(scene):
    """A Python validator takes the GIL per pair from the workers; no deadlock, same result."""

    class RejectMoverC(ContactResultValidator):
        def __call__(self, result):
            return all(link.name() != "mover_c" for link in result.link_ids)

    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = RejectMoverC()
    poses = _configurations(CONFIGS)
    arrays, offsets = scene.contactTest_each(list(MOVING), poses, request, threads=4)
    assert "mover_c" not in {link.name() for link in arrays.links}
    _assert_matches_loop(arrays, offsets, _loop(scene.clone(), MOVING, poses, request))


FIRST_CALL_ROUNDS = 4  # fresh validators, so the first-call window opens this many times


def test_a_fresh_python_validator_first_called_from_many_workers(scene):
    """Many workers make a fresh validator's first call at once: no race on its method cache.

    nanobind's trampoline caches the looked-up __call__ and reads that cache before taking the
    GIL; the first call writes it with the GIL held. nanobind 2.12 read it with plain loads, and
    under ThreadSanitizer this test reported the race; nanobind 3.1 reads an immutable table
    through an acquire load, and the test runs clean with no GIL taken by the binding.
    """

    class AcceptAll(ContactResultValidator):
        def __call__(self, result):
            return True

    poses = _configurations(CONFIGS)
    for _ in range(FIRST_CALL_ROUNDS):
        request = ContactRequest(ContactTestType.ALL)
        request.is_valid = AcceptAll()
        arrays, offsets = scene.contactTest_each(list(MOVING), poses, request, threads=8)
        _assert_matches_loop(arrays, offsets, _loop(scene.clone(), MOVING, poses, request))


def test_a_fresh_python_validator_first_called_from_two_python_threads(scene):
    """The same cache race without contactTest_each: two threads, two clones, one validator."""

    class AcceptAll(ContactResultValidator):
        def __call__(self, result):
            return True

    poses = _configurations(CONFIGS)
    expected = _loop(scene.clone(), MOVING, poses, ContactRequest(ContactTestType.ALL))
    for _ in range(FIRST_CALL_ROUNDS):
        request = ContactRequest(ContactTestType.ALL)
        request.is_valid = AcceptAll()
        start = threading.Barrier(2)

        def loop(manager, request=request, start=start):
            start.wait()
            return _loop(manager, MOVING, poses, request)

        with concurrent.futures.ThreadPoolExecutor(2) as pool:
            results = list(pool.map(loop, [scene.clone(), scene.clone()]))
        for result in results:
            assert [c["pairs"] for c in result] == [c["pairs"] for c in expected]


@pytest.mark.parametrize("threads", [1, 4])
def test_a_python_validator_error_reaches_the_caller(scene, threads):
    """The error raised in a worker thread is the caller's, and the manager stays usable."""

    class Raising(ContactResultValidator):
        def __call__(self, result):
            raise ValueError("validator rejected loudly")

    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = Raising()
    poses = _configurations(CONFIGS)
    with pytest.raises(ValueError, match="validator rejected loudly"):
        scene.contactTest_each(list(MOVING), poses, request, threads=threads)
    arrays, offsets = scene.contactTest_each(
        list(MOVING), poses, ContactRequest(ContactTestType.ALL), threads=threads
    )
    assert offsets[-1] > 0


def test_id_count_must_match_axis_1(scene):
    with pytest.raises(TransformCountMismatchError, match="2 ids but 3 transforms"):
        scene.contactTest_each(
            ["mover_a", "mover_b"], _configurations(4), ContactRequest(), threads=1
        )


def test_a_non_rigid_pose_is_refused_by_its_index(scene):
    poses = _configurations(4)
    poses[2, 1, 0, 0] = 2.0
    with pytest.raises(NotRotationError, match=r"transforms\[2, 1\]"):
        scene.contactTest_each(list(MOVING), poses, ContactRequest(), threads=1)


@pytest.mark.parametrize("threads", [0, -1, 1025, 100_000])
def test_thread_count_outside_1_to_1024_is_refused(scene, threads):
    with pytest.raises(ThreadCountError, match="threads must be 1 to 1024"):
        scene.contactTest_each(list(MOVING), _configurations(2), ContactRequest(), threads=threads)


def test_small_default_batch_matches_one_worker(scene):
    poses = _configurations(6)
    request = ContactRequest(ContactTestType.CLOSEST)
    default, default_offsets = scene.contactTest_each(list(MOVING), poses, request)
    serial, serial_offsets = scene.contactTest_each(list(MOVING), poses, request, threads=1)
    np.testing.assert_array_equal(default_offsets, serial_offsets)
    assert default.distance.tobytes() == serial.distance.tobytes()


def test_a_lean_row_has_no_per_pair_poses(scene):
    """The default row leaves out transform and the cast fields: 0 rows each, n rows elsewhere.

    The poses are the caller's `transforms[m]` (moving ids) or the manager's (the rest), and a
    discrete test has no cast, so a full row would copy 68 more scalars per row that the caller has.
    """
    poses = _configurations(CONFIGS)
    arrays, offsets = scene.contactTest_each(
        list(MOVING), poses, ContactRequest(ContactTestType.ALL), threads=2
    )
    n = int(offsets[-1])
    assert n > 0
    assert arrays.distance.shape == (n,)
    assert arrays.link_index.shape == (n, 2)
    assert arrays.transform.shape == (0, 2, 4, 4)
    assert arrays.cc_time.shape == (0, 2)
    assert arrays.cc_type.shape == (0, 2)
    assert arrays.cc_transform.shape == (0, 2, 4, 4)


def test_a_full_row_has_every_field(scene):
    poses = _configurations(CONFIGS)
    request = ContactRequest(ContactTestType.ALL)
    lean, lean_offsets = scene.contactTest_each(list(MOVING), poses, request, threads=2)
    full, full_offsets = scene.contactTest_each(list(MOVING), poses, request, threads=2, full=True)
    np.testing.assert_array_equal(full_offsets, lean_offsets)
    n = int(full_offsets[-1])
    for field in FIELDS_FULL:
        assert getattr(full, field).shape[0] == n, field
    for field in (*FIELDS_EXACT, "link_index"):
        np.testing.assert_array_equal(getattr(full, field), getattr(lean, field), err_msg=field)
    atol = _float_tolerance(scene)  # two runs: bitwise but on FCL
    for field in FIELDS_FLOAT:
        np.testing.assert_allclose(
            getattr(full, field), getattr(lean, field), rtol=0.0, atol=atol[field], err_msg=field
        )


# Configurations and repeats of the FCL spread measurement behind FCL_LOOP_SPREAD.
SPREAD_CONFIGS = 2000
SPREAD_REPEATS = 6


def test_fcl_loop_spread_is_bounded(discrete_manager):
    """Two identical loops agree bitwise, except on FCL, where they agree to FCL_LOOP_SPREAD."""
    manager = _scene(discrete_manager)
    poses = _configurations(SPREAD_CONFIGS, seed=3)
    request = ContactRequest(ContactTestType.ALL)
    runs = [_loop(manager.clone(), MOVING, poses, request) for _ in range(SPREAD_REPEATS)]
    worst = dict.fromkeys(FIELDS_FLOAT, 0.0)
    for run in runs[1:]:
        for got, want in zip(run, runs[0]):
            assert got["pairs"] == want["pairs"]
            for field in FIELDS_FLOAT:
                spread = float(np.max(np.abs(got[field] - want[field]), initial=0.0))
                worst[field] = max(worst[field], spread)
    fcl = manager.getName().startswith("FCL")
    for field in FIELDS_FLOAT:
        assert worst[field] <= (FCL_LOOP_SPREAD[field] if fcl else 0.0), field
