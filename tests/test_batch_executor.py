"""Exercise the actual batch dispatcher, including work re-entering it from a worker."""

import threading
from collections.abc import Callable

import numpy as np
import pytest

from tesseract_robotics import kinematics
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResult,
    ContactResultValidator,
    ContactTestEach,
    ContactTestType,
    DiscreteContactManager,
)
from tesseract_robotics.common import Isometry3d, norm_each
from tesseract_robotics.geometry import Sphere

from .contact_manager_backends import ContactManager
from .tesseract_collision.test_contact_test_each import CONFIGS, MOVING, _configurations, _scene
from .tesseract_collision.test_contact_test_each_handle import _RecordThreads, _usable_cpus
from .tesseract_environment.test_tesseract_environment import _fresh_env

# The generated public stubs deliberately omit these native test hooks.
_Visit = Callable[[int, int], None]
_visit_batch_ranges: Callable[[int, int | None, _Visit], None] = getattr(
    kinematics, "_visit_batch_ranges"
)
_visit_ik_chunks: Callable[[kinematics.KinematicGroup, int, int | None, _Visit], None] = getattr(
    kinematics, "_visit_ik_chunks"
)

# Give each requested lane work, including a remainder to distribute.
ROWS_PER_LANE = 1024
REQUESTED = 3
ROWS = REQUESTED * ROWS_PER_LANE + 1
# First parallel sizes in batch_threads.h. Even here the whole pool is eligible.
PARALLEL_POSES = 512
PARALLEL_VECTORS = 131072
# The first parallel IK batch in kinematics.cpp, in eight-pose claims.
IK_POSES = 128
IK_CLAIM = 8
# A missing participant must break the test rather than strand a CI worker.
RENDEZVOUS_SECONDS = 15


def test_range_workers_overlap_and_are_reused() -> None:
    """Force all ranges to overlap. A serial loop cannot satisfy the rendezvous."""
    capacity = _usable_cpus()
    lanes = min(REQUESTED, capacity)
    caller = threading.get_native_id()
    pool: set[int] = set()
    barrier = threading.Barrier(lanes, timeout=RENDEZVOUS_SECONDS)
    spans: list[tuple[int, int]] = []

    def visit(begin: int, end: int) -> None:
        pool.add(threading.get_native_id())
        spans.append((begin, end))
        barrier.wait()

    # More range visits than pool workers, even on a large builder.
    for _ in range(capacity // lanes + 2):
        spans.clear()
        _visit_batch_ranges(ROWS, REQUESTED, visit)
        assert len(spans) == lanes
        ordered = sorted(spans)
        assert ordered[0][0] == 0 and ordered[-1][1] == ROWS
        assert all(a < b for a, b in ordered)
        assert [b for _, b in ordered[:-1]] == [a for a, _ in ordered[1:]]
    assert lanes <= len(pool) <= capacity
    assert (caller in pool) == (lanes == 1)


@pytest.mark.parametrize(
    ("rows", "threads"), [(1, REQUESTED), (PARALLEL_POSES - 1, None), (ROWS, 1)]
)
def test_inline_range_runs_once_on_the_caller(rows: int, threads: int | None) -> None:
    visits: list[tuple[int, int, int]] = []
    _visit_batch_ranges(
        rows, threads, lambda a, b: visits.append((threading.get_native_id(), a, b))
    )
    assert visits == [(threading.get_native_id(), 0, rows)]


def test_range_errors_drain_all_work_and_raise_in_input_order() -> None:
    """An early failure in a later range must not cancel the first range."""
    lanes = min(REQUESTED, _usable_cpus())
    later = threading.Event()
    completed: list[int] = []

    def fail(begin: int, end: int) -> None:
        if begin == 0 and lanes > 1:
            assert later.wait(RENDEZVOUS_SECONDS)
        completed.append(begin)
        later.set()
        raise ArithmeticError(f"range {begin}")

    with pytest.raises(ArithmeticError, match="^range 0$"):
        _visit_batch_ranges(ROWS, REQUESTED, fail)
    assert len(completed) == lanes
    if lanes > 1:
        assert completed[0] != 0
    _visit_batch_ranges(ROWS, REQUESTED, lambda a, b: completed.remove(a))
    assert not completed


def test_contact_errors_follow_input_order(contact_manager: ContactManager) -> None:
    """Make the second chunk fail before the first, then reuse the same checker."""
    radius_m = 0.1
    for link in ("probe", "obstacle"):
        assert contact_manager.addCollisionObject(link, 0, [Sphere(radius_m)], [Isometry3d()])
    contact_manager.setActiveCollisionObjects(["probe"])
    poses = np.tile(np.eye(4), (CONFIGS, 1, 1, 1))
    # Separate the chunks by penetration depth, independent of the order of the links.
    deep_m, shallow_m = radius_m, radius_m / 2
    split_m = (deep_m + shallow_m) / 2
    poses[: ContactTestEach.chunk, 0, 0, 3] = 2 * radius_m - deep_m
    poses[ContactTestEach.chunk :, 0, 0, 3] = 2 * radius_m - shallow_m
    discrete = isinstance(contact_manager, DiscreteContactManager)
    stacks = (poses,) if discrete else (poses, poses)
    checks = [(contact_manager.contactTest_each, min(2, _usable_cpus()))]
    if discrete:
        checks.append((ContactTestEach(contact_manager, threads=2).run, 2))

    class Reject(ContactResultValidator):
        def __init__(self, workers: int) -> None:
            super().__init__()
            self.workers = workers
            self.later = threading.Event()
            self.deep_calls = 0

        def __call__(self, result: ContactResult) -> bool:
            if result.distance > -split_m:
                self.later.set()
                raise ArithmeticError("later chunk")
            self.deep_calls += 1
            if self.deep_calls == 1:
                # Row 1 must still run after a later chunk has failed.
                if self.workers > 1:
                    assert self.later.wait(RENDEZVOUS_SECONDS)
                return True
            raise ArithmeticError("first chunk")

    for check, workers in checks:
        request = ContactRequest(ContactTestType.ALL)
        validator = Reject(workers)
        request.is_valid = validator
        with pytest.raises(ArithmeticError, match="^first chunk$"):
            check(["probe"], *stacks, request, threads=workers)
        assert validator.deep_calls == 2  # rows 0 and 1, each exactly once
        _, offsets = check(["probe"], *stacks, ContactRequest(ContactTestType.ALL), threads=workers)
        np.testing.assert_array_equal(offsets, np.arange(CONFIGS + 1))


def test_auto_ik_can_use_every_worker_below_the_fk_cutoff() -> None:
    group = _fresh_env().getKinematicGroup("manipulator")
    lanes = min(_usable_cpus(), IK_POSES // IK_CLAIM)
    start = threading.Barrier(lanes, timeout=RENDEZVOUS_SECONDS)
    workers: set[int] = set()

    def visit(begin: int, end: int) -> None:
        worker = threading.get_native_id()
        if worker not in workers:
            workers.add(worker)
            start.wait()

    _visit_ik_chunks(group, IK_POSES, None, visit)
    assert len(workers) == lanes


def test_ik_balances_slow_poses_and_reports_the_first_failing_chunk() -> None:
    """Hold the first chunk until a peer has reached the end of the stack."""
    group = _fresh_env().getKinematicGroup("manipulator")
    workers = min(REQUESTED, _usable_cpus())
    last = threading.Event()
    seen: list[tuple[int, int, int]] = []

    def fail(begin: int, end: int) -> None:
        if begin == 0 and workers > 1:
            assert last.wait(RENDEZVOUS_SECONDS)
        seen.append((begin, end, threading.get_native_id()))
        if end == ROWS:
            last.set()
        if begin == 0 or end == ROWS:
            raise ArithmeticError(f"pose {begin}")

    with pytest.raises(ArithmeticError, match="^pose 0$"):
        _visit_ik_chunks(group, ROWS, REQUESTED, fail)
    ordered = sorted(seen)
    assert ordered[0][0] == 0 and ordered[-1][1] == ROWS
    assert [b for _, b, _ in ordered[:-1]] == [a for a, _, _ in ordered[1:]]
    assert len({worker for _, _, worker in ordered}) <= workers
    if workers > 1:
        assert len(ordered) > workers
        assert ordered[0][2] != ordered[-1][2]
    else:
        assert len(ordered) == 1

    visited: list[int] = []
    _visit_ik_chunks(group, ROWS, REQUESTED, lambda a, b: visited.extend(range(a, b)))
    assert sorted(visited) == list(range(ROWS))


@pytest.mark.timeout(60)
def test_worker_can_run_another_batch() -> None:
    """Occupy the pool before entering the common module from kinematics."""
    vectors = np.ones((PARALLEL_VECTORS, 3))
    expected = norm_each(vectors)
    workers = _usable_cpus()
    start = threading.Barrier(workers, timeout=RENDEZVOUS_SECONDS)

    def nested(begin: int, end: int) -> None:
        start.wait()
        np.testing.assert_array_equal(norm_each(vectors, threads=2), expected)

    _visit_batch_ranges(workers * ROWS_PER_LANE, workers, nested)


def test_kinematics_and_contacts_use_the_same_workers(
    discrete_manager: DiscreteContactManager,
) -> None:
    """A pool static in a header can silently give each Windows DLL its own workers."""
    workers = _usable_cpus()
    pool: set[int] = set()
    start = threading.Barrier(workers, timeout=RENDEZVOUS_SECONDS)

    def identify(begin: int, end: int) -> None:
        pool.add(threading.get_native_id())
        start.wait()

    # An automatic limit must let every worker reach the barrier, even at the cutoff.
    _visit_batch_ranges(max(PARALLEL_POSES, workers), None, identify)
    assert len(pool) == workers
    recorder = _RecordThreads()
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = recorder
    scene = _scene(discrete_manager)
    scene.contactTest_each(list(MOVING), _configurations(CONFIGS), request)
    assert recorder.native_ids
    assert recorder.native_ids <= pool
