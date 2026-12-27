"""Exercise the actual batch dispatcher, including work re-entering it from a worker."""

import threading

import numpy as np
import pytest

from tesseract_robotics import kinematics
from tesseract_robotics.collision import (
    ContactRequest,
    ContactTestType,
    DiscreteContactManager,
)
from tesseract_robotics.common import norm_each

from .tesseract_collision.test_contact_test_each import CONFIGS, MOVING, _configurations, _scene
from .tesseract_collision.test_contact_test_each_handle import _RecordThreads, _usable_cpus
from .tesseract_environment.test_tesseract_environment import _fresh_env

# Give each requested lane work, including a remainder to distribute.
ROWS_PER_LANE = 1024
REQUESTED = 3
ROWS = REQUESTED * ROWS_PER_LANE + 1
# norm_each splits at two ranges of 65,536 vectors (batch_threads.h).
PARALLEL_VECTORS = 2 * 65536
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
        kinematics._visit_batch_ranges(ROWS, REQUESTED, visit)
        assert len(spans) == lanes
        ordered = sorted(spans)
        assert ordered[0][0] == 0 and ordered[-1][1] == ROWS
        assert all(a < b for a, b in ordered)
        assert [b for _, b in ordered[:-1]] == [a for a, _ in ordered[1:]]
    assert lanes <= len(pool) <= capacity
    assert (caller in pool) == (lanes == 1)


@pytest.mark.parametrize(("rows", "threads"), [(1, REQUESTED), (ROWS, 1)])
def test_inline_range_runs_once_on_the_caller(rows: int, threads: int) -> None:
    visits: list[tuple[int, int, int]] = []
    kinematics._visit_batch_ranges(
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
        kinematics._visit_batch_ranges(ROWS, REQUESTED, fail)
    assert len(completed) == lanes
    if lanes > 1:
        assert completed[0] != 0
    kinematics._visit_batch_ranges(ROWS, REQUESTED, lambda a, b: completed.remove(a))
    assert not completed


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
        kinematics._visit_ik_chunks(group, ROWS, REQUESTED, fail)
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
    kinematics._visit_ik_chunks(group, ROWS, REQUESTED, lambda a, b: visited.extend(range(a, b)))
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

    kinematics._visit_batch_ranges(workers * ROWS_PER_LANE, workers, nested)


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

    kinematics._visit_batch_ranges(workers * ROWS_PER_LANE, workers, identify)
    assert len(pool) == workers
    recorder = _RecordThreads()
    request = ContactRequest(ContactTestType.ALL)
    request.is_valid = recorder
    scene = _scene(discrete_manager)
    scene.contactTest_each(list(MOVING), _configurations(CONFIGS), request, threads=workers)
    assert recorder.native_ids
    assert recorder.native_ids <= pool
