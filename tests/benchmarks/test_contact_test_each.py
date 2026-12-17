"""contactTest_each against the Python loop it replaces, and against itself on more threads.

The normal suite checks the batched rows against the loop
(tests/tesseract_collision/test_contact_test_each.py); this file times them, on the scene of
scripts/bench_contact_test_each.py (the ABB IRB2400's 7 link hulls against 300 primitives,
CLOSEST at 5 cm, Coal), and asserts lower bounds about half the ratios measured on 2026-12-16
(below), scaled by the CPUs this process may use and the load. A batched call that lost its
point, one that holds the GIL, loops in Python or runs its workers in turn, fails them;
scheduler noise on a loaded machine does not.

Run with:
    pixi run pytest tests/benchmarks/test_contact_test_each.py
"""

import os
import sys
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics.collision import ContactRequest, ContactTestType

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from bench_contact_test_each import build_scene, python_path, usable_cpus  # noqa: E402

MANAGER = "CoalDiscreteBVHManager"
OBSTACLES = 300
CONFIGS = 2000
SEED = 2026
# [m] The bench's contact threshold.
MARGIN_M = 0.05
# Threads of the threaded comparisons: where the Python loop has stopped scaling and the
# batched call has not (docs/user-guide/batched.md, "Contact queries").
THREADS = 8
# Lower bounds, about half the ratios of the one-shot call measured at THREADS on 2026-12-16
# (Apple M5 Pro, load 4.5 to 6, best of 5): against the Python loop split over THREADS threads
# (3.2x), and against itself on one thread (5.1x). On 2026-12-17 the paired medians of the
# warm handle on 8 threads were 2.58x over one thread at load 41 to 57, 6.18x at load 11 to 20
# and 6.19x at load 8 to 10.5 (docs/user-guide/batched.md, "Measured"): the ratio follows the
# cores the load leaves,
# hence the load scaling in _threads_and_scale.
MIN_RATIO_OVER_THREADED_LOOP = 1.5
MIN_THREAD_SPEEDUP = 2.5
# Timing repeats: the minimum is taken, as other load only adds time.
REPEATS = 5


def _threads_and_scale() -> tuple[int, float]:
    """THREADS, or the CPUs this process may use if fewer (a CI runner has 2 to 4), and the
    factor the lower bounds are scaled by: the share of THREADS that runs, times the share of
    the CPUs other processes leave (usable CPUs over the 1-minute load average, at most 1).
    Proportional is generous to the batch (its speed-up is below linear), so the bounds stay
    ones a correct batch meets on any machine at any load, and still fail a batch that runs its
    workers in turn."""
    cpus = usable_cpus()
    threads = min(THREADS, cpus)
    free_share = min(1.0, cpus / max(os.getloadavg()[0], 1.0))
    return threads, threads / THREADS * free_share


@pytest.fixture(scope="module")
def scene():
    manager, links, poses = build_scene(MANAGER, OBSTACLES, CONFIGS, SEED)
    manager.setDefaultCollisionMargin(MARGIN_M)
    return manager, links, poses, ContactRequest(ContactTestType.CLOSEST)


def _best(run: Callable[[], object]) -> float:
    times = []
    for _ in range(REPEATS):
        start = time.perf_counter()
        run()
        times.append(time.perf_counter() - start)
    return min(times)


def test_batched_beats_the_threaded_loop(scene):
    manager, links, poses, request = scene
    threads, scale = _threads_and_scale()
    clones = [manager.clone() for _ in range(threads)]
    chunks = np.array_split(poses, threads)
    with ThreadPoolExecutor(threads) as pool:
        loop = _best(
            lambda: list(pool.map(lambda c, p: python_path(c, links, p, request), clones, chunks))
        )
    batched = _best(lambda: manager.contactTest_each(links, poses, request, threads=threads))
    bound = max(1.0, MIN_RATIO_OVER_THREADED_LOOP * scale)  # never slower than the loop
    assert loop / batched >= bound, (
        f"{threads} threads: loop {loop:.4f} s, batched {batched:.4f} s, bound {bound:.2f}x"
    )


def test_batched_scales_with_threads(scene):
    manager, links, poses, request = scene

    threads, scale = _threads_and_scale()
    if threads == 1:
        # one CPU: no speed-up to bound; the batch on one worker must still not lose to itself
        bound = 0.0
    else:
        bound = max(1.0, MIN_THREAD_SPEEDUP * scale)
    one = _best(lambda: manager.contactTest_each(links, poses, request, threads=1))
    many = _best(lambda: manager.contactTest_each(links, poses, request, threads=threads))
    assert one / many >= bound, (
        f"1 thread {one:.4f} s, {threads} threads {many:.4f} s, bound {bound:.2f}x"
    )
