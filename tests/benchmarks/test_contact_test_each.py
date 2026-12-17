"""contactTest_each against the Python loop it replaces, and against itself on more threads.

The normal suite checks the batched rows against the loop
(tests/tesseract_collision/test_contact_test_each.py); this file times them, on the scene of
scripts/bench_contact_test_each.py (the ABB IRB2400's 7 link hulls against 300 primitives,
CLOSEST at 5 cm, Coal), and asserts lower bounds about half the ratios measured on 2026-12-16
(docs/user-guide/batched.md, "Contact queries"). A batched call that lost its point, one that
holds the GIL, loops in Python or runs its workers in turn, fails them; scheduler noise on a
loaded machine does not.

Run with:
    pixi run pytest tests/benchmarks/test_contact_test_each.py
"""

import sys
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics.collision import ContactRequest, ContactTestType

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from bench_contact_test_each import build_scene, python_path  # noqa: E402

MANAGER = "CoalDiscreteBVHManager"
OBSTACLES = 300
CONFIGS = 2000
SEED = 2026
# [m] The bench's contact threshold.
MARGIN_M = 0.05
# Threads of the threaded comparisons: where the Python loop has stopped scaling and the
# batched call has not (docs/user-guide/batched.md, "Contact queries").
THREADS = 8
# Lower bounds, about half the ratios measured at THREADS on 2026-12-16 (Apple M5 Pro): the
# batched call against the Python loop split over THREADS threads (measured 3.2x), and against
# itself on one thread (measured 5.1x).
MIN_RATIO_OVER_THREADED_LOOP = 1.5
MIN_THREAD_SPEEDUP = 2.5
# Timing repeats: the minimum is taken, as other load only adds time.
REPEATS = 5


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
    clones = [manager.clone() for _ in range(THREADS)]
    chunks = np.array_split(poses, THREADS)
    with ThreadPoolExecutor(THREADS) as pool:
        loop = _best(
            lambda: list(pool.map(lambda c, p: python_path(c, links, p, request), clones, chunks))
        )
    batched = _best(lambda: manager.contactTest_each(links, poses, request, threads=THREADS))
    assert loop / batched >= MIN_RATIO_OVER_THREADED_LOOP, (
        f"loop {loop:.4f} s, batched {batched:.4f} s"
    )


def test_batched_scales_with_threads(scene):
    manager, links, poses, request = scene
    one = _best(lambda: manager.contactTest_each(links, poses, request, threads=1))
    many = _best(lambda: manager.contactTest_each(links, poses, request, threads=THREADS))
    assert one / many >= MIN_THREAD_SPEEDUP, f"1 thread {one:.4f} s, {THREADS} threads {many:.4f} s"
