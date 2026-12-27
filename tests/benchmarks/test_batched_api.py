"""Batched calls against the Python loop over the single-sample call they replace.

Every batched method returns, row for row, bitwise what the loop returns
(tests/tesseract_kinematics/test_batched_kinematics.py and each method's own tests); this
file times the two. The user guide's "Batched API" page quotes these numbers.

Run with:
    pixi run pytest tests/benchmarks/test_batched_api.py --benchmark-only
    pixi run pytest tests/benchmarks/test_batched_api.py -k ratio   # the asserted ratios only

Robot: ABB IRB2400 (6 joints, OPW IK), ROWS random configurations inside the limits.
"""

import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.common import Isometry3d
from tesseract_robotics.environment import Environment
from tesseract_robotics.kinematics import (
    JointGroup,
    KinGroupIKInput,
    calcManipulabilityVolume,
    calcManipulabilityVolume_each,
)

from ..tesseract_support_resource_locator import TesseractSupportResourceLocator

# Rows per timed call: large enough that the per-call cost of the batched form is amortised
# (the ratio is flat from ~100 rows on), small enough that a round takes milliseconds.
ROWS = 1000
TIP = "tool0"
WORKING_FRAME = "base_link"
# A jacobian of the tip relative to a moving link: the tool-in-workpiece case of a tool held
# against a part on a positioner.
RELATIVE_BASE = "link_2"

# Every case timed, loop against batched.
CASES = [
    "fwd_kin",
    "jacobian",
    "jacobian_relative",
    "inv_kin",
    "link_transforms",
    "compose",
    "manipulability",
]
# Lower bounds on loop time / batched time, asserted by the ratio tests: about half the ratio
# measured on 2026-12-05 (docs/user-guide/batched.md), so scheduler noise on a loaded machine
# does not fail them, while a batched path that lost its batching (a Python loop inside, the
# GIL taken per row) does. manipulability has none: its SVD is ~85 % of a row, so batching
# saves ~15 % (measured 1.16x) and no bound would separate that from noise.
MIN_RATIO = {
    "fwd_kin": 3.0,
    "jacobian": 1.5,
    "jacobian_relative": 1.2,
    "inv_kin": 2.5,
    "link_transforms": 1.5,
    "compose": 50.0,
}
# Threads for the threaded ratio, and the least speedup over one thread it must give: FK, IK and
# jacobians on one shared group, and jacobians on one group per thread. Shared-group jacobians
# scale since tesseract#1430 (pinned): before it, every call took the group's jacobian-solver
# shared_mutex, and 8 threads were slower than one.
THREADS = 4
MIN_THREAD_SPEEDUP = 1.8
# Timing repeats for the ratio tests: the minimum of these is taken, as scheduler noise only
# ever adds time.
REPEATS = 7


@pytest.fixture(scope="module")
def env():
    environment = Environment()
    locator = TesseractSupportResourceLocator()
    urdf = Path(get_tesseract_support_path()) / "urdf"
    assert environment.init(urdf / "abb_irb2400.urdf", urdf / "abb_irb2400.srdf", locator)
    return environment


@pytest.fixture(scope="module")
def group(env):
    return env.getKinematicGroup("manipulator")


@pytest.fixture(scope="module")
def qs(group):
    limits = group.getLimits().joint_limits
    span = limits[:, 1] - limits[:, 0]
    rng = np.random.default_rng(2026)
    return rng.uniform(
        limits[:, 0] + 0.1 * span, limits[:, 1] - 0.1 * span, size=(ROWS, group.numJoints())
    )


@pytest.fixture(scope="module")
def cases(env, group, qs) -> dict[str, tuple[Callable[[], object], Callable[[], object]]]:
    """Name -> (loop, batched): the same ROWS results, computed both ways."""
    joint_ids = group.getJointIds()
    poses = group.calcFwdKin_each(qs, [TIP])[:, 0]
    seed = np.zeros(group.numJoints())
    jacobians = group.calcJacobian_each(qs, TIP)
    offset = Isometry3d(poses[0])
    return {
        "fwd_kin": (
            lambda: [group.calcFwdKin(q)[TIP].matrix for q in qs],
            lambda: group.calcFwdKin_each(qs, [TIP]),
        ),
        "jacobian": (
            lambda: [group.calcJacobian(q, TIP) for q in qs],
            lambda: group.calcJacobian_each(qs, TIP),
        ),
        "jacobian_relative": (
            lambda: [group.calcJacobian(q, RELATIVE_BASE, TIP) for q in qs],
            lambda: group.calcJacobian_each(qs, RELATIVE_BASE, TIP),
        ),
        "inv_kin": (
            lambda: [
                group.calcInvKin(KinGroupIKInput(Isometry3d(p), WORKING_FRAME, TIP), seed)
                for p in poses
            ],
            lambda: group.calcInvKin_each(poses, WORKING_FRAME, TIP, seed),
        ),
        "link_transforms": (
            lambda: [env.getState(joint_ids, q).link_transforms[TIP].matrix for q in qs],
            lambda: env.link_transforms_batch(joint_ids, qs, [TIP]),
        ),
        "compose": (
            lambda: [(offset * Isometry3d(p)).matrix for p in poses],
            lambda: offset.compose_each(poses),
        ),
        "manipulability": (
            lambda: [calcManipulabilityVolume(j) for j in jacobians],
            lambda: calcManipulabilityVolume_each(jacobians),
        ),
    }


def _threaded(
    call: Callable[[np.ndarray], object], rows: np.ndarray, pool: ThreadPoolExecutor, threads: int
):
    return list(pool.map(call, np.array_split(rows, threads)))


def _thread_calls(group, qs):
    """Measure the Python pool alone. Each chunk runs on its calling thread."""
    poses = group.calcFwdKin_each(qs, [TIP])[:, 0]
    seed = np.zeros(group.numJoints())
    return {
        "fwd_kin": (lambda chunk: group.calcFwdKin_each(chunk, [TIP], threads=1), qs),
        "jacobian": (lambda chunk: group.calcJacobian_each(chunk, TIP, threads=1), qs),
        "inv_kin": (
            lambda chunk: group.calcInvKin_each(chunk, WORKING_FRAME, TIP, seed, threads=1),
            poses,
        ),
    }


# ---------- pytest-benchmark: loop vs batched, one group per operation ----------


@pytest.mark.parametrize("path", ["loop", "batched"])
@pytest.mark.parametrize("name", CASES)
def test_batched_vs_loop(benchmark, cases, name, path):
    benchmark.group = f"{name} ({ROWS} rows)"
    benchmark.extra_info["rows"] = ROWS
    loop, batched = cases[name]
    benchmark(loop if path == "loop" else batched)


@pytest.mark.parametrize("threads", [1, 2, 4, 8])
@pytest.mark.parametrize("name", ["fwd_kin", "jacobian", "inv_kin"])
def test_batched_threads(benchmark, group, qs, name, threads):
    """Rows split across threads on one group: each call releases the GIL."""
    benchmark.group = f"{name} threads (100x{ROWS} rows)"
    call, rows = _thread_calls(group, np.repeat(qs, 100, axis=0))[name]
    benchmark.extra_info["rows"] = len(rows)
    with ThreadPoolExecutor(threads) as pool:
        benchmark(_threaded, call, rows, pool, threads)


@pytest.mark.parametrize("threads", [None, 1, 2, 4, 8])
@pytest.mark.parametrize("name", ["fwd_kin", "jacobian", "inv_kin", "link_transforms"])
def test_native_batch_threads(benchmark, env, group, qs, name, threads):
    """Time one blocking call including dispatch, joining and packing its result."""
    rows = np.repeat(qs, 100, axis=0)  # same 100,000 inputs as test_batched_threads
    benchmark.group = f"{name} native threads ({len(rows)} rows)"
    benchmark.extra_info.update(rows=len(rows), threads=threads)
    if name == "inv_kin":
        poses = np.ascontiguousarray(group.calcFwdKin_each(rows, [TIP])[:, 0])
        seed = np.zeros(group.numJoints())
        benchmark(group.calcInvKin_each, poses, WORKING_FRAME, TIP, seed, threads=threads)
    elif name == "jacobian":
        benchmark(group.calcJacobian_each, rows, TIP, threads=threads)
    elif name == "link_transforms":
        benchmark(env.link_transforms_batch, group.getJointIds(), rows, [TIP], threads=threads)
    else:
        benchmark(group.calcFwdKin_each, rows, [TIP], threads=threads)


@pytest.mark.parametrize("threads", [None, 1, 2, 4])
@pytest.mark.parametrize("layout", ["uniform", "clustered"])
def test_native_kdl_threads(benchmark, threads, layout):
    """Include cloning in the timed call. One shared KDL solver serializes its iterations."""
    env = Environment()
    root = get_tesseract_support_path() / "urdf"
    assert env.init(
        root / "lbr_iiwa_14_r820.urdf",
        root / "lbr_iiwa_14_r820.srdf",
        TesseractSupportResourceLocator(),
    )
    group = env.getKinematicGroup("manipulator", "KDLInvKinChainLMA")
    # Enough poses to exercise the parallel path even with clustered work.
    count = 1024
    limits = group.getLimits().joint_limits
    joints = np.random.default_rng(563).uniform(*limits.T, size=(count, group.numJoints()))
    poses = group.calcFwdKin_each(joints, [TIP])[:, 0]
    seeds = joints * 0.9  # Close to the target, but still requires numerical iteration.
    if layout == "clustered":
        # With a static four-way split only the first worker would need to iterate.
        first_converged = count // 4
        seeds[first_converged:] = joints[first_converged:]
    benchmark.group = f"IK with KDL LMA ({layout}, {count} rows)"
    benchmark.extra_info.update(rows=count, threads=threads)
    benchmark(group.calcInvKin_each, poses, WORKING_FRAME, TIP, seeds, threads=threads)


def _groups_per_thread(env, group, threads):
    """`threads` independent JointGroups: Environment.getJointGroup returns one cached object."""
    return [
        JointGroup(group.getName(), group.getJointIds(), env.getSceneGraph(), env.getState())
        for _ in range(threads)
    ]


@pytest.mark.parametrize("threads", [1, 2, 4, 8])
def test_jacobian_threads_group_per_thread(benchmark, env, group, qs, threads):
    """Jacobians with one JointGroup per thread: no shared jacobian-solver lock."""
    benchmark.group = f"jacobian threads, group per thread (100x{ROWS} rows)"
    rows = np.repeat(qs, 100, axis=0)
    benchmark.extra_info["rows"] = len(rows)
    groups = _groups_per_thread(env, group, threads)
    chunks = np.array_split(rows, threads)
    with ThreadPoolExecutor(threads) as pool:
        benchmark(
            lambda: list(
                pool.map(lambda g, c: g.calcJacobian_each(c, TIP, threads=1), groups, chunks)
            )
        )


# ---------- The documented claims, as ratios ----------


def _best_s(fn: Callable[[], object]) -> float:
    best = float("inf")
    for _ in range(REPEATS):
        start = time.perf_counter()
        fn()
        best = min(best, time.perf_counter() - start)
    return best


@pytest.mark.parametrize("name", list(MIN_RATIO))
def test_ratio_batched_beats_loop(cases, name):
    loop, batched = cases[name]
    ratio = _best_s(loop) / _best_s(batched)
    assert ratio >= MIN_RATIO[name], f"{name}: the loop took only {ratio:.2f}x the batched call"


@pytest.mark.parametrize("name", ["fwd_kin", "jacobian", "inv_kin"])
def test_ratio_threads_scale(group, qs, name):
    call, rows = _thread_calls(group, np.repeat(qs, 20, axis=0))[name]
    with ThreadPoolExecutor(THREADS) as pool:
        speedup = _best_s(lambda: call(rows)) / _best_s(
            lambda: _threaded(call, rows, pool, THREADS)
        )
    assert speedup >= MIN_THREAD_SPEEDUP, f"{name}: {THREADS} threads gave only {speedup:.2f}x"


def test_ratio_jacobian_threads_scale_with_group_per_thread(env, group, qs):
    rows = np.repeat(qs, 20, axis=0)
    groups = _groups_per_thread(env, group, THREADS)
    chunks = np.array_split(rows, THREADS)
    with ThreadPoolExecutor(THREADS) as pool:

        def threaded():
            return list(
                pool.map(lambda g, c: g.calcJacobian_each(c, TIP, threads=1), groups, chunks)
            )

        speedup = _best_s(lambda: group.calcJacobian_each(rows, TIP, threads=1)) / _best_s(threaded)
    assert speedup >= MIN_THREAD_SPEEDUP, (
        f"jacobian, group per thread: {THREADS} threads gave only {speedup:.2f}x"
    )
