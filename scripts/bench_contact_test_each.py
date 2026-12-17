"""Bench: a contact query per configuration from Python against `contactTest_each`.

Scene: the ABB IRB2400 of the support data (its links' convex collision hulls, 7 objects)
against `--obstacles` primitives (boxes, spheres, cylinders, 3 to 10 cm) scattered around it,
with `--configs` random joint states inside 80 % of the limits. One CLOSEST request at
`--margin`, on the manager named by `--manager`.

Measured:

1. The cost split of the Python path, one configuration at a time, one thread: the transform
   update (`setCollisionObjectsTransform(ids, T[m])`), the query (`contactTest`), the
   extraction (`to_arrays()`) and the Python glue around them (the loop, slicing, the result
   map, list appends), in µs per configuration. The GIL is held for the glue, the extraction
   and the argument handling of the two calls that release it, so the share of the time holding
   it lies between (extraction + glue) / total and 1 - query / total; both are reported.
2. The thread scaling of that path: per-thread `clone()`s, the configurations split into fixed
   chunks (`np.array_split`), a `ThreadPoolExecutor`; wall time per configuration.
3. With `--each`, the same configurations through `contactTest_each(ids, T, request, threads)`
   at the same thread counts, and its result checked against the Python path.

macOS does not report which core a thread runs on; the machine's core types (hw.perflevel*)
are recorded instead. Each timing is the minimum of `--repeats` runs: other load only adds time.

Usage: `pixi run bench-contact-test-each -- --each --out build/cte/after.json`
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import subprocess
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from tesseract_robotics import get_tesseract_resource_path, get_tesseract_support_path
from tesseract_robotics.collision import (
    ContactArrays,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    DiscreteContactManager,
)
from tesseract_robotics.common import GeneralResourceLocator, Isometry3d
from tesseract_robotics.environment import Environment
from tesseract_robotics.geometry import Box, Cylinder, Geometry, Sphere

THREADS = (1, 2, 4, 6, 8, 12, 18)
# [m] Obstacle half-size range: small primitives, a fixture's bolts to a clamp's body.
OBSTACLE_HALF_MIN_M = 0.03
OBSTACLE_HALF_MAX_M = 0.10
# [m] Obstacles lie in a cylindrical shell around the base, inside the IRB2400's ~1.55 m reach,
# so a random joint state touches a few of them and misses most.
SHELL_RADIUS_MIN_M = 0.6
SHELL_RADIUS_MAX_M = 1.6
SHELL_Z_MIN_M = 0.0
SHELL_Z_MAX_M = 1.8
# Joint states inside this fraction of each joint's range, centred.
LIMIT_FRACTION = 0.8
# Mask id of the obstacles (any id: no contact-allowed rule reads it here).
OBSTACLE_MASK_ID = 0
# [m] Distance agreement of the batched rows with the Python path's: the same narrow phase on
# the same poses, one on a clone; ~5000 ulps at 1 m.
ROUND_OFF_M = 1e-12


def core_types() -> dict[str, int]:
    """Logical cores per performance level, by its name (macOS `hw.perflevel*`)."""

    def sysctl(key: str) -> str:
        return subprocess.run(
            ["sysctl", "-n", key], capture_output=True, text=True, check=True
        ).stdout.strip()

    levels = int(sysctl("hw.nperflevels"))
    return {
        sysctl(f"hw.perflevel{i}.name"): int(sysctl(f"hw.perflevel{i}.logicalcpu"))
        for i in range(levels)
    }


def obstacle(rng: np.random.Generator) -> Geometry:
    """A random box, sphere or cylinder of half-size in [OBSTACLE_HALF_MIN_M, OBSTACLE_HALF_MAX_M]."""
    half = rng.uniform(OBSTACLE_HALF_MIN_M, OBSTACLE_HALF_MAX_M, size=3)
    kind = rng.integers(3)
    if kind == 0:
        return Box(*(2.0 * half))
    if kind == 1:
        return Sphere(half[0])
    return Cylinder(half[0], 2.0 * half[1])


def obstacle_pose(rng: np.random.Generator) -> Isometry3d:
    """A random pose in the shell, with a random orientation."""
    radius = rng.uniform(SHELL_RADIUS_MIN_M, SHELL_RADIUS_MAX_M)
    angle = rng.uniform(-np.pi, np.pi)
    z = rng.uniform(SHELL_Z_MIN_M, SHELL_Z_MAX_M)
    q = rng.normal(size=4)
    q /= np.linalg.norm(q)
    w, x, y, zq = q
    rotation = np.array(
        [
            [1 - 2 * (y * y + zq * zq), 2 * (x * y - zq * w), 2 * (x * zq + y * w)],
            [2 * (x * y + zq * w), 1 - 2 * (x * x + zq * zq), 2 * (y * zq - x * w)],
            [2 * (x * zq - y * w), 2 * (y * zq + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = [radius * np.cos(angle), radius * np.sin(angle), z]
    return Isometry3d(matrix)


def build_scene(
    manager_name: str, obstacles: int, configs: int, seed: int
) -> tuple[DiscreteContactManager, list[str], np.ndarray]:
    """The robot's manager with the obstacles added, its moving links and their (M, K, 4, 4) poses."""
    env = Environment()
    urdf = Path(get_tesseract_support_path()) / "urdf"
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    assert env.init(urdf / "abb_irb2400.urdf", urdf / "abb_irb2400.srdf", locator)
    assert env.setActiveDiscreteContactManager(manager_name), manager_name
    manager = env.getDiscreteContactManager()
    links = [str(link) for link in manager.getActiveCollisionObjects()]
    rng = np.random.default_rng(seed)
    for i in range(obstacles):
        name = f"obstacle_{i:04d}"
        assert manager.addCollisionObject(name, OBSTACLE_MASK_ID, [obstacle(rng)], [Isometry3d()])
        manager.setCollisionObjectsTransform(name, obstacle_pose(rng))
    manager.setActiveCollisionObjects(links)
    group = env.getJointGroup("manipulator")
    limits = group.getLimits().joint_limits
    centre = 0.5 * (limits[:, 0] + limits[:, 1])
    half = 0.5 * LIMIT_FRACTION * (limits[:, 1] - limits[:, 0])
    qs = rng.uniform(centre - half, centre + half, size=(configs, group.numJoints()))
    poses = env.link_transforms_batch(group.getJointIds(), qs, links)
    return manager, links, poses


def python_path(
    manager: DiscreteContactManager, links: list[str], poses: np.ndarray, request: ContactRequest
) -> list[ContactArrays]:
    """One configuration at a time: the loop `contactTest_each` replaces."""
    out = []
    for m in range(len(poses)):
        manager.setCollisionObjectsTransform(links, poses[m])
        results = ContactResultMap()
        manager.contactTest(results, request)
        out.append(results.to_arrays())
    return out


def split(
    manager: DiscreteContactManager, links: list[str], poses: np.ndarray, request: ContactRequest
) -> dict[str, float]:
    """µs per configuration of each call of the Python path, and the glue around them."""
    clock = time.perf_counter_ns
    t_set = t_query = t_arrays = 0
    start = clock()
    for m in range(len(poses)):
        a = clock()
        manager.setCollisionObjectsTransform(links, poses[m])
        b = clock()
        results = ContactResultMap()
        c = clock()
        manager.contactTest(results, request)
        d = clock()
        results.to_arrays()
        e = clock()
        t_set += b - a
        t_query += d - c
        t_arrays += e - d
    total = clock() - start
    per = 1e-3 / len(poses)
    # The timer calls themselves (5 per configuration) are glue: they are what a loop costs.
    return {
        "transform_update_us": t_set * per,
        "query_us": t_query * per,
        "to_arrays_us": t_arrays * per,
        "glue_us": (total - t_set - t_query - t_arrays) * per,
        "total_us": total * per,
    }


def best_of(repeats: int, run: Callable[[], object]) -> float:
    """Minimum wall time of `repeats` runs, s."""
    times = []
    for _ in range(repeats):
        start = time.perf_counter()
        run()
        times.append(time.perf_counter() - start)
    return min(times)


def scaling_python(
    manager: DiscreteContactManager,
    links: list[str],
    poses: np.ndarray,
    request: ContactRequest,
    repeats: int,
) -> dict[int, float]:
    """µs per configuration of the Python path in fixed chunks on t threads, one clone each."""
    out = {}
    for t in THREADS:
        clones = [manager.clone() for _ in range(t)]
        chunks = np.array_split(poses, t)
        with ThreadPoolExecutor(t) as pool:

            def run() -> None:
                list(
                    pool.map(
                        lambda mc: python_path(mc[0], links, mc[1], request), zip(clones, chunks)
                    )
                )

            out[t] = best_of(repeats, run) * 1e6 / len(poses)
    return out


def scaling_each(
    manager: DiscreteContactManager,
    links: list[str],
    poses: np.ndarray,
    request: ContactRequest,
    repeats: int,
) -> dict[int, float]:
    """µs per configuration of `contactTest_each` on t threads."""
    return {
        t: best_of(repeats, lambda t=t: manager.contactTest_each(links, poses, request, threads=t))
        * 1e6
        / len(poses)
        for t in THREADS
    }


def check_each(
    manager: DiscreteContactManager, links: list[str], poses: np.ndarray, request: ContactRequest
) -> int:
    """Rows of `contactTest_each` against the Python path, pair for pair; returns the row count.

    Each row is keyed by its two link names in sorted order, the slot order `contactTest_each`
    gives it; distances agree to ROUND_OFF_M.
    """
    arrays, offsets = manager.contactTest_each(links, poses, request, threads=8)
    reference = python_path(manager.clone(), links, poses, request)
    assert len(offsets) == len(poses) + 1

    def rows_of(a: ContactArrays, rows: slice) -> list[tuple[str, str, float]]:
        return sorted(
            (*sorted((a.links[i].name(), a.links[j].name())), float(d))
            for (i, j), d in zip(a.link_index[rows], a.distance[rows])
        )

    for m, ref in enumerate(reference):
        got = rows_of(arrays, slice(offsets[m], offsets[m + 1]))
        want = rows_of(ref, slice(None))
        assert [g[:2] for g in got] == [w[:2] for w in want], m
        assert np.allclose([g[2] for g in got], [w[2] for w in want], rtol=0, atol=ROUND_OFF_M), m
    return int(offsets[-1])


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter
    )
    parser.add_argument("--manager", default="BulletDiscreteBVHManager")
    parser.add_argument("--obstacles", type=int, default=300)
    parser.add_argument("--configs", type=int, default=4000)
    parser.add_argument("--margin", type=float, default=0.05, help="contact threshold, m")
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--seed", type=int, default=2026)
    parser.add_argument("--each", action="store_true", help="also time contactTest_each")
    parser.add_argument("--out", type=Path, required=True, help="JSON output")
    args = parser.parse_args()

    manager, links, poses = build_scene(args.manager, args.obstacles, args.configs, args.seed)
    manager.setDefaultCollisionMargin(args.margin)
    request = ContactRequest(ContactTestType.CLOSEST)

    contacts = python_path(manager.clone(), links, poses, request)
    counts = np.array([len(a.distance) for a in contacts])
    clone_s = best_of(args.repeats, manager.clone)
    parts = min(
        (split(manager, links, poses, request) for _ in range(args.repeats)),
        key=lambda p: p["total_us"],
    )
    result: dict[str, object] = {
        "date": time.strftime("%Y-%m-%d %H:%M"),
        "machine": platform.machine(),
        "cpu": subprocess.run(
            ["sysctl", "-n", "machdep.cpu.brand_string"], capture_output=True, text=True
        ).stdout.strip(),
        "core_types": core_types(),
        "load_average": list(os.getloadavg()),
        "manager": args.manager,
        "objects": {"moving": len(links), "obstacles": args.obstacles},
        "configs": args.configs,
        "margin_m": args.margin,
        "contacts_per_config": {
            "mean": float(counts.mean()),
            "free_share": float((counts == 0).mean()),
        },
        "clone_us": clone_s * 1e6,
        "split_us": parts,
        "gil_held_share": {
            "lower": (parts["to_arrays_us"] + parts["glue_us"]) / parts["total_us"],
            "upper": 1.0 - parts["query_us"] / parts["total_us"],
        },
        "python_path_us": scaling_python(manager, links, poses, request, args.repeats),
    }
    if args.each:
        result["each_rows_checked"] = check_each(manager, links, poses, request)
        result["each_us"] = scaling_each(manager, links, poses, request, args.repeats)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
