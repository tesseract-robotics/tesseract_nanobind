"""Evidence bench for `DiscreteContactManager.contactTest_each`: M configurations in one call.

Every timing is taken under load from other processes, so no absolute time is a claim on its
own. Implementations are run in interleaved rounds: each round runs every implementation once,
in an order rotated round by round (for two, baseline and candidate alternate which goes
first), and records the load average (`os.getloadavg`) before and after it, and every run's
wall time and process CPU time (`time.process_time`, all threads). A claim is the
median and interquartile range of the per-round ratio of the reference's time to an
implementation's, over at least MIN_ROUNDS rounds; absolute times are reported with their load.

Implementations (`IMPL@THREADS`, e.g. `each@8`):

- `serial`: the Python loop `contactTest_each` replaces, one thread: per configuration
  `setCollisionObjectsTransform(ids, T[m])`, `contactTest` into a fresh `ContactResultMap`,
  `to_arrays()`.
- `static@t`: that loop on t threads, one clone each, the configurations cut into t fixed
  chunks (`np.array_split`).
- `dynamic@t`: the control. That loop on t threads, one clone each, handing out chunks of
  `--chunk` configurations from a shared counter, so a thread that finishes early takes more.
- `each@t`: `manager.contactTest_each(ids, T, request, threads=t)`: workers and clones made
  inside every call.
- `handle@t`: `ContactTestEach(manager, threads=t).run(ids, T, request)`, the handle made once:
  workers and clones kept between calls.

Thread pools and clones are made once per implementation, before any timing.

Modes:

- `msweep`: speed-up against M (default 16, 64, 256, 4000 consecutive configurations of the
  trajectory) of `dynamic@t`, `each@1`, `each@t` and `handle@t` over `serial`.
- `schedule`: a warm `handle@t` under each claim policy of `--schedules` (`cN`: N configurations
  per claim; `gN`: guided, at least N), interleaved, against the handle's default, at each M of
  `--ms`; per run the lanes' imbalance (latest lane finish over the mean finish), the tail
  (latest finish minus the median, ms) and the numbering-and-copy time.
- `paired`: baseline against candidate, e.g. `--baseline dynamic@8 --candidate each@8`. With
  `--baseline-python` / `--baseline-pythonpath` (or the candidate's), a side runs in its own
  Python process, that interpreter on that PYTHONPATH (one build against another), timed
  inside that process; the run fails if both sides import the same package directory.
- `threads`: `handle@t` and `dynamic@t` for t in 1..`--max-threads`, against `handle@1`.
- `ceiling`: the process ceiling: P independent processes, each running `each@1` over the same
  M configurations at once, P in `--procs`; speed-up P * wall(P = 1) / wall(P). Threads in one
  process do not beat what P processes with nothing shared reach on this machine.
- `scaling`: the thread sweep and the process ceiling in the same rounds, paired: each round
  runs `handle@t` for t in `--counts`, P = t independent `each@1` processes at once, and
  `dynamic@8`, in a rotated order. Per round: the threads' speed-up over `handle@1`, the
  processes' P * wall(1) / wall(P), their ratio (the share of the ceiling, a paired statistic),
  and the cores each delivered (CPU time over wall time).
- `split`: the cost split of `serial`, µs per configuration (transform update, query,
  extraction, glue).
- `profile`: `--impl` in a loop for `--seconds`, for a sampling profiler (see PROFILING).
- `smoke`: every mode above at tiny counts, one JSON (the CI smoke job).

Scenes:

- `--scene-json scene.json --traj traj.npz`: an exported scene (objects, geometries, the ACM's
  allowed pairs, active links; `scene_meshes.npz` beside it) and a trajectory npz with `poses`
  (M, K, 4, 4) and `links` (K,). The objects are put into the manager named by `--manager`,
  taken from an environment of the IRB2400 with the robot's own objects removed.
- otherwise the ABB IRB2400 of the support data (7 link hulls) against `--obstacles`
  primitives, with `--traj random` (random joint states, the scene tests/benchmarks reads) or
  `--traj sinusoid` (a smooth joint-space path: consecutive states are coherent).

Run with `pixi run bench-contact-test-each MODE ... --out FILE.json`.

PROFILING (at 8 and 18 threads; the process prints its pid to stderr):

    # macOS, sampling for 10 s:
    python scripts/bench_contact_test_each.py profile --impl each@8 --seconds 30 ... &
    sample <pid> 10 -file each8.sample.txt
    # macOS, Instruments:
    xcrun xctrace record --template 'Time Profiler' --output each8.trace --launch -- \
        "$(which python)" scripts/bench_contact_test_each.py profile --impl each@8 --seconds 20 ...
    # Linux:
    perf record -F 999 -g -o each8.perf.data -- \
        python scripts/bench_contact_test_each.py profile --impl each@8 --seconds 20 ...
    perf report -i each8.perf.data --no-children --sort symbol
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import itertools
import json
import os
import platform
import subprocess
import sys
import time
from collections.abc import Callable, Sequence
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

import tesseract_robotics
from tesseract_robotics import get_tesseract_resource_path, get_tesseract_support_path
from tesseract_robotics.build_identity import UPSTREAM_SOURCES
from tesseract_robotics.collision import (
    ContactArrays,
    ContactRequest,
    ContactResultMap,
    ContactTestEach,
    ContactTestType,
    DiscreteContactManager,
)
from tesseract_robotics.common import (
    ACMContactAllowedValidator,
    AllowedCollisionMatrix,
    GeneralResourceLocator,
    Isometry3d,
)
from tesseract_robotics.environment import Environment
from tesseract_robotics.geometry import Box, ConvexMesh, Cylinder, Geometry, Sphere

REPO = Path(__file__).resolve().parents[1]
# The owner's rule for a timing claim under load: at least this many interleaved rounds.
FIRST_CALLS = 5  # new handles timed per thread count in msweep's first-call record
MIN_ROUNDS = 20
MS_DEFAULT = (16, 64, 256, 4000)
PROCS_DEFAULT = (1, 2, 4, 8, 12, 18)
# Configurations per chunk the dynamic control hands out: 8 to 16 is the range the reworked
# handle schedules; 8 keeps the tail short at M = 16.
CHUNK_DEFAULT = 8
# Configurations the row check and the contact count read (or all, if fewer).
CHECK_CONFIGS = 256
# [m] Obstacle half-size range: small primitives, a fixture's bolts to a clamp's body.
OBSTACLE_HALF_MIN_M = 0.03
OBSTACLE_HALF_MAX_M = 0.10
# [m] Obstacles lie in a cylindrical shell around the base, inside the IRB2400's ~1.55 m reach,
# so a joint state touches a few of them and misses most.
SHELL_RADIUS_MIN_M = 0.6
SHELL_RADIUS_MAX_M = 1.6
SHELL_Z_MIN_M = 0.0
SHELL_Z_MAX_M = 1.8
# Joint states inside this fraction of each joint's range, centred.
LIMIT_FRACTION = 0.8
# The sinusoid trajectory: joint j runs SINE_PERIODS[j] periods over the M states, at a phase
# of j rad, inside LIMIT_FRACTION of its range. Coprime periods: the path does not retrace
# itself. At M = 4000 the largest joint step is 2 pi 11 / 4000 times the half range, ~0.03 rad.
SINE_PERIODS = (1, 2, 3, 5, 7, 11)
# Mask id of the added objects (any id: no contact-allowed rule reads it here).
OBSTACLE_MASK_ID = 0
# [m] Distance agreement of the batched rows with the Python path's: the same narrow phase on
# the same poses, one on a clone; ~5000 ulps at 1 m.
ROUND_OFF_M = 1e-12


class BenchError(Exception):
    """A bench argument or input file does not fit what the bench needs."""


# ---------------------------------------------------------------------------------- scenes


@dataclass
class Scene:
    """A manager with its objects in place, the K moving ids and their (M, K, 4, 4) poses."""

    manager: DiscreteContactManager
    links: list[str]
    poses: np.ndarray
    request: ContactRequest
    info: dict[str, object] = field(default_factory=dict)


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


def irb2400_environment(manager_name: str) -> Environment:
    """The IRB2400 of the support data, with `manager_name` its active discrete manager."""
    env = Environment()
    urdf = Path(get_tesseract_support_path()) / "urdf"
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    if not env.init(urdf / "abb_irb2400.urdf", urdf / "abb_irb2400.srdf", locator):
        raise BenchError("the IRB2400 environment did not initialise")
    if not env.setActiveDiscreteContactManager(manager_name):
        raise BenchError(f"no discrete contact manager {manager_name!r}")
    return env


def irb2400_states(env: Environment, configs: int, traj: str, rng: np.random.Generator):
    """The manipulator group and `configs` joint states of kind `traj` (random or sinusoid)."""
    group = env.getJointGroup("manipulator")
    limits = group.getLimits().joint_limits
    centre = 0.5 * (limits[:, 0] + limits[:, 1])
    half = 0.5 * LIMIT_FRACTION * (limits[:, 1] - limits[:, 0])
    if traj == "random":
        qs = rng.uniform(centre - half, centre + half, size=(configs, group.numJoints()))
    elif traj == "sinusoid":
        s = np.linspace(0.0, 1.0, configs)[:, None]
        j = np.arange(group.numJoints())
        periods = np.array([SINE_PERIODS[i % len(SINE_PERIODS)] for i in j])
        qs = centre + half * np.sin(2.0 * np.pi * periods * s + j)
    else:
        raise BenchError(f"--traj {traj!r}: the irb2400 scene takes random or sinusoid")
    return group, qs


def build_scene(
    manager_name: str, obstacles: int, configs: int, seed: int, traj: str = "random"
) -> tuple[DiscreteContactManager, list[str], np.ndarray]:
    """The IRB2400's manager with the obstacles added, its moving links and their (M, K, 4, 4) poses."""
    env = irb2400_environment(manager_name)
    manager = env.getDiscreteContactManager()
    links = [str(link) for link in manager.getActiveCollisionObjects()]
    rng = np.random.default_rng(seed)
    for i in range(obstacles):
        name = f"obstacle_{i:04d}"
        if not manager.addCollisionObject(name, OBSTACLE_MASK_ID, [obstacle(rng)], [Isometry3d()]):
            raise BenchError(f"{name} was not added")
        manager.setCollisionObjectsTransform(name, obstacle_pose(rng))
    manager.setActiveCollisionObjects(links)
    group, qs = irb2400_states(env, configs, traj, rng)
    poses = env.link_transforms_batch(group.getJointIds(), qs, links)
    return manager, links, np.ascontiguousarray(poses)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def exported_geometry(record: dict, meshes: dict[str, np.ndarray]) -> Geometry:
    """One geometry of an exported object."""
    kind = record["kind"]
    if kind == "convex_mesh":
        vertices = meshes[f"{record['key']}_vertices"]
        faces = meshes[f"{record['key']}_faces"].astype(np.int32)
        return ConvexMesh(list(vertices), faces, int(record["face_count"]), scale=record["scale"])
    if kind == "box":
        return Box(*record["xyz_m"])
    if kind == "cylinder":
        return Cylinder(record["radius_m"], record["length_m"])
    if kind == "sphere":
        return Sphere(record["radius_m"])
    raise BenchError(f"geometry kind {kind!r} has no loader")


def exported_scene(manager_name: str, scene_json: Path, traj: Path) -> Scene:
    """The scene of `scene_json` (and `scene_meshes.npz` beside it) with the poses of `traj`."""
    scene = json.loads(scene_json.read_text())
    meshes_path = scene_json.with_name("scene_meshes.npz")
    with np.load(meshes_path) as data:
        meshes = {k: data[k] for k in data.files}
    with np.load(traj) as data:
        poses = np.ascontiguousarray(data["poses"], dtype=np.float64)
        links = [str(x) for x in data["links"]]
    if poses.ndim != 4 or poses.shape[1:] != (len(links), 4, 4):
        raise BenchError(f"{traj}: poses {poses.shape} do not fit {len(links)} links")
    manager = irb2400_environment(manager_name).getDiscreteContactManager()
    for name in list(manager.getCollisionObjects()):
        manager.removeCollisionObject(name)
    for obj in scene["objects"]:
        geoms = [exported_geometry(g, meshes) for g in obj["geometries"]]
        locals_ = [Isometry3d(np.asarray(m)) for m in obj["local_poses"]]
        if not manager.addCollisionObject(obj["name"], OBSTACLE_MASK_ID, geoms, locals_):
            raise BenchError(f"{obj['name']} was not added")
        manager.setCollisionObjectsTransform(obj["name"], Isometry3d(np.asarray(obj["world_pose"])))
    manager.setActiveCollisionObjects(scene["active_links"])
    # An ACM may name links without geometry (a tool frame); a pair of two such names, or a
    # list in which no name is an object, is a broken export.
    names = {obj["name"] for obj in scene["objects"]}
    if not all(a in names or b in names for a, b in scene["allowed_pairs"]):
        raise BenchError(f"{scene_json}: an allowed pair names no collision object")
    acm = AllowedCollisionMatrix()
    for a, b in scene["allowed_pairs"]:
        acm.addAllowedCollision(a, b, "exported")
    manager.setContactAllowedValidator(ACMContactAllowedValidator(acm))
    info = {
        "scene_json": str(scene_json),
        "scene_json_sha256": sha256(scene_json),
        "scene_meshes_sha256": sha256(meshes_path),
        "traj": str(traj),
        "traj_sha256": sha256(traj),
        "provenance": scene.get("provenance", {}),
        "objects": len(scene["objects"]),
        "allowed_pairs": len(scene["allowed_pairs"]),
    }
    return Scene(manager, links, poses, ContactRequest(ContactTestType.CLOSEST), info)


def load_scene(args: argparse.Namespace) -> Scene:
    """The scene the flags name, at the flags' margin."""
    if args.scene_json is not None:
        if args.traj is None or not Path(args.traj).is_file():
            raise BenchError("--scene-json needs --traj FILE.npz")
        scene = exported_scene(args.manager, args.scene_json, Path(args.traj))
    else:
        traj = args.traj or "random"
        manager, links, poses = build_scene(
            args.manager, args.obstacles, args.configs, args.seed, traj
        )
        info = {"scene": "irb2400", "traj": traj, "obstacles": args.obstacles, "seed": args.seed}
        scene = Scene(manager, links, poses, ContactRequest(ContactTestType.CLOSEST), info)
    scene.manager.setDefaultCollisionMargin(args.margin)
    scene.info |= {
        "manager": args.manager,
        "moving_ids": len(scene.links),
        "configs_available": len(scene.poses),
        "margin_m": args.margin,
        "request": "CLOSEST",
    }
    return scene


# --------------------------------------------------------------------------- implementations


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


class Runner:
    """One implementation at one thread count, its clones and pool made once."""

    name: str

    def run(self, m: int) -> tuple[float, float]:
        """Wall time and process CPU time of one run over the first m configurations, s."""
        raise NotImplementedError

    def close(self) -> None:
        """Release the runner's threads or process."""


class InProcess(Runner):
    """`serial`, `static@t`, `dynamic@t`, `each@t` or `handle@t` in this process.

    `handle@t/cN` claims N configurations at a time, `handle@t/gN` guided claims of at least N
    (ContactTestEach._set_schedule); plain `handle@t` keeps the handle's default.
    """

    def __init__(self, scene: Scene, spec: str, chunk: int) -> None:
        impl, _, rest = spec.partition("@")
        t, _, schedule = rest.partition("/")
        threads = int(t) if t else 1
        runs: dict[str, Callable[[np.ndarray], object]] = {
            "serial": self._serial,
            "static": self._static,
            "dynamic": self._dynamic,
            "each": self._each,
            "handle": self._handle,
        }
        if impl not in runs:
            raise BenchError(f"{spec}: the implementation is one of {sorted(runs)}")
        if threads < 1 or (impl == "serial" and threads != 1):
            raise BenchError(f"{spec}: threads must be at least 1, and 1 for serial")
        self.name, self.scene, self.threads, self.chunk = spec, scene, threads, chunk
        threaded = impl in ("static", "dynamic")
        self.pool = ThreadPoolExecutor(threads) if threaded else None
        self.clones = [scene.manager.clone() for _ in range(threads)] if threaded else []
        self.clone = scene.manager.clone() if impl == "serial" else None
        self.handle = ContactTestEach(scene.manager, threads=threads) if impl == "handle" else None
        if schedule:
            if self.handle is None or schedule[0] not in "cg" or not schedule[1:].isdigit():
                raise BenchError(f"{spec}: a schedule is /cN or /gN, on handle@t only")
            self.handle._set_schedule(guided=schedule[0] == "g", chunk=int(schedule[1:]))
        self.last_stats: dict | None = None
        self.first_stats: dict | None = None  # the handle's first run(): the one that clones
        self._run = runs[impl]

    def _serial(self, poses: np.ndarray) -> object:
        return python_path(self.clone, self.scene.links, poses, self.scene.request)

    def _static(self, poses: np.ndarray) -> object:
        s = self.scene
        chunks = np.array_split(poses, self.threads)
        return list(
            self.pool.map(lambda c, p: python_path(c, s.links, p, s.request), self.clones, chunks)
        )

    def _dynamic(self, poses: np.ndarray) -> object:
        s, chunk = self.scene, self.chunk
        out: list[ContactArrays | None] = [None] * len(poses)
        counter = itertools.count()  # next() on it is atomic under the GIL

        def worker(clone: DiscreteContactManager) -> None:
            while (start := next(counter) * chunk) < len(poses):
                stop = min(start + chunk, len(poses))
                out[start:stop] = python_path(clone, s.links, poses[start:stop], s.request)

        list(self.pool.map(worker, self.clones))
        return out

    def _each(self, poses: np.ndarray) -> object:
        s = self.scene
        return s.manager.contactTest_each(s.links, poses, s.request, threads=self.threads)

    def _handle(self, poses: np.ndarray) -> object:
        s = self.scene
        out = self.handle.run(s.links, poses, s.request)
        self.last_stats = self.handle._stats()
        if self.first_stats is None:
            self.first_stats = self.last_stats
        return out

    def run(self, m: int) -> tuple[float, float]:
        poses = self.scene.poses[:m]
        cpu = time.process_time()
        start = time.perf_counter()
        self._run(poses)
        return time.perf_counter() - start, time.process_time() - cpu

    def close(self) -> None:
        if self.pool is not None:
            self.pool.shutdown()


def build_of() -> dict[str, str]:
    """The tesseract_robotics this process imported: version and package directory."""
    return {
        "version": tesseract_robotics.__version__,
        "path": repo_relative(Path(tesseract_robotics.__file__).resolve().parent),
    }


class Subprocess(Runner):
    """An implementation in its own Python process (`worker` mode): `python` (default: this
    interpreter) with `pythonpath` as its PYTHONPATH.

    An editable install's import hook outranks PYTHONPATH, so in this repository's pixi env a
    PYTHONPATH does not swap the build; another build needs an interpreter without the
    editable install (`python`). The worker reports the build it imported (`build`).

    Line protocol: the worker first prints its build as JSON; then the parent writes `run M`
    and the worker answers with the wall and CPU seconds of one run over the first M
    configurations, timed inside the worker.
    """

    def __init__(
        self,
        spec: str,
        scene_argv: list[str],
        label: str,
        python: str | None = None,
        pythonpath: str | None = None,
    ):
        env = dict(os.environ)
        if pythonpath is not None:
            env["PYTHONPATH"] = pythonpath
        self.name = label
        exe = python if python is not None else sys.executable
        cmd = [exe, str(Path(__file__).resolve()), "worker", "--impl", spec]
        self.proc = subprocess.Popen(
            [*cmd, *scene_argv], stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env, text=True
        )
        self.build = json.loads(self._read())

    def _read(self) -> str:
        line = self.proc.stdout.readline()
        if not line:
            raise BenchError(f"worker {self.name} exited with {self.proc.wait()}")
        return line.strip()

    def send(self, m: int) -> None:
        self.proc.stdin.write(f"run {m}\n")
        self.proc.stdin.flush()

    def receive(self) -> tuple[float, float]:
        wall, cpu = self._read().split()
        return float(wall), float(cpu)

    def run(self, m: int) -> tuple[float, float]:
        self.send(m)
        return self.receive()

    def close(self) -> None:
        self.proc.stdin.close()
        if self.proc.wait() != 0:
            raise BenchError(f"worker {self.name} exited with {self.proc.returncode}")


def worker_main(args: argparse.Namespace) -> None:
    scene = load_scene(args)
    runner = InProcess(scene, args.impl, args.chunk)
    print(json.dumps(build_of()), flush=True)
    for line in sys.stdin:
        verb, m = line.split()
        if verb != "run":
            raise BenchError(f"worker: unknown command {line!r}")
        wall, cpu = runner.run(int(m))
        print(f"{wall!r} {cpu!r}", flush=True)
    runner.close()


# ------------------------------------------------------------------------- interleaved timing


def interleave(runners: Sequence[Runner], m: int, rounds: int, warmup: int) -> list[dict]:
    """`rounds` rounds of every runner on m configurations, the order rotated each round."""
    for runner in runners:
        for _ in range(warmup):
            runner.run(m)
    records = []
    n = len(runners)
    for r in range(rounds):
        order = [(i + r) % n for i in range(n)]
        before = os.getloadavg()
        times = {runners[i].name: runners[i].run(m) for i in order}
        lanes = {
            runner.name: lane_record(runner.last_stats)
            for runner in runners
            if getattr(runner, "last_stats", None)
        }
        records.append(
            {
                "lanes": lanes,
                "round": r,
                "order": [runners[i].name for i in order],
                "loadavg_before": list(before),
                "loadavg_after": list(os.getloadavg()),
                "seconds": {name: wall for name, (wall, _) in times.items()},
                "cpu_seconds": {name: cpu for name, (_, cpu) in times.items()},
            }
        )
    return records


def lane_record(stats: dict) -> dict[str, float]:
    """A handle run's load balance: its lanes' finish times (from the call's start) and the
    imbalance max/mean of them (1.0: every lane ended at once), with the phase times."""
    finish = np.asarray(stats["lane_finish_ns"], dtype=np.float64)
    return {
        "lanes": len(finish),
        "imbalance": float(finish.max() / finish.mean()) if len(finish) else 1.0,
        "tail_ms": float((finish.max() - np.median(finish)) / 1e6) if len(finish) else 0.0,
        "clone_ms": stats["clone_ns"] / 1e6,
        "tests_ms": stats["tests_ns"] / 1e6,
        "collect_ms": stats["collect_ns"] / 1e6,
    }


def quartiles(values: Sequence[float]) -> dict[str, float]:
    q25, q50, q75 = np.quantile(np.asarray(values, dtype=np.float64), [0.25, 0.5, 0.75])
    return {"median": float(q50), "q25": float(q25), "q75": float(q75), "iqr": float(q75 - q25)}


def load_of(records: list[dict]) -> dict[str, float]:
    """The 1-minute load average the rounds ran under."""
    load = [r["loadavg_before"][0] for r in records] + [r["loadavg_after"][0] for r in records]
    return {"min": min(load), "median": float(np.median(load)), "max": max(load)}


def summarise(records: list[dict], reference: str, m: int) -> dict[str, object]:
    """Per runner: wall and CPU µs per configuration (quartiles), CPU over wall (the threads
    kept busy) and the per-round speed-up over `reference` (its wall time over the runner's;
    quartiles), with the load the rounds ran under."""
    out: dict[str, object] = {
        "configs": m,
        "rounds": len(records),
        "meets_min_rounds": len(records) >= MIN_ROUNDS,
        "reference": reference,
        "load1": load_of(records),
    }
    for name in records[0]["seconds"]:
        t = [r["seconds"][name] for r in records]
        cpu = [r["cpu_seconds"][name] for r in records]
        ratio = [r["seconds"][reference] / r["seconds"][name] for r in records]
        out[name] = {
            "us_per_config": quartiles([1e6 * x / m for x in t]),
            "cpu_us_per_config": quartiles([1e6 * x / m for x in cpu]),
            "cpu_over_wall": quartiles([c / w for c, w in zip(cpu, t)]),
            "speedup_over_reference": quartiles(ratio),
        }
    return out


def configs_of(args: argparse.Namespace, scene: Scene) -> int:
    m = int(args.m) if args.m else len(scene.poses)
    if not 1 <= m <= len(scene.poses):
        raise BenchError(f"--m {m}: the scene has {len(scene.poses)} configurations")
    return m


# ---------------------------------------------------------------------------------- modes


def mode_msweep(args: argparse.Namespace, scene: Scene) -> dict[str, object]:
    threads = (
        sorted({int(x) for x in args.threads.split(",")})
        if args.threads
        else sorted({8, usable_cpus()})
    )
    ms = [int(x) for x in args.ms.split(",")]
    if max(ms) > len(scene.poses):
        raise BenchError(f"--ms {ms}: the scene has {len(scene.poses)} configurations")
    specs = ["serial", "each@1"] + [
        f"{k}@{t}" for t in threads for k in ("dynamic", "each", "handle")
    ]
    runners = [InProcess(scene, s, args.chunk) for s in dict.fromkeys(specs)]
    out: dict[str, object] = {"threads": threads, "chunk": args.chunk, "by_m": {}}
    if args.check:
        out["rows_checked"] = check_each(
            scene, min(CHECK_CONFIGS, len(scene.poses)), max(threads), args.check_atol
        )
    for m in ms:
        records = interleave(runners, m, args.rounds, args.warmup)
        out["by_m"][str(m)] = {"summary": summarise(records, "serial", m), "records": records}
    for r in runners:
        r.close()
    out["first_call"] = first_calls(scene, threads, max(ms))
    return out


def first_calls(scene: Scene, threads: Sequence[int], m: int) -> dict[str, object]:
    """A new handle's first run() at M = m, FIRST_CALLS times per thread count: it builds its
    clones (clone_ms, on the calling thread before the lanes start) and starts its executor;
    wall and CPU time of that run(), the load beside each."""
    out: dict[str, object] = {"m": m}
    poses = scene.poses[:m]
    for t in threads:
        samples = []
        for _ in range(FIRST_CALLS):
            handle = ContactTestEach(scene.manager, threads=t)
            before = os.getloadavg()
            wall0, cpu0 = time.perf_counter(), time.process_time()
            handle.run(scene.links, poses, scene.request)
            wall, cpu = time.perf_counter() - wall0, time.process_time() - cpu0
            samples.append(
                {
                    "seconds": wall,
                    "cpu_seconds": cpu,
                    "loadavg_before": list(before),
                    **lane_record(handle._stats()),
                }
            )
            del handle
        out[f"handle@{t}"] = {
            "seconds": quartiles([x["seconds"] for x in samples]),
            "clone_ms": quartiles([x["clone_ms"] for x in samples]),
            "samples": samples,
        }
    return out


def mode_schedule(args: argparse.Namespace, scene: Scene) -> dict[str, object]:
    """The handle under each claim policy, interleaved, against its default (`handle@t`)."""
    threads = (
        sorted({int(x) for x in args.threads.split(",")})
        if args.threads
        else sorted({8, usable_cpus()})
    )
    ms = [int(x) for x in args.ms.split(",")]
    if max(ms) > len(scene.poses):
        raise BenchError(f"--ms {ms}: the scene has {len(scene.poses)} configurations")
    schedules = args.schedules.split(",")
    out: dict[str, object] = {"threads": threads, "schedules": schedules, "by_m": {}}
    for t in threads:
        specs = [f"handle@{t}"] + [f"handle@{t}/{s}" for s in schedules]
        runners = [InProcess(scene, s, args.chunk) for s in specs]
        for m in ms:
            records = interleave(runners, m, args.rounds, args.warmup)
            summary = summarise(records, f"handle@{t}", m)
            for spec in specs:
                summary[spec]["imbalance"] = quartiles(
                    [r["lanes"][spec]["imbalance"] for r in records]
                )
                summary[spec]["tail_ms"] = quartiles([r["lanes"][spec]["tail_ms"] for r in records])
                summary[spec]["collect_ms"] = quartiles(
                    [r["lanes"][spec]["collect_ms"] for r in records]
                )
            out["by_m"][f"{t}/{m}"] = {"summary": summary, "records": records}
        for r in runners:
            r.close()
    return out


def mode_paired(args: argparse.Namespace, scene: Scene) -> dict[str, object]:
    sides: list[Runner] = []
    builds: dict[str, dict[str, str]] = {}
    setup = {
        "baseline": (args.baseline, args.baseline_python, args.baseline_pythonpath),
        "candidate": (args.candidate, args.candidate_python, args.candidate_pythonpath),
    }
    for label, (spec, python, path) in setup.items():
        if python is None and path is None:
            runner: Runner = InProcess(scene, spec, args.chunk)
            runner.name = f"{label}:{spec}"
            builds[label] = build_of()
        else:
            runner = Subprocess(spec, scene_argv(args), f"{label}:{spec}", python, path)
            builds[label] = runner.build
        sides.append(runner)
    own = {k for k, (_, python, path) in setup.items() if python is not None or path is not None}
    if own and builds["baseline"]["path"] == builds["candidate"]["path"]:
        raise BenchError(
            f"a side asked for its own build, but both import {builds['baseline']['path']}"
        )
    m = configs_of(args, scene)
    records = interleave(sides, m, args.rounds, args.warmup)
    out = {
        label: {"impl": spec, "python": python, "pythonpath": path, "build": builds[label]}
        for label, (spec, python, path) in setup.items()
    }
    out |= {"summary": summarise(records, sides[0].name, m), "records": records}
    for r in sides:
        r.close()
    return out


def mode_threads(args: argparse.Namespace, scene: Scene) -> dict[str, object]:
    ts = list(range(1, args.max_threads + 1))
    runners = [InProcess(scene, f"{k}@{t}", args.chunk) for t in ts for k in ("handle", "dynamic")]
    m = configs_of(args, scene)
    records = interleave(runners, m, args.rounds, args.warmup)
    for r in runners:
        r.close()
    return {"threads": ts, "summary": summarise(records, "handle@1", m), "records": records}


def mode_ceiling(args: argparse.Namespace, scene: Scene) -> dict[str, object]:
    procs = [int(x) for x in args.procs.split(",")]
    if 1 not in procs:
        raise BenchError("--procs must include 1: the speed-up is against one process")
    m = configs_of(args, scene)
    argv = scene_argv(args)
    workers = [Subprocess("each@1", argv, f"proc{i}") for i in range(max(procs))]
    for w in workers:
        for _ in range(args.warmup):
            w.run(m)
    records = []
    for r in range(args.rounds):
        order = procs[r % len(procs) :] + procs[: r % len(procs)]
        before = os.getloadavg()
        wall: dict[str, float] = {}
        inner: dict[str, list[float]] = {}
        for p in order:
            start = time.perf_counter()
            for w in workers[:p]:
                w.send(m)
            inner[str(p)] = [w.receive()[0] for w in workers[:p]]
            wall[str(p)] = time.perf_counter() - start
        records.append(
            {
                "round": r,
                "order": order,
                "loadavg_before": list(before),
                "loadavg_after": list(os.getloadavg()),
                "wall_s": wall,
                "per_process_s": inner,
            }
        )
    for w in workers:
        w.close()
    summary = {
        str(p): {
            "speedup_over_one_process": quartiles(
                [p * rec["wall_s"]["1"] / rec["wall_s"][str(p)] for rec in records]
            )
        }
        for p in procs
    }
    return {
        "procs": procs,
        "configs": m,
        "rounds": len(records),
        "meets_min_rounds": len(records) >= MIN_ROUNDS,
        "load1": load_of(records),
        "summary": summary,
        "records": records,
    }


def mode_scaling(args: argparse.Namespace, scene: Scene) -> dict[str, object]:
    counts = sorted({int(x) for x in args.counts.split(",")})
    if counts[0] != 1:
        raise BenchError("--counts must include 1: speed-ups are against one thread or process")
    m = configs_of(args, scene)
    argv = scene_argv(args)
    threads = {t: InProcess(scene, f"handle@{t}", args.chunk) for t in counts}
    control = InProcess(scene, "dynamic@8", args.chunk)
    procs = [Subprocess("each@1", argv, f"proc{i}") for i in range(max(counts))]
    for runner in [*threads.values(), control, *procs]:
        for _ in range(args.warmup):
            runner.run(m)

    def ceiling(p: int) -> tuple[float, float]:
        start = time.perf_counter()
        for w in procs[:p]:
            w.send(m)
        cpu = sum(w.receive()[1] for w in procs[:p])
        return time.perf_counter() - start, cpu

    items: list[tuple[str, Callable[[], tuple[float, float]]]] = [
        *((f"handle@{t}", lambda r=threads[t]: r.run(m)) for t in counts),
        *((f"procs@{p}", lambda p=p: ceiling(p)) for p in counts),
        ("dynamic@8", lambda: control.run(m)),
    ]
    records = []
    for r in range(args.rounds):
        order = items[r % len(items) :] + items[: r % len(items)]
        before = os.getloadavg()
        times = {name: run() for name, run in order}
        records.append(
            {
                "round": r,
                "order": [name for name, _ in order],
                "loadavg_before": list(before),
                "loadavg_after": list(os.getloadavg()),
                "seconds": {name: wall for name, (wall, _) in times.items()},
                "cpu_seconds": {name: cpu for name, (_, cpu) in times.items()},
            }
        )
    for runner in [*threads.values(), control, *procs]:
        runner.close()

    def per_round(f: Callable[[dict], float]) -> dict[str, float]:
        return quartiles([f(rec) for rec in records])

    def cores(name: str) -> dict[str, float]:
        return per_round(lambda rec: rec["cpu_seconds"][name] / rec["seconds"][name])

    def thread_speedup(rec: dict, t: int) -> float:
        return rec["seconds"]["handle@1"] / rec["seconds"][f"handle@{t}"]

    def proc_speedup(rec: dict, p: int) -> float:
        return p * rec["seconds"]["procs@1"] / rec["seconds"][f"procs@{p}"]

    summary = {
        str(t): {
            "handle_speedup_over_one_thread": per_round(lambda rec, t=t: thread_speedup(rec, t)),
            "ceiling_speedup_over_one_process": per_round(lambda rec, t=t: proc_speedup(rec, t)),
            "handle_share_of_ceiling": per_round(
                lambda rec, t=t: thread_speedup(rec, t) / proc_speedup(rec, t)
            ),
            "handle_cores_delivered": cores(f"handle@{t}"),
            "ceiling_cores_delivered": cores(f"procs@{t}"),
        }
        for t in counts
    }
    summary["dynamic@8"] = {
        "speedup_of_handle_at_8_over_it": per_round(
            lambda rec: rec["seconds"]["dynamic@8"] / rec["seconds"]["handle@8"]
        )
        if 8 in counts
        else None,
        "cpu_of_it_over_handle_at_8": per_round(
            lambda rec: rec["cpu_seconds"]["dynamic@8"] / rec["cpu_seconds"]["handle@8"]
        )
        if 8 in counts
        else None,
        "cores_delivered": cores("dynamic@8"),
    }
    return {
        "counts": counts,
        "configs": m,
        "rounds": len(records),
        "meets_min_rounds": len(records) >= MIN_ROUNDS,
        "load1": load_of(records),
        "summary": summary,
        "records": records,
    }


def mode_split(args: argparse.Namespace, scene: Scene) -> dict[str, object]:
    """µs per configuration of each call of the Python path, and the glue around them."""
    clock = time.perf_counter_ns
    manager, links, request = scene.manager.clone(), scene.links, scene.request
    m = configs_of(args, scene)
    poses = scene.poses[:m]
    runs = []
    for _ in range(args.rounds):
        t_set = t_query = t_arrays = 0
        before = os.getloadavg()
        start = clock()
        for k in range(m):
            a = clock()
            manager.setCollisionObjectsTransform(links, poses[k])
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
        per = 1e-3 / m
        # The timer calls themselves (5 per configuration) are glue: they are what a loop costs.
        runs.append(
            {
                "transform_update_us": t_set * per,
                "query_us": t_query * per,
                "to_arrays_us": t_arrays * per,
                "glue_us": (total - t_set - t_query - t_arrays) * per,
                "total_us": total * per,
                "loadavg_before": list(before),
            }
        )
    keys = [k for k in runs[0] if k != "loadavg_before"]
    return {
        "configs": m,
        "runs": runs,
        "quartiles": {k: quartiles([r[k] for r in runs]) for k in keys},
    }


def mode_profile(args: argparse.Namespace, scene: Scene) -> dict[str, object]:
    runner = InProcess(scene, args.impl, args.chunk)
    m = configs_of(args, scene)
    print(f"pid {os.getpid()}: {args.impl} on {m} configurations", file=sys.stderr, flush=True)
    if args.attach_wait_s > 0:
        time.sleep(args.attach_wait_s)  # time to attach `sample` or `perf -p` before the loop
    before = os.getloadavg()
    deadline = time.perf_counter() + args.seconds
    times = []
    while time.perf_counter() < deadline:
        times.append(runner.run(m)[0])
    runner.close()
    return {
        "impl": args.impl,
        "configs": m,
        "runs": len(times),
        "loadavg_before": list(before),
        "loadavg_after": list(os.getloadavg()),
        "us_per_config": quartiles([1e6 * t / m for t in times]),
    }


def mode_smoke(args: argparse.Namespace, scene: Scene) -> dict[str, object]:
    """Every mode at tiny counts (`--rounds`, `--warmup` as given), 1 and 2 threads."""
    small = argparse.Namespace(**vars(args))
    m = min(64, len(scene.poses))
    small.ms = ",".join(str(k) for k in (16, m) if k <= len(scene.poses))
    small.threads, small.check, small.m = "1,2", True, str(m)
    small.baseline, small.candidate = "dynamic@2", "handle@2"
    small.baseline_pythonpath = small.candidate_pythonpath = None
    small.baseline_python = small.candidate_python = None
    small.max_threads, small.procs, small.counts = 2, "1,2", "1,2"
    small.impl, small.seconds, small.attach_wait_s = "handle@2", 0.2, 0.0
    small.schedules = "c1,g4"
    modes = {
        "msweep": mode_msweep,
        "schedule": mode_schedule,
        "paired": mode_paired,
        "threads": mode_threads,
        "ceiling": mode_ceiling,
        "scaling": mode_scaling,
        "split": mode_split,
        "profile": mode_profile,
    }
    return {name: fn(small, scene) for name, fn in modes.items()}


def check_each(scene: Scene, m: int, threads: int, atol_m: float) -> dict[str, object]:
    """Rows of `contactTest_each` against the Python path, pair for pair.

    Each row is keyed by its two link names in sorted order; the pairs must match exactly and
    the distances to `atol_m`. Returns the row count and the largest distance difference.
    """
    s = scene
    worst = 0.0
    poses = s.poses[:m]
    arrays, offsets = s.manager.contactTest_each(s.links, poses, s.request, threads=threads)
    reference = python_path(s.manager.clone(), s.links, poses, s.request)
    if len(offsets) != m + 1:
        raise BenchError(f"offsets has {len(offsets)} entries for {m} configurations")

    def rows_of(a: ContactArrays, rows: slice) -> list[tuple[str, str, float]]:
        return sorted(
            (*sorted((a.links[i].name(), a.links[j].name())), float(d))
            for (i, j), d in zip(a.link_index[rows], a.distance[rows])
        )

    for k, ref in enumerate(reference):
        got = rows_of(arrays, slice(offsets[k], offsets[k + 1]))
        want = rows_of(ref, slice(None))
        if [g[:2] for g in got] != [w[:2] for w in want]:
            raise BenchError(f"configuration {k}: pairs {got} differ from the loop's {want}")
        diff = np.abs(np.subtract([g[2] for g in got], [w[2] for w in want]))
        if diff.size and float(diff.max()) > atol_m:
            raise BenchError(
                f"configuration {k}: distances differ by {float(diff.max()):.3e} m > {atol_m} m"
            )
        worst = max(worst, float(diff.max()) if diff.size else 0.0)
    return {
        "configs": m,
        "threads": threads,
        "rows": int(offsets[-1]),
        "atol_m": atol_m,
        "max_abs_distance_diff_m": worst,
    }


# --------------------------------------------------------------------------- machine record


def repo_relative(path: Path) -> str:
    """`path` relative to the repository where it lies inside it (a record carries no home
    directory or checkout location), else as given."""
    resolved = path.resolve()
    if resolved.is_relative_to(REPO):
        return str(resolved.relative_to(REPO))
    return str(path)


def usable_cpus() -> int:
    """CPUs this process may run on: its affinity mask where the OS has one, else all."""
    if hasattr(os, "sched_getaffinity"):
        return len(os.sched_getaffinity(0))
    count = os.cpu_count()
    if count is None:
        raise BenchError("the OS reports no CPU count")
    return count


def sysctl(key: str) -> str:
    return subprocess.run(
        ["sysctl", "-n", key], capture_output=True, text=True, check=True
    ).stdout.strip()


def cpu_model() -> str:
    """The CPU's name: sysctl on macOS, /proc/cpuinfo on Linux, platform elsewhere."""
    if sys.platform == "darwin":
        return sysctl("machdep.cpu.brand_string")
    cpuinfo = Path("/proc/cpuinfo")
    if cpuinfo.is_file():
        for line in cpuinfo.read_text().splitlines():
            if line.startswith(("model name", "Model")):
                return line.split(":", 1)[1].strip()
    return platform.processor()


def core_types() -> dict[str, int]:
    """Logical cores per performance level (macOS `hw.perflevel*`); empty elsewhere."""
    if sys.platform != "darwin":
        return {}
    return {
        sysctl(f"hw.perflevel{i}.name"): int(sysctl(f"hw.perflevel{i}.logicalcpu"))
        for i in range(int(sysctl("hw.nperflevels")))
    }


def machine() -> dict[str, object]:
    """Where and on what the bench ran."""
    git = None
    if (REPO / ".git").exists():
        git = subprocess.run(
            ["git", "-C", str(REPO), "describe", "--always", "--dirty", "--long"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
    return {
        "date": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "platform": platform.platform(),
        "machine": platform.machine(),
        "cpu": cpu_model(),
        "core_types": core_types(),
        "logical_cpus": os.cpu_count(),
        "usable_cpus": usable_cpus(),
        "python": sys.version.split()[0],
        "versions": {
            "tesseract_robotics": tesseract_robotics.__version__,
            "tesseract_robotics_path": repo_relative(Path(tesseract_robotics.__file__).parent),
            "numpy": importlib.metadata.version("numpy"),
            "upstream": {u.repository: u.sha for u in UPSTREAM_SOURCES},
            "bench_source_git": git,
        },
    }


# ------------------------------------------------------------------------------------ CLI

SCENE_FLAGS = ("manager", "obstacles", "configs", "margin", "seed", "scene_json", "traj", "chunk")


def scene_argv(args: argparse.Namespace) -> list[str]:
    """The scene flags of `args`, for a worker process to load the same scene."""
    argv = []
    for name in SCENE_FLAGS:
        value = getattr(args, name)
        if value is not None:
            argv += [f"--{name.replace('_', '-')}", str(value)]
    return argv


def add_scene_flags(p: argparse.ArgumentParser) -> None:
    p.add_argument("--manager", default="CoalDiscreteBVHManager")
    p.add_argument("--scene-json", type=Path, default=None, help="exported scene (scene.json)")
    p.add_argument(
        "--traj",
        default=None,
        help="irb2400: random (default) or sinusoid; with --scene-json: the trajectory .npz",
    )
    p.add_argument("--obstacles", type=int, default=300, help="irb2400: primitives")
    p.add_argument("--configs", type=int, default=4000, help="irb2400: configurations")
    p.add_argument("--margin", type=float, default=0.05, help="contact threshold, m")
    p.add_argument("--seed", type=int, default=2026)
    p.add_argument("--chunk", type=int, default=CHUNK_DEFAULT, help="dynamic control's chunk")


def parser() -> argparse.ArgumentParser:
    top = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter
    )
    sub = top.add_subparsers(dest="mode", required=True)
    modes = {
        "msweep": "speed-up against M",
        "schedule": "the handle's claim policies against its default",
        "paired": "baseline against candidate, interleaved",
        "threads": "thread sweep 1..--max-threads",
        "ceiling": "the process ceiling",
        "scaling": "threads and the process ceiling, paired in the same rounds",
        "split": "cost split of the Python loop",
        "profile": "a loop for a sampling profiler",
        "smoke": "every mode at tiny counts",
        "worker": "internal: one implementation behind a line protocol",
    }
    for name, help_ in modes.items():
        p = sub.add_parser(name, help=help_)
        add_scene_flags(p)
        p.add_argument("--rounds", type=int, default=MIN_ROUNDS, help="interleaved rounds")
        p.add_argument("--warmup", type=int, default=1, help="untimed runs per implementation")
        p.add_argument("--m", default=None, help="configurations (default: all)")
        p.add_argument(
            "--check-atol",
            type=float,
            default=ROUND_OFF_M,
            help="m; distance agreement of the row check (msweep --check, smoke)",
        )
        if name != "worker":
            p.add_argument("--out", type=Path, required=True, help="JSON output")
    msweep = sub.choices["msweep"]
    msweep.add_argument("--ms", default=",".join(map(str, MS_DEFAULT)))
    msweep.add_argument("--threads", default=None, help="comma list; default 8 and all usable")
    msweep.add_argument("--check", action="store_true", help="check rows against the loop")
    schedule = sub.choices["schedule"]
    schedule.add_argument("--ms", default="256,4000")
    schedule.add_argument("--threads", default=None, help="comma list; default 8 and all usable")
    schedule.add_argument("--schedules", default="c1,c4,c16,c32,g4,g8")
    paired = sub.choices["paired"]
    paired.add_argument("--baseline", default="dynamic@8")
    paired.add_argument("--candidate", default="each@8")
    paired.add_argument("--baseline-pythonpath", default=None)
    paired.add_argument("--candidate-pythonpath", default=None)
    paired.add_argument("--baseline-python", default=None, help="interpreter of the baseline")
    paired.add_argument("--candidate-python", default=None, help="interpreter of the candidate")
    sub.choices["threads"].add_argument("--max-threads", type=int, default=18)
    sub.choices["ceiling"].add_argument("--procs", default=",".join(map(str, PROCS_DEFAULT)))
    sub.choices["scaling"].add_argument("--counts", default=",".join(map(str, PROCS_DEFAULT)))
    for name in ("profile", "worker"):
        sub.choices[name].add_argument("--impl", default="each@8")
    sub.choices["profile"].add_argument("--seconds", type=float, default=20.0)
    sub.choices["profile"].add_argument("--attach-wait-s", type=float, default=0.0)
    return top


def main() -> None:
    args = parser().parse_args()
    if args.mode == "worker":
        worker_main(args)
        return
    modes = {
        "msweep": mode_msweep,
        "schedule": mode_schedule,
        "paired": mode_paired,
        "threads": mode_threads,
        "ceiling": mode_ceiling,
        "scaling": mode_scaling,
        "split": mode_split,
        "profile": mode_profile,
        "smoke": mode_smoke,
    }
    record: dict[str, object] = {"mode": args.mode, "argv": sys.argv[1:], "machine": machine()}
    record["load_start"] = list(os.getloadavg())
    scene = load_scene(args)
    first = scene.poses[: min(CHECK_CONFIGS, len(scene.poses))]
    contacts = np.array(
        [
            len(a.distance)
            for a in python_path(scene.manager.clone(), scene.links, first, scene.request)
        ]
    )
    scene.info["contacts_per_config_first_256"] = {
        "mean": float(contacts.mean()),
        "free_share": float((contacts == 0).mean()),
    }
    record["scene"] = scene.info
    record["result"] = modes[args.mode](args, scene)
    record["load_end"] = list(os.getloadavg())
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(record, indent=1) + "\n")
    print(json.dumps({k: record[k] for k in ("mode", "load_start", "load_end", "scene")}, indent=1))


if __name__ == "__main__":
    main()
