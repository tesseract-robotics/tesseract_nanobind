"""Regenerate the figures of docs/examples/ompl.md from runs of the clearance example (#362).

Every figure is drawn from data, never by hand:

- `ompl-scene.png`, `ompl-clearance.png` and `ompl-cost-vs-time.png` come from runs of the
  example's own scene, profiles and cases (`freespace_clearance_objective_example`), each in its
  own process (`--run NAME`), planned with one planner on `FIGURE_SEED`. One planner is what a
  seed pins within one build (#103, `example.OMPL_SEED_REACHES_PLANNER`); the example runs two, which
  race, so its runs are not reproducible. Wall times are not pinned by anything: they
  are one run's, at the load the measurement file records.
- `ompl-per-seed.png` plots `build/ompl_seed_report/rows.json`, the rows of the page's per-seed
  table (`pixi run ompl-seed-report`); this script does not re-plan them.

No binding reports the cost of the path the optimize loop holds after each solve: OMPL's
intermediate-solution callback is not bound (the planner takes it to feed `cost_convergence`), and
RRTConnect reports nothing through it. The cost-versus-time figure is therefore a ladder of fresh
processes on one seed, rung `k` stopped after `k` solutions (`max_solutions = k`) under the
`threshold` case's objective with no threshold (`-inf`, never met), so each rung plans and
prices as the `threshold` case does until its loop would stop. With one seeded RRTConnect planner
rung `k` holds the path the uncapped loop holds after its k-th solution. The solution count at
which the `threshold` case stops is found by search (`first_true`): the case run with
`max_solutions = k` ends `OBJECTIVE_SATISFIED` exactly when `k` reaches it.
`check_ladder_consistency` refuses the figure when an early-ending run's path is on no rung.

Usage: `pixi run ompl-docs-figures` plans every run (one process
each, serial), writes `MEASURE_FILE` and the PNGs. `--plot-only` re-plots from `MEASURE_FILE`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from collections.abc import Callable, Mapping, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # files only: never open a window

import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402
from scipy.spatial import ConvexHull  # noqa: E402

SCRIPTS_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPTS_DIR.parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import ompl_seed_report as report  # noqa: E402
from ompl_path_cost import CUBE_LINKS, path_cost  # noqa: E402

from tesseract_robotics.collision import (  # noqa: E402
    ContactRequest,
    ContactResultMap,
    ContactResultVector,
    ContactTestType,
)
from tesseract_robotics.common import CollisionMarginData  # noqa: E402
from tesseract_robotics.motion_planners_ompl import (  # noqa: E402
    OMPLRealVectorMoveProfile,
    RNG_setSeed,
)
from tesseract_robotics.motion_planners_ompl.termination import (  # noqa: E402
    parse_termination_reasons,
)
from tesseract_robotics.planning import Pose, TaskComposer  # noqa: E402

example = report.example

FIGURE_DIR = REPO_ROOT / "docs" / "assets" / "ompl"
SCENE_FIGURE = "ompl-scene.png"
CLEARANCE_FIGURE = "ompl-clearance.png"
COST_TIME_FIGURE = "ompl-cost-vs-time.png"
PER_SEED_FIGURE = "ompl-per-seed.png"
# Every PNG this script writes; the page references exactly these (tests/scripts).
FIGURES = (SCENE_FIGURE, CLEARANCE_FIGURE, COST_TIME_FIGURE, PER_SEED_FIGURE)
MEASURE_FILE = REPO_ROOT / "build" / "ompl_docs_figures" / "runs.json"
SEED_REPORT_ROWS = REPO_ROOT / report.DEFAULT_OUT_DIR / "rows.json"

# The seed of every planned run. With one planner it pins the plan within one build (#103; picked
# on libc++, macOS arm64: another standard library draws another stream). Seed 1 is one whose
# one-planner first path misses COST_THRESHOLD and a later path meets it (the page's note), so
# the cost-versus-time figure shows the loop improving.
FIGURE_SEED = 1
FIGURE_PLANNERS = 1
MANIPULATOR = "manipulator"
TCP_LINK = "tool0"

# The example's three cases, then two runs that end on the reasons the cases do not.
CASES = ("default", "threshold", "convergence")
FIRST_SOLUTION_RUN = "first_solution"  # optimize = False
SOLVER_THRESHOLD_RUN = "solver_threshold"  # solver_config.cost_threshold, not the objective's
FIXED_RUNS = (*CASES, FIRST_SOLUTION_RUN, SOLVER_THRESHOLD_RUN)
# Run `<prefix><k>` stops after k solutions: a ladder rung (threshold objective, never met) or a
# search probe (the `threshold` case itself).
LADDER_PREFIX = "ladder_"
SEARCH_PREFIX = "search_"
# Solutions per ladder rung, before the search adds the rungs around the threshold's count. Rung
# 10 is where the default OMPLCostConvergence fires; the rest roughly double until the 10 s cap
# ends a rung first, after which no larger rung is planned.
LADDER_SOLUTIONS = (1, 2, 3, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000)
CONVERGENCE_SOLUTIONS = 10  # OMPLCostConvergence()'s solutions_window
TIME_LIMIT = "TIME_LIMIT"
OBJECTIVE_SATISFIED = "OBJECTIVE_SATISFIED"

# s: one child's planning (capped at planning_time, priced) plus the rest of the child, the
# bound `ompl_seed_report` derives for a one-case child.
CHILD_TIMEOUT_S = example.PLANNING_TIME_S + report.CASE_PRICE_BOUND_S + example.CHILD_OVERHEAD_S
# 1-minute load average above which planning waits (the brief's gate on this 10-core machine;
# the page's per-seed run ran at 100 to 293).
MAX_LOAD_1MIN = 60.0
# s: poll period while waiting for the load to fall.
LOAD_POLL_S = 30.0

MM_PER_M = 1000.0
PERCENT = 100.0
# Okabe-Ito colours, checked for colour-blind separation (worst adjacent pair deutan Delta E 11.0).
CASE_COLOURS = {"default": "#0072B2", "threshold": "#D55E00", "convergence": "#009E73"}
CASE_MARKERS = {"default": "o", "threshold": "s", "convergence": "^"}
REASON_COLOURS = {
    "FIRST_SOLUTION": "#56B4E9",
    "OBJECTIVE_SATISFIED": "#D55E00",
    "COST_THRESHOLD": "#CC79A7",
    "COST_CONVERGED": "#009E73",
    "TIME_LIMIT": "#0072B2",
}
INK = "#222222"
MUTED = "#777777"
CUBE_FACE = "#BBBBBB"
# inch: wide enough that 150 dpi gives 1500 px, the docs theme's widest content column.
FIGURE_WIDTH_IN = 10.0
FIGURE_DPI = 150
# pt: type sizes, chosen so a 10 in figure shown at the 800 px content width stays legible.
BODY_PT = 13
NOTE_PT = 11
SMALL_PT = 10
# Line width and style per case, widest first: `threshold` and `convergence` can return one path.
CASE_LINE_WIDTHS = {"default": 4.5, "threshold": 3.0, "convergence": 1.5}
CASE_LINE_STYLES = {"default": "-", "threshold": "-", "convergence": (0, (4, 2))}
# Figure share (left, bottom, right, top) the axes fill; the bottom strip holds the provenance.
FIGURE_PLOT_AREA = (0.0, 0.03, 1.0, 1.0)
# The scene keeps a wider bottom strip for its legend.
SCENE_PLOT_AREA = (0.0, 0.2, 1.0, 1.0)
# mm: top of the clearance plot. Every seed-1 path stays below 100 mm; D = 300 mm is noted.
CLEARANCE_PLOT_TOP_MM = 120.0
# rad: room under the lowest price for its value label.
PRICE_PLOT_PAD_RAD = 0.03
# Factor past the last ladder point the time axis extends, so the right labels fit.
COST_PLOT_RIGHT_PAD = 3.0
# s: top of the per-seed time axis, room above the 10 s cap for the range label.
PER_SEED_TIME_TOP_S = 60.0
TICK_ROTATION_DEG = 20
# pt offsets (x, y) and alignment of each end marker's label in the cost-versus-time figure,
# placed by hand so the labels do not collide; the points they label are data.
END_LABEL_OFFSETS_PT = {
    FIRST_SOLUTION_RUN: (20, -30, "left"),
    "convergence": (20, -45, "left"),
    "threshold": (-15, -60, "right"),
    SOLVER_THRESHOLD_RUN: (25, 60, "left"),
    "default": (-10, 25, "right"),
}
# The strip plot's horizontal spread of one category's points (axis units, categories 1 apart).
STRIP_SPREAD = 0.3


class ChildRunError(RuntimeError):
    """A run's child process failed or hung; the message carries what it printed."""


class LadderInconsistentError(RuntimeError):
    """An early-ending run's OMPL path is on no ladder rung."""


class MeasurementMissingError(FileNotFoundError):
    """A file the plots read does not exist; the message names the command that writes it."""


class UnknownRunError(KeyError):
    """A run name that is no fixed run, no ladder rung and no search probe."""


class SearchBoundError(RuntimeError):
    """The search for the first satisfying count passed its bound without a satisfying count."""


@dataclass(frozen=True)
class PathTrace:
    """A path densified in joint space, with what the figures draw of it.

    Attributes:
        fraction: Each sample's share of the path's joint-space length, 0 to 1.
        tcp_m: `TCP_LINK`'s position per sample, world frame (m), shape (n, 3).
        cube_distance_m: Raw distance to the nearest cube per sample (m), negative in
            penetration, capped at `example.CLEARANCE_REPORT_DISTANCE_M` where none is within it.
    """

    fraction: list[float]
    tcp_m: list[list[float]]
    cube_distance_m: list[float]


@dataclass(frozen=True)
class RunRecord:
    """One planned run.

    Attributes:
        name: A fixed run, `ladder_<k>` or `search_<k>`.
        termination: The OMPL node's reasons, tokens joined by ", ".
        ompl_elapsed_s: The OMPL node's elapsed time (s).
        ompl_positions: The OMPL path's states (rad).
        cost_rad: The OMPL path's price under the `threshold` objective (rad).
        length_rad: The OMPL path's joint-space length (rad).
        ompl_trace: The OMPL path densified; only the cases carry one.
        final_trace: TrajOptIfopt's final path densified; only the cases carry one.
    """

    name: str
    termination: str
    ompl_elapsed_s: float
    ompl_positions: list[list[float]]
    cost_rad: float
    length_rad: float
    ompl_trace: PathTrace | None
    final_trace: PathTrace | None


def counted_name(prefix: str, solutions: int) -> str:
    """The run name that stops after `solutions` solutions."""
    return f"{prefix}{solutions}"


def parse_run(name: str) -> tuple[str, int | None]:
    """A run name's kind (a fixed run's name, or a prefix) and its solution count.

    Raises:
        UnknownRunError: `name` is no run.
    """
    if name in FIXED_RUNS:
        return name, None
    for prefix in (LADDER_PREFIX, SEARCH_PREFIX):
        count = name[len(prefix) :]
        if name.startswith(prefix) and count.isdigit() and int(count) >= 1:
            return prefix, int(count)
    raise UnknownRunError(name)


def first_true(predicate: Callable[[int], bool], bound: int) -> int:
    """The smallest k >= 1 with `predicate(k)`, for a predicate false below it and true above.

    Doubles from 1 until the predicate holds, then bisects; each k is evaluated at most once.

    Raises:
        SearchBoundError: no k up to `bound` satisfies the predicate.
    """
    false_below, k = 0, 1
    while not predicate(k):
        false_below = k
        if k >= bound:
            raise SearchBoundError(f"no count up to {bound} satisfies the predicate")
        k = min(2 * k, bound)
    true_at = k
    while true_at - false_below > 1:
        middle = (false_below + true_at) // 2
        if predicate(middle):
            true_at = middle
        else:
            false_below = middle
    return true_at


def densify(positions: np.ndarray, step_rad: float) -> tuple[np.ndarray, np.ndarray]:
    """Interpolate a joint path so no joint moves more than `step_rad` between samples.

    The example's clearance scan steps the same way (`closest_approaches`).

    Args:
        positions: States, shape (n, dof), n >= 2.
        step_rad: Largest per-joint move between samples (rad).

    Returns:
        The samples, shape (m, dof), and each one's share of the joint-space length, 0 to 1.
    """
    samples = [positions[0]]
    for start, end in zip(positions[:-1], positions[1:]):
        steps = max(1, int(np.ceil(np.max(np.abs(end - start)) / step_rad)))
        for fraction in np.linspace(0.0, 1.0, steps + 1)[1:]:
            samples.append(start + fraction * (end - start))
    stacked = np.asarray(samples)
    arc = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(stacked, axis=0), axis=1))))
    return stacked, arc / arc[-1]


def penetration_span(fraction: Sequence[float], distance_m: Sequence[float]) -> tuple[float, float]:
    """The first and last path share at which the distance is negative (penetration).

    Raises:
        ValueError: no sample penetrates.
    """
    inside = [f for f, d in zip(fraction, distance_m, strict=True) if d < 0.0]
    if not inside:
        raise ValueError("no sample penetrates")
    return inside[0], inside[-1]


def cube_corners_m(
    edge_m: float, centre_m: Sequence[float], rpy_rad: Sequence[float]
) -> np.ndarray:
    """A cube's eight corners in the world frame (m), posed as the example poses it."""
    half = edge_m / 2.0
    signs = (-half, half)
    local = np.array([[sx, sy, sz] for sx in signs for sy in signs for sz in signs])
    matrix = np.asarray(Pose.from_xyz_rpy(centre_m, rpy_rad).matrix)
    return local @ matrix[:3, :3].T + matrix[:3, 3]


def projected_outline(points: np.ndarray, axes: tuple[int, int]) -> np.ndarray:
    """The convex outline of `points` projected onto two world axes, counter-clockwise."""
    plane = points[:, list(axes)]
    return plane[ConvexHull(plane).vertices]


def strip_offsets(count: int) -> np.ndarray:
    """Evenly spread horizontal offsets for `count` points of one strip-plot category."""
    if count == 1:
        return np.zeros(1)
    return np.linspace(-STRIP_SPREAD / 2.0, STRIP_SPREAD / 2.0, count)


def ladder(records: Mapping[str, RunRecord]) -> list[tuple[int, RunRecord]]:
    """The ladder's rungs, by solution count."""
    rungs = []
    for name, record in records.items():
        kind, count = parse_run(name)
        if kind == LADDER_PREFIX:
            rungs.append((count, record))
    return sorted(rungs, key=lambda rung: rung[0])


def check_ladder_consistency(records: Mapping[str, RunRecord]) -> dict[str, tuple[int, ...]]:
    """The ladder rung each early-ending run lands on.

    A run that ended before the cap holds the path the ladder holds after the same number of
    solutions. Each such run's OMPL path must equal one rung's, else the ladder does not show the
    loop the cases ran and the figure would mislead.

    The loop can hold one path over several rungs, so a run's path can equal several rungs'.
    Path equality then bounds where the run stopped; it does not pin the count.

    Returns:
        Run name -> the solution counts of every rung whose path equals its OMPL path.

    Raises:
        LadderInconsistentError: an early-ending run's path is on no rung.
    """
    rungs = [(k, np.asarray(record.ompl_positions)) for k, record in ladder(records)]
    landed: dict[str, tuple[int, ...]] = {}
    for name in ("threshold", "convergence", FIRST_SOLUTION_RUN, SOLVER_THRESHOLD_RUN):
        path = np.asarray(records[name].ompl_positions)
        matches = [
            k for k, rung in rungs if rung.shape == path.shape and np.array_equal(rung, path)
        ]
        if not matches:
            raise LadderInconsistentError(
                f"{name}'s OMPL path ({records[name].termination}) equals no ladder rung's"
            )
        landed[name] = tuple(matches)
    return landed


# ---------------------------------------------------------------------------------------------
# Measurement (child processes)
# ---------------------------------------------------------------------------------------------


def _profile(name: str) -> OMPLRealVectorMoveProfile | None:
    """Run `name`'s OMPL move profile, before `example._profiles` completes it."""
    kind, _ = parse_run(name)
    if kind in CASES:
        return dict(example._cases())[kind]
    if kind == SEARCH_PREFIX:
        return example.LengthAndClearanceProfile(example.COST_THRESHOLD)
    if kind in (LADDER_PREFIX, SOLVER_THRESHOLD_RUN):
        # The threshold objective with no threshold of its own: -inf is never met.
        return example.LengthAndClearanceProfile(-math.inf)
    # FIRST_SOLUTION_RUN: a fresh profile, as the `convergence` case's without its check.
    return OMPLRealVectorMoveProfile()


def _finish_profile(name: str, profile: OMPLRealVectorMoveProfile | None) -> None:
    """Apply what run `name` changes after `example._profiles` set the common settings."""
    kind, count = parse_run(name)
    if profile is None:
        return
    config = profile.solver_config
    if kind == FIRST_SOLUTION_RUN:
        config.optimize = False
    elif kind == SOLVER_THRESHOLD_RUN:
        config.cost_threshold = example.COST_THRESHOLD
    elif count is not None:
        config.max_solutions = count


def trace_path(robot, positions: np.ndarray) -> PathTrace:
    """Densify `positions` and record the TCP and the nearest cube's raw distance per sample."""
    env = robot.env
    group = env.getJointGroup(MANIPULATOR)
    link_ids = list(group.getActiveLinkIds())
    manager = env.getDiscreteContactManager()
    manager.setActiveCollisionObjects(link_ids)
    manager.setCollisionMarginData(CollisionMarginData(example.CLEARANCE_REPORT_DISTANCE_M))
    samples, fraction = densify(positions, example.CLEARANCE_SCAN_STEP_RAD)
    tcp, nearest = [], []
    for state in samples:
        transforms = {str(link): pose for link, pose in group.calcFwdKin(state).items()}
        tcp.append([float(v) for v in transforms[TCP_LINK].translation])
        manager.setCollisionObjectsTransform(link_ids, [transforms[str(link)] for link in link_ids])
        contacts = ContactResultMap()
        manager.contactTest(contacts, ContactRequest(ContactTestType.ALL))
        flat = ContactResultVector()
        contacts.flattenMoveResults(flat)
        distance = example.CLEARANCE_REPORT_DISTANCE_M
        for index in range(len(flat)):
            contact = flat[index]
            if any(str(link) in CUBE_LINKS for link in contact.link_ids):
                distance = min(distance, contact.distance)
        nearest.append(float(distance))
    return PathTrace(fraction=[float(f) for f in fraction], tcp_m=tcp, cube_distance_m=nearest)


def straight_sweep_trace() -> PathTrace:
    """The straight joint-space sweep from the example's start to its end, traced."""
    robot, _ = example._scene()
    return trace_path(robot, np.array([example.JOINT_START, example.JOINT_END]))


def run_child(name: str) -> RunRecord:
    """Plan run `name` once on `FIGURE_SEED` with `FIGURE_PLANNERS` planner (child process).

    Raises:
        UnknownRunError: `name` is no run.
        example.PlanningFailedError: the run did not plan.
    """
    kind, _ = parse_run(name)
    composer = TaskComposer.from_config(report.VARIANT_CONFIG)
    composer.warmup([report.VARIANT_PIPELINE])
    RNG_setSeed(FIGURE_SEED)
    profile = _profile(name)
    robot, program = example._scene()
    profiles = example._profiles(
        example.PLANNING_TIME_S, profile, num_planners=FIGURE_PLANNERS, sqp_callback=None
    )
    _finish_profile(name, profile)
    result = composer.plan(robot, program, pipeline=report.VARIANT_PIPELINE, profiles=profiles)
    if not result.successful:
        raise example.PlanningFailedError(f"{name}: {result.message}")
    info = example.node_info(result, example.OMPL_NODE)
    termination = example.termination_tokens(parse_termination_reasons(info.status_message))
    ompl_positions = np.asarray(report.program_positions(report.ompl_program(result)))
    lvs_rad = OMPLRealVectorMoveProfile().collision_check_config.longest_valid_segment_length
    price = path_cost(
        robot,
        list(ompl_positions),
        clearance_distance_m=example.CLEARANCE_DISTANCE_M,
        weight=example.CLEARANCE_WEIGHT,
        margin_m=example.OMPL_CONTACT_MARGIN_M,
        lvs_rad=lvs_rad,
    )
    traced = kind in CASES
    final_positions = np.asarray([p.positions for p in result.trajectory])
    return RunRecord(
        name=name,
        termination=termination,
        ompl_elapsed_s=float(info.elapsed_time),
        ompl_positions=ompl_positions.tolist(),
        cost_rad=price.cost,
        length_rad=price.length_rad,
        ompl_trace=trace_path(robot, ompl_positions) if traced else None,
        final_trace=trace_path(robot, final_positions) if traced else None,
    )


def record_from_json(values: Mapping) -> RunRecord:
    """A `RunRecord` from its `asdict` JSON."""
    traces = {
        key: PathTrace(**values[key]) if values[key] is not None else None
        for key in ("ompl_trace", "final_trace")
    }
    return RunRecord(**{**values, **traces})


def wait_for_load(max_load: float = MAX_LOAD_1MIN, poll_s: float = LOAD_POLL_S) -> float:
    """Block until the 1-minute load average is at most `max_load`; return it."""
    while (load := os.getloadavg()[0]) > max_load:
        print(f"load {load:.1f} > {max_load:.0f}: waiting {poll_s:.0f} s", flush=True)
        time.sleep(poll_s)
    return load


class _Runner:
    """Plans runs in child processes, serially, and keeps what they returned."""

    def __init__(self) -> None:
        self.records: dict[str, RunRecord] = {}
        self.loads: list[float] = []
        self.child_wall_s = 0.0

    def __call__(self, name: str) -> RunRecord:
        """Run `name` in its own process, once; a second call returns the first record.

        Raises:
            ChildRunError: the child failed or outlived `CHILD_TIMEOUT_S`.
        """
        if name in self.records:
            return self.records[name]
        self.loads.append(wait_for_load())
        start = time.perf_counter()
        try:
            proc = subprocess.run(
                [sys.executable, "-u", __file__, "--run", name],
                capture_output=True,
                encoding="utf-8",
                errors="replace",
                check=False,
                timeout=CHILD_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired as expired:
            raise ChildRunError(
                f"{name} still running after {CHILD_TIMEOUT_S} s:\n"
                f"{report.captured_text(expired.stdout)}\n{report.captured_text(expired.stderr)}"
            ) from expired
        if proc.returncode != 0:
            raise ChildRunError(f"{name} exited {proc.returncode}:\n{proc.stderr}")
        wall_s = time.perf_counter() - start
        self.child_wall_s += wall_s
        record = record_from_json(json.loads(proc.stdout.strip().splitlines()[-1]))
        self.records[name] = record
        print(
            f"{name}: {record.termination} after {record.ompl_elapsed_s:.3f} s of OMPL, "
            f"cost {record.cost_rad:.4f} rad, child {wall_s:.1f} s, load {self.loads[-1]:.1f}",
            flush=True,
        )
        return record


def measure() -> dict:
    """Plan the fixed runs, search the threshold's solution count, then climb the ladder.

    Returns:
        The measurement: header (commit, platform, seed, planners, loads, the threshold's
        solution count), the straight sweep's trace and every run's record.

    Raises:
        ChildRunError: a child failed or outlived `CHILD_TIMEOUT_S`.
        SearchBoundError: no search probe up to the largest rung ended `OBJECTIVE_SATISFIED`.
    """
    run = _Runner()
    for name in FIXED_RUNS:
        run(name)
    threshold_solutions = first_true(
        lambda k: run(counted_name(SEARCH_PREFIX, k)).termination == OBJECTIVE_SATISFIED,
        LADDER_SOLUTIONS[-1],
    )
    around = {threshold_solutions - 1, threshold_solutions} - {0}
    for k in sorted(set(LADDER_SOLUTIONS) | around):
        if run(counted_name(LADDER_PREFIX, k)).termination == TIME_LIMIT:
            break  # the cap ended this rung; a larger one holds the same loop
    return {
        "commit": report._commit(),
        "platform": report._platform(),
        "seed": FIGURE_SEED,
        "planners": FIGURE_PLANNERS,
        "threshold_solutions": threshold_solutions,
        "load_1min_min": min(run.loads),
        "load_1min_max": max(run.loads),
        "child_wall_s_total": run.child_wall_s,
        "straight_trace": asdict(straight_sweep_trace()),
        "records": [asdict(record) for record in run.records.values()],
    }


def load_measurement(path: Path = MEASURE_FILE) -> tuple[dict, dict[str, RunRecord]]:
    """The measurement file's header and its records by name.

    Raises:
        MeasurementMissingError: no file at `path`.
    """
    if not path.is_file():
        raise MeasurementMissingError(f"{path} missing: run `pixi run ompl-docs-figures`")
    data = json.loads(path.read_text())
    records = {values["name"]: record_from_json(values) for values in data["records"]}
    return data, records


def load_seed_rows(path: Path = SEED_REPORT_ROWS) -> list[dict]:
    """The per-seed report's rows.

    Raises:
        MeasurementMissingError: no file at `path`.
    """
    if not path.is_file():
        raise MeasurementMissingError(f"{path} missing: run `pixi run ompl-seed-report`")
    return json.loads(path.read_text())


# ---------------------------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------------------------


def _style() -> None:
    plt.rcParams.update(
        {
            "font.size": BODY_PT,
            "axes.edgecolor": MUTED,
            "axes.labelcolor": INK,
            "axes.titlesize": BODY_PT,
            "legend.fontsize": NOTE_PT,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.grid": True,
            "grid.color": "#E5E5E5",
            "grid.linewidth": 0.6,
            "xtick.color": MUTED,
            "ytick.color": MUTED,
            "legend.frameon": False,
            "lines.linewidth": 2.0,
        }
    )


def _provenance(header: Mapping) -> str:
    return (
        f"seed {header['seed']}, {header['planners']} planner, commit {header['commit']}, "
        f"{header['platform']}, load {header['load_1min_min']:.0f}-{header['load_1min_max']:.0f}"
    )


def _finish(fig, out: Path, provenance: str, area: tuple = ()) -> None:
    """Footnote the provenance, lay out, write the PNG and free the figure."""
    fig.text(0.01, 0.005, provenance, fontsize=SMALL_PT, color=MUTED, ha="left", va="bottom")
    fig.tight_layout(rect=area or FIGURE_PLOT_AREA)
    fig.savefig(out, dpi=FIGURE_DPI)
    plt.close(fig)


def same_path_as(records: Mapping[str, RunRecord], case: str) -> str | None:
    """The earlier case whose OMPL path `case`'s equals, if any (it is then drawn on top)."""
    path = np.asarray(records[case].ompl_positions)
    for other in CASES[: CASES.index(case)]:
        if np.array_equal(np.asarray(records[other].ompl_positions), path):
            return other
    return None


def _case_label(records: Mapping[str, RunRecord], case: str) -> str:
    twin = same_path_as(records, case)
    return f"{case} (same path as {twin})" if twin else case


def _case_style(case: str) -> dict:
    """Line style per case: widths fall in planning order, so a path drawn twice shows both."""
    return {"color": CASE_COLOURS[case], "lw": CASE_LINE_WIDTHS[case], "ls": CASE_LINE_STYLES[case]}


def plot_scene(records: Mapping[str, RunRecord], header: Mapping, out: Path) -> None:
    """Six cubes, the blocked straight sweep and each case's TCP path, top and front views."""
    straight = PathTrace(**header["straight_trace"])
    straight_tcp = np.asarray(straight.tcp_m)
    blocked = np.asarray(straight.cube_distance_m) < 0.0
    first, last = penetration_span(straight.fraction, straight.cube_distance_m)
    fig, axes = plt.subplots(
        1, 2, figsize=(FIGURE_WIDTH_IN, 6.4), gridspec_kw={"width_ratios": [1.0, 1.9]}
    )
    views = (
        (axes[0], (0, 1), "x (m)", "y (m)", "Top view"),
        (axes[1], (1, 2), "y (m)", "z (m)", "Front view, looking along -x"),
    )
    for ax, plane, xlabel, ylabel, title in views:
        for i, (edge_m, centre_m, rpy_rad) in enumerate(example.CUBES):
            outline = projected_outline(cube_corners_m(edge_m, centre_m, rpy_rad), plane)
            ax.add_patch(Polygon(outline, closed=True, fc=CUBE_FACE, ec=MUTED, lw=1.0))
            ax.annotate(f"{i}", outline.mean(axis=0), ha="center", va="center")
        u, v = straight_tcp[:, plane[0]], straight_tcp[:, plane[1]]
        ax.plot(u, v, color=INK, lw=1.0, ls="--")
        ax.plot(np.where(blocked, u, np.nan), np.where(blocked, v, np.nan), color=INK, lw=2.5)
        for case in CASES:
            ompl = np.asarray(records[case].ompl_trace.tcp_m)
            final = np.asarray(records[case].final_trace.tcp_m)
            ax.plot(ompl[:, plane[0]], ompl[:, plane[1]], color=CASE_COLOURS[case], lw=1.0, ls=":")
            ax.plot(final[:, plane[0]], final[:, plane[1]], **_case_style(case))
        ax.set(xlabel=xlabel, ylabel=ylabel, title=title, aspect="equal")
    handles = [
        Line2D([], [], **_case_style(case), label=f"{_case_label(records, case)}: final path")
        for case in CASES
    ]
    handles.append(Line2D([], [], color=MUTED, lw=1.0, ls=":", label="OMPL path, dotted"))
    handles.append(
        Line2D(
            [],
            [],
            color=INK,
            lw=2.5,
            label=(
                f"straight joint sweep, thick inside a cube "
                f"({first * PERCENT:.0f} to {last * PERCENT:.0f} % of the way)"
            ),
        )
    )
    fig.legend(handles=handles, loc="lower center", ncol=2, bbox_to_anchor=(0.5, 0.03))
    fig.suptitle(f"Tool ({TCP_LINK}) paths past cubes 0-5", fontweight="bold")
    _finish(fig, out, _provenance(header), SCENE_PLOT_AREA)


def plot_clearance(records: Mapping[str, RunRecord], header: Mapping, out: Path) -> None:
    """Raw cube distance along each case's OMPL path, and each path's price against the threshold."""
    fig, (left, right) = plt.subplots(
        1, 2, figsize=(FIGURE_WIDTH_IN, 5.6), gridspec_kw={"width_ratios": [1.7, 1.0]}
    )
    for case in CASES:
        trace = records[case].ompl_trace
        distance_mm = np.asarray(trace.cube_distance_m) * MM_PER_M
        left.plot(
            trace.fraction, distance_mm, **_case_style(case), label=_case_label(records, case)
        )
    margin_mm = example.OMPL_CONTACT_MARGIN_M * MM_PER_M
    reach_mm = example.CLEARANCE_DISTANCE_M * MM_PER_M
    left.axhline(margin_mm, color=INK, ls="--", lw=1.2)
    left.annotate(
        f"collision margin {margin_mm:.0f} mm",
        (0.0, margin_mm),
        xytext=(0, -16),
        textcoords="offset points",
        fontweight="bold",
    )
    left.set(
        xlabel="share of the OMPL path's joint-space length",
        ylabel="distance to the nearest cube (mm)",
        ylim=(0, CLEARANCE_PLOT_TOP_MM),
        title=f"Clearance along the OMPL path (priced up to D = {reach_mm:.0f} mm)",
    )
    left.legend(loc="upper right")

    for x, case in enumerate(CASES):
        record = records[case]
        colour = CASE_COLOURS[case]
        right.annotate(
            "",
            (x, record.cost_rad),
            (x, record.length_rad),
            arrowprops={"arrowstyle": "->", "color": colour, "lw": 1.5},
        )
        right.plot(x, record.length_rad, marker="o", mfc="white", mec=colour, ms=9, ls="none")
        right.plot(x, record.cost_rad, marker=CASE_MARKERS[case], color=colour, ms=9, ls="none")
        right.annotate(
            f"{record.cost_rad:.4f}",
            (x, record.cost_rad),
            xytext=(0, -18),
            textcoords="offset points",
            ha="center",
            fontweight="bold",
        )
    right.axhline(example.COST_THRESHOLD, color=INK, ls="--", lw=1.2)
    right.annotate(
        f"threshold {example.COST_THRESHOLD} rad",
        (-0.5, example.COST_THRESHOLD),
        xytext=(4, 4),
        textcoords="offset points",
        fontweight="bold",
    )
    right.plot([], [], marker="o", mfc="white", mec=MUTED, ls="none", label="length L")
    right.plot([], [], marker="s", color=MUTED, ls="none", label="price L + w·Σm")
    lows = [records[case].cost_rad for case in CASES]
    right.set(
        xticks=range(len(CASES)),
        xlim=(-0.5, len(CASES) - 0.5),
        ylim=(min(lows) - PRICE_PLOT_PAD_RAD, None),
        ylabel="rad",
        title="Price of each OMPL path",
    )
    right.set_xticklabels(CASES, rotation=TICK_ROTATION_DEG, ha="right")
    right.legend(loc="lower right")
    _finish(fig, out, _provenance(header))


def _labelled_rungs(rungs: Sequence[tuple[int, RunRecord]]) -> set[int]:
    """The rungs worth a k label: the first, the last, and each one whose price changes next."""
    labelled = {rungs[0][0], rungs[-1][0]}
    for (k, record), (_, after) in zip(rungs[:-1], rungs[1:]):
        if record.cost_rad != after.cost_rad:
            labelled.update({k, rungs[[r[0] for r in rungs].index(k) + 1][0]})
    return labelled


def plot_cost_vs_time(records: Mapping[str, RunRecord], header: Mapping, out: Path) -> None:
    """The path the loop holds after k solutions, priced, against OMPL time; where runs ended."""
    rungs = ladder(records)
    elapsed = [record.ompl_elapsed_s for _, record in rungs]
    fig, ax = plt.subplots(figsize=(FIGURE_WIDTH_IN, 6.6))
    ax.plot(
        elapsed,
        [record.length_rad for _, record in rungs],
        color=MUTED,
        marker="o",
        mfc="white",
        ms=6,
        lw=1.4,
        label="length L (the default objective's cost)",
    )
    ax.plot(
        elapsed,
        [record.cost_rad for _, record in rungs],
        color=INK,
        marker="o",
        ms=6,
        lw=1.8,
        label="price L + w·Σm (the threshold objective's cost)",
    )
    labelled = _labelled_rungs(rungs)
    for k, record in rungs:
        if k in labelled:
            ax.annotate(
                f"k={k}",
                (record.ompl_elapsed_s, record.cost_rad),
                xytext=(0, -16),
                textcoords="offset points",
                ha="center",
                fontsize=SMALL_PT,
                color=MUTED,
            )
    ax.axhline(example.COST_THRESHOLD, color=INK, ls="--", lw=1.2)
    ax.annotate(
        f"threshold {example.COST_THRESHOLD} rad",
        (elapsed[-1], example.COST_THRESHOLD),
        xytext=(0, -20),
        textcoords="offset points",
        ha="right",
        fontweight="bold",
    )
    length_priced = ("default", "convergence", FIRST_SOLUTION_RUN)
    for name in FIXED_RUNS:
        record = records[name]
        reason = record.termination
        priced = record.length_rad if name in length_priced else record.cost_rad
        ax.plot(
            record.ompl_elapsed_s,
            priced,
            marker="D",
            ms=11,
            color=REASON_COLOURS[reason],
            mec=INK,
            ls="none",
            zorder=5,
        )
        dx, dy, align = END_LABEL_OFFSETS_PT[name]
        ax.annotate(
            f"{name}: {reason}\nafter {record.ompl_elapsed_s:.2f} s",
            (record.ompl_elapsed_s, priced),
            xytext=(dx, dy),
            textcoords="offset points",
            ha=align,
            fontweight="bold" if name == "threshold" else "normal",
            arrowprops={"arrowstyle": "-", "color": MUTED, "lw": 0.8},
        )
    ax.set_xscale("log")
    ax.set_xlim(right=elapsed[-1] * COST_PLOT_RIGHT_PAD)
    ax.set(
        xlabel="OMPL time (s, log scale)",
        ylabel="cost of the path the loop holds (rad)",
        title="The loop's best path, priced, as solutions accumulate",
    )
    ax.legend(loc="upper right")
    _finish(fig, out, _provenance(header))


def plot_per_seed(rows: Sequence[Mapping], out: Path) -> None:
    """The per-seed report's OMPL time, threshold cost and final clearance, one point per seed."""
    fig, axes = plt.subplots(1, 3, figsize=(FIGURE_WIDTH_IN, 5.8))
    by_case = {case: [r for r in rows if r["case"] == case] for case in CASES}
    seeds = sorted({r["seed"] for r in rows})
    for x, case in enumerate(CASES):
        case_rows = by_case[case]
        offsets = x + strip_offsets(len(case_rows))
        style = {"color": CASE_COLOURS[case], "marker": CASE_MARKERS[case], "ls": "none", "ms": 7}
        times = [r["ompl_wall_time_s"] for r in case_rows]
        axes[0].plot(offsets, times, **style)
        axes[2].plot(offsets, [r["final_min_clearance_m"] * MM_PER_M for r in case_rows], **style)
        axes[0].annotate(
            f"{min(times):.2f}-\n{max(times):.2f} s",
            (x, max(times)),
            xytext=(0, 8),
            textcoords="offset points",
            ha="center",
            fontweight="bold",
        )
    axes[0].axhline(example.PLANNING_TIME_S, color=INK, ls="--", lw=1.2)
    axes[0].annotate(
        f"planning_time {example.PLANNING_TIME_S:.0f} s",
        (len(CASES) - 0.5, example.PLANNING_TIME_S),
        xytext=(0, -16),
        textcoords="offset points",
        ha="right",
    )
    axes[0].set(
        yscale="log",
        ylim=(None, PER_SEED_TIME_TOP_S),
        ylabel="OMPL stage (s, log scale)",
        title="OMPL time",
    )
    threshold_rows = by_case["threshold"]
    axes[1].plot(
        [r["seed"] for r in threshold_rows],
        [r["ompl_cost"] for r in threshold_rows],
        color=CASE_COLOURS["threshold"],
        marker="s",
        ls="none",
        ms=7,
    )
    axes[1].axhline(example.COST_THRESHOLD, color=INK, ls="--", lw=1.2)
    axes[1].annotate(
        f"threshold {example.COST_THRESHOLD} rad",
        (seeds[0], example.COST_THRESHOLD),
        xytext=(0, -20),
        textcoords="offset points",
        ha="left",
        fontweight="bold",
    )
    axes[1].set(xlabel="seed", xticks=seeds, ylabel="rad", title="threshold: OMPL path's price")
    clearances = [r["final_min_clearance_m"] * MM_PER_M for r in rows]
    axes[2].annotate(
        f"all {len(clearances)}:\n{min(clearances):.1f}-{max(clearances):.1f} mm",
        (0.5, 0.05),
        xycoords="axes fraction",
        ha="center",
        fontweight="bold",
    )
    axes[2].set(
        ylabel="smallest distance to a cube (mm)", title="Final path clearance", ylim=(0, None)
    )
    for ax in (axes[0], axes[2]):
        ax.set(xticks=range(len(CASES)), xlim=(-0.5, len(CASES) - 0.5))
        ax.set_xticklabels(CASES, rotation=TICK_ROTATION_DEG, ha="right")
    fig.suptitle(
        f"{len(seeds)} seeds x {len(CASES)} cases, {example.NUM_PLANNERS} racing planners",
        fontweight="bold",
    )
    _finish(fig, out, "one run; data: build/ompl_seed_report/rows.json (the per-seed table)")


def plot_all(
    header: Mapping, records: Mapping[str, RunRecord], rows: Sequence[Mapping], out_dir: Path
) -> list[Path]:
    """Write every figure of `FIGURES` into `out_dir`; return their paths.

    Raises:
        LadderInconsistentError: an early-ending run's path is on no ladder rung.
    """
    _style()
    out_dir.mkdir(parents=True, exist_ok=True)
    landed = check_ladder_consistency(records)
    print(f"rungs the early-ending runs landed on: {landed}")
    plot_scene(records, header, out_dir / SCENE_FIGURE)
    plot_clearance(records, header, out_dir / CLEARANCE_FIGURE)
    plot_cost_vs_time(records, header, out_dir / COST_TIME_FIGURE)
    plot_per_seed(rows, out_dir / PER_SEED_FIGURE)
    return [out_dir / name for name in FIGURES]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--run", help="plan one run in this process and print its record as JSON")
    parser.add_argument("--plot-only", action="store_true", help=f"re-plot from {MEASURE_FILE}")
    args = parser.parse_args()
    if args.run is not None:
        print(json.dumps(asdict(run_child(args.run))))
        return 0
    if not args.plot_only:
        start = time.perf_counter()
        data = measure()
        MEASURE_FILE.parent.mkdir(parents=True, exist_ok=True)
        MEASURE_FILE.write_text(json.dumps(data, indent=1))
        print(f"measured {len(data['records'])} runs in {time.perf_counter() - start:.0f} s")
    header, records = load_measurement()
    for path in plot_all(header, records, load_seed_rows(), FIGURE_DIR):
        print(path.relative_to(REPO_ROOT))
    return 0


if __name__ == "__main__":
    sys.exit(main())
