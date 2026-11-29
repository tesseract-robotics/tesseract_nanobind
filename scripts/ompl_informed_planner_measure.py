"""RRTConnect, BIT*, AIT* and EIT* on upstream's box problem, through Python (#362).

Evidence only: it records what each planner did and asserts nothing. The problem is upstream's
gtest problem, the thin box between two states 1 rad apart in `joint_a1`, with one planner per
solve, `optimize = True`, the default length objective and the default `max_solutions`. An anytime
planner's one solve ends at `PLANNING_TIME_S` (or at the planner's own exit); RRTConnect's loop
ends on `max_solutions` between solves. Each (planner, seed) runs in its own
process: `RNG_setSeed` must run before planning starts in that process.

Columns: termination reason and whether the deadline was reached (`parse_segment_terminations` on
the solve's message), final cost (the
response program's joint-space polyline length, which is the length objective's value because
linear interpolation keeps a polyline's length) and elapsed (`perf_counter` around `solve`).
A failed solve is a row with no reason and no cost: it is a measured outcome, not an error.

Seed caveat: the binding and the planner share one seed generator per process (#103; a shared
libompl on Linux and macOS, the wheel's shared `ompl_runtime.dll` on Windows). This script takes no
position on the stream: it records the seed it passed and nothing here asserts one.

Label: Python-timed, one run, load recorded (the header holds `uptime`'s load averages).

Usage: `python scripts/ompl_informed_planner_measure.py` runs every planner on every seed, each in
its own process, and writes JSON and Markdown into `DEFAULT_OUT_DIR`. For one child's row:
`python scripts/ompl_informed_planner_measure.py --seed 1 --planner BIT* --json`.
"""

from __future__ import annotations

import argparse
import json
import platform
import subprocess
import sys
import time
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPTS_DIR.parent
# The helpers live in the test package; a script run directly has only `scripts/` on its path.
for _path in (SCRIPTS_DIR, REPO_ROOT):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import ompl_box_scene  # noqa: E402
from ompl_seed_report import (  # noqa: E402
    _commit,
    captured_text,
    example,
    joint_length_rad,
    program_positions,
)

from tesseract_robotics.collision import CollisionEvaluatorType  # noqa: E402
from tesseract_robotics.motion_planners_ompl import (  # noqa: E402
    OMPLMotionPlanner,
    OMPLRealVectorMoveProfile,
    RNG_setSeed,
)
from tesseract_robotics.motion_planners_ompl.termination import (  # noqa: E402
    parse_segment_terminations,
)
from tesseract_robotics.planning.profiles import (  # noqa: E402
    create_ompl_planner_configurators,
)

# Planner display name -> the name `create_ompl_planner_configurators` takes.
PLANNERS = {
    "RRTConnect": "RRTConnect",
    "BIT*": "BITstar",
    "AIT*": "AITstar",
    "EIT*": "EITstar",
}
MEASURE_SEEDS = range(1, 6)
# s: the brief's planning_time. Every planner here optimizes until it, so it is the solve's length.
PLANNING_TIME_S = 5.0
# m: the brief's contact margin.
CONTACT_MARGIN_M = 0.025
# The brief's longest_valid_segment_length, in the units of the joint space it samples (rad).
LONGEST_VALID_SEGMENT_LENGTH_RAD = 0.1
# EIT* requires a discrete motion validator; all four plan under the same check.
COLLISION_TYPE = CollisionEvaluatorType.LVS_DISCRETE

# s: a child's planning plus the rest of the child (imports, plugin loading, scene build); the
# overhead is `ompl_seed_report`'s, derived there from the worst whole-child pass seen.
CHILD_TIMEOUT_S = PLANNING_TIME_S + example.CHILD_OVERHEAD_S
# s: `uptime` or `git` reads one counter; 100 x a millisecond-scale call, 30 rounded as in
# `ompl_seed_report.GIT_TIMEOUT_S`.
HOST_COMMAND_TIMEOUT_S = 30.0
UPTIME_COMMAND = ("uptime",)
DEFAULT_OUT_DIR = Path("build/ompl_informed_planner_measure")
LABEL = "Python-timed, one run, load recorded"

COLUMNS = (
    ("planner", "planner"),
    ("seed", "seed"),
    ("reason", "reason"),
    ("deadline_reached", "deadline reached"),
    ("final_cost_rad", "final cost (rad)"),
    ("elapsed_s", "elapsed (s)"),
    ("message", "message"),
)
# chars: a failed solve's message in `table.md`, ending in `TRUNCATION_MARK`; the full text stays
# in `rows.json`. Upstream's failure messages are one line of about 60 chars.
MESSAGE_MAX_CHARS = 80
TRUNCATION_MARK = "..."
NO_VALUE = "-"


class MeasureRunError(RuntimeError):
    """A (planner, seed) child failed; `stdout` and `stderr` hold what it printed."""

    def __init__(self, what: str, stdout: str, stderr: str) -> None:
        super().__init__(f"{what}\n--- stdout ---\n{stdout}\n--- stderr ---\n{stderr}")
        self.stdout = stdout
        self.stderr = stderr


class MeasureHungError(MeasureRunError):
    """A child outlived `CHILD_TIMEOUT_S`-style bound and was killed."""


class MeasureOutputError(MeasureRunError):
    """A child exited zero but its last stdout line is not a row."""


class UnknownPlannerError(ValueError):
    """A planner name is not one of `PLANNERS`."""


@dataclass(frozen=True)
class MeasureRow:
    """One planner on one seed.

    Attributes:
        planner: Display name, a key of `PLANNERS`.
        seed: The seed passed to `RNG_setSeed`.
        successful: Whether `solve` reported success.
        reason: The termination reasons of the planned segments, joined by `, `; None when the
            solve failed (a failed solve has no reason).
        deadline_reached: Per planned segment, whether its `planning_time` budget had run out
            when its solve ended (`true`/`false`), joined by `, `; None when the solve failed.
        final_cost_rad: Joint-space polyline length of the response program (rad); None when the
            solve failed.
        elapsed_s: `perf_counter` around `solve` (s).
        message: The response's message.
    """

    planner: str
    seed: int
    successful: bool
    reason: str | None
    deadline_reached: str | None
    final_cost_rad: float | None
    elapsed_s: float
    message: str


@dataclass(frozen=True)
class MeasureHeader:
    """What a run of the whole measurement was, recorded once.

    Attributes:
        label: `LABEL`.
        python: Python version.
        platform: System and machine.
        uptime: Output of `uptime`, which carries the load averages.
        git_head: Short HEAD, `+dirty` when a tracked file changed.
        seeds: The seeds run.
        planner_count: How many planners ran per seed.
    """

    label: str
    python: str
    platform: str
    uptime: str
    git_head: str
    seeds: tuple[int, ...]
    planner_count: int


def reasons_text(message: str) -> tuple[str, str]:
    """A successful solve's per-segment reasons and deadline facts, each joined by `, `."""
    segments = parse_segment_terminations(message)
    return (
        ", ".join(segment.reason.name for segment in segments),
        ", ".join(str(segment.deadline_reached).lower() for segment in segments),
    )


def make_row(
    planner: str, seed: int, *, successful: bool, message: str, elapsed_s: float, positions
) -> MeasureRow:
    """A row from one solve's outcome.

    Args:
        planner: Display name.
        seed: The seed of the run.
        successful: `PlannerResponse.successful`.
        message: `PlannerResponse.message`.
        elapsed_s: The solve's time (s).
        positions: The response program's joint positions; read only on success.

    Raises:
        TerminationReasonMissingError: A successful message names no reason.
        TerminationEntryMalformedError: A segment entry is not two space-separated fields.
        TerminationReasonUnknownError: A token names no `OMPLTerminationReason`.
        DeadlineReachedFieldError: An entry's `deadline_reached` field is missing or invalid.
    """
    reason, deadline_reached = reasons_text(message) if successful else (None, None)
    return MeasureRow(
        planner=planner,
        seed=seed,
        successful=successful,
        reason=reason,
        deadline_reached=deadline_reached,
        final_cost_rad=joint_length_rad(positions) if successful else None,
        elapsed_s=elapsed_s,
        message=message,
    )


def _profile(planner: str) -> OMPLRealVectorMoveProfile:
    try:
        name = PLANNERS[planner]
    except KeyError as error:
        raise UnknownPlannerError(f"{planner!r} is not one of {sorted(PLANNERS)}") from error
    profile = OMPLRealVectorMoveProfile()
    profile.solver_config.planners = create_ompl_planner_configurators(planners=[name])
    profile.solver_config.planning_time = PLANNING_TIME_S
    profile.solver_config.optimize = True
    profile.contact_manager_config.default_margin = CONTACT_MARGIN_M
    profile.collision_check_config.type = COLLISION_TYPE
    profile.collision_check_config.longest_valid_segment_length = LONGEST_VALID_SEGMENT_LENGTH_RAD
    return profile


def run_planner(planner: str, seed: int) -> MeasureRow:
    """Plan the box problem with `planner` on `seed` (child process).

    Raises:
        UnknownPlannerError: `planner` is not a key of `PLANNERS`.
    """
    profile = _profile(planner)
    RNG_setSeed(seed)
    env, joint_names = ompl_box_scene.build_scene()
    request = ompl_box_scene.build_request(env, joint_names, profile)
    start = time.perf_counter()
    response = OMPLMotionPlanner(ompl_box_scene.OMPL_NAMESPACE).solve(request)
    elapsed_s = time.perf_counter() - start
    return make_row(
        planner,
        seed,
        successful=response.successful,
        message=response.message,
        elapsed_s=elapsed_s,
        positions=program_positions(response.results) if response.successful else (),
    )


def measure(
    seeds: Sequence[int], planners: Sequence[str], *, timeout_s: float = CHILD_TIMEOUT_S
) -> list[MeasureRow]:
    """Run `run_planner` for each (planner, seed) in its own process, seeds outermost.

    Args:
        seeds: The seeds to run.
        planners: Display names, keys of `PLANNERS`.
        timeout_s: How long one child may run (s).

    Raises:
        MeasureHungError: A child outlived `timeout_s`.
        MeasureRunError: A child exited non-zero.
        MeasureOutputError: A child's last stdout line is not a row.
    """
    rows: list[MeasureRow] = []
    for seed in seeds:
        for planner in planners:
            what = f"{planner} seed {seed}"
            try:
                proc = subprocess.run(
                    # -u: what the child printed survives the kill.
                    [
                        sys.executable,
                        "-u",
                        __file__,
                        "--seed",
                        str(seed),
                        "--planner",
                        planner,
                        "--json",
                    ],
                    capture_output=True,
                    encoding="utf-8",
                    errors="replace",
                    check=False,
                    timeout=timeout_s,
                )
            except subprocess.TimeoutExpired as expired:
                raise MeasureHungError(
                    f"{what} still running after {timeout_s} s, killed.",
                    captured_text(expired.stdout),
                    captured_text(expired.stderr),
                ) from expired
            if proc.returncode != 0:
                raise MeasureRunError(f"{what} exited {proc.returncode}.", proc.stdout, proc.stderr)
            try:
                rows.append(MeasureRow(**json.loads(proc.stdout.strip().splitlines()[-1])))
            except (IndexError, ValueError, TypeError) as error:
                raise MeasureOutputError(
                    f"{what} printed no row ({error!r}).", proc.stdout, proc.stderr
                ) from error
    return rows


def _host_output(command: Sequence[str]) -> str:
    return subprocess.run(
        command, capture_output=True, text=True, check=True, timeout=HOST_COMMAND_TIMEOUT_S
    ).stdout.strip()


def make_header(seeds: Sequence[int], planners: Sequence[str]) -> MeasureHeader:
    """The header of a run: host, load, commit, seeds and planner count."""
    return MeasureHeader(
        label=LABEL,
        python=platform.python_version(),
        platform=f"{platform.system()} {platform.machine()}",
        uptime=_host_output(UPTIME_COMMAND),
        git_head=_commit(),
        seeds=tuple(seeds),
        planner_count=len(planners),
    )


def _message_cell(row: MeasureRow) -> str:
    """A failed solve's message, one table cell: truncated, pipes escaped; `-` for a success."""
    if row.successful:
        return NO_VALUE
    message = row.message
    if len(message) > MESSAGE_MAX_CHARS:
        message = message[: MESSAGE_MAX_CHARS - len(TRUNCATION_MARK)] + TRUNCATION_MARK
    return message.replace("|", "\\|").replace("\n", " ")


def _cell(value: object) -> str:
    if value is None:
        return NO_VALUE
    if isinstance(value, float):
        return f"{value:.3f}"
    return str(value)


def to_markdown(rows: Sequence[MeasureRow], header: MeasureHeader) -> str:
    """A Markdown table of `rows` under `header`."""
    lines = [
        f"{header.label}. Python {header.python}, {header.platform}, commit `{header.git_head}`.",
        f"Seeds {list(header.seeds)}, {header.planner_count} planners.",
        f"uptime: `{header.uptime}`",
        "",
        "| " + " | ".join(title for _, title in COLUMNS) + " |",
        "|" + "---|" * len(COLUMNS),
    ]
    for row in rows:
        values = {**asdict(row), "message": _message_cell(row)}
        cells = [values[f] if f == "message" else _cell(values[f]) for f, _ in COLUMNS]
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def to_json(rows: Sequence[MeasureRow], header: MeasureHeader) -> str:
    """`header` and `rows` as JSON."""
    return json.dumps({"header": asdict(header), "rows": [asdict(row) for row in rows]}, indent=2)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seed", type=int, help="run one (planner, seed) in this process")
    parser.add_argument("--planner", choices=sorted(PLANNERS), help="with --seed: the planner")
    parser.add_argument("--json", action="store_true", help="with --seed: print the row as JSON")
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    args = parser.parse_args()
    if args.seed is not None:
        if args.planner is None:
            parser.error("--seed needs --planner")
        row = run_planner(args.planner, args.seed)
        print(
            json.dumps(asdict(row))
            if args.json
            else to_markdown([row], make_header([args.seed], [args.planner]))
        )
        return 0

    planners = list(PLANNERS)
    header = make_header(MEASURE_SEEDS, planners)
    rows = measure(MEASURE_SEEDS, planners)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / "rows.json").write_text(to_json(rows, header))
    table = to_markdown(rows, header)
    (args.out_dir / "table.md").write_text(table)
    print(table)
    return 0


if __name__ == "__main__":
    sys.exit(main())
