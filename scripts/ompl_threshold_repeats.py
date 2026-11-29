"""Repeats of the clearance example's `threshold` case per seed: how often it misses (#362).

Each run plans in its own process (OMPL's RNG takes a seed only before planning starts), serially,
and records the reason, whether the solve reached `planning_time`, the OMPL time, the OMPL path's
price and its digest, and the 1-minute load before and after. Three shapes:

- `page`: as `ompl_seed_report.run_seed` plans it: the seed, then `default`, then `threshold`,
  two planners. The shape of the page's per-seed table.
- `alone2`: the seed, then `threshold` only, two planners (`ompl_cost_distribution` batch V).
- `alone1`: the seed, then `threshold` only, one planner (batch V1).

A seed pins the path only with one planner; with two they race, so whether a seed's cost repeats
says how much the race moved it. Usage:
`pixi run ompl-threshold-repeats page --seeds 1-10 --repeats 3`;
`--summary` prints the Markdown summary of the rows written so far.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import ompl_seed_report as report
from ompl_path_cost import path_cost

from tesseract_robotics.motion_planners_ompl import (
    OMPLRealVectorMoveProfile,
    RNG_setSeed,
)
from tesseract_robotics.planning import TaskComposer

example = report.example

# Mode -> (cases planned in order, planner count).
MODES = {
    "page": (("default", "threshold"), example.NUM_PLANNERS),
    "alone2": (("threshold",), example.NUM_PLANNERS),
    "alone1": (("threshold",), 1),
}
DEFAULT_OUT_DIR = Path("build/ompl_threshold_repeats")
# Hex digits of the sha256 of a path's float64 positions kept as its identity.
DIGEST_HEX = 12
# s: one child: up to two capped cases, each priced, plus a child's overhead.
CHILD_TIMEOUT_S = 2 * (example.PLANNING_TIME_S + report.CASE_PRICE_BOUND_S) + (
    example.CHILD_OVERHEAD_S
)
OBJECTIVE_SATISFIED = "OBJECTIVE_SATISFIED"


class UnknownModeError(KeyError):
    """A mode `MODES` does not define."""


class RepeatChildError(RuntimeError):
    """A run's child process exited non-zero; the message carries its stderr."""


@dataclass(frozen=True)
class RepeatRow:
    """One run of the `threshold` case.

    Attributes:
        mode: A key of `MODES`.
        seed: OMPL RNG seed of the run.
        rep: Repeat number, from 1.
        reason: The OMPL node's termination tokens.
        deadline_reached: Per segment, whether its `planning_time` budget had run out when its
            solve ended.
        ompl_s: The OMPL node's elapsed time (s).
        cost: The OMPL path's price under the `threshold` objective (rad).
        digest: sha256 of the path's float64 positions, `DIGEST_HEX` digits.
        load_start: 1 / 5 / 15-minute load before the child.
        load_end: The same after it.
        child_wall_s: The child's wall time (s).
    """

    mode: str
    seed: int
    rep: int
    reason: list[str]
    deadline_reached: list[bool]
    ompl_s: float
    cost: float
    digest: str
    load_start: str
    load_end: str
    child_wall_s: float


def run_child(mode: str, seed: int) -> dict:
    """Plan `mode`'s cases on `seed` in this process; the `threshold` case's fields of a row."""
    names, planners = MODES[mode]
    composer = TaskComposer.from_config(report.VARIANT_CONFIG)
    composer.warmup([report.VARIANT_PIPELINE])
    RNG_setSeed(seed)
    # rad: no case sets `longest_valid_segment_length`, so each plans at a fresh profile's.
    lvs_rad = OMPLRealVectorMoveProfile().collision_check_config.longest_valid_segment_length
    cases = dict(example._cases())
    row: dict = {}
    for name in names:
        case = example.run_case(
            name,
            cases[name],
            example.PLANNING_TIME_S,
            composer=composer,
            num_planners=planners,
            pipeline=report.VARIANT_PIPELINE,
        )
        if name != "threshold":
            continue
        result = case["result"]
        positions = report.program_positions(report.ompl_program(result))
        price = path_cost(
            case["robot"],
            positions,
            clearance_distance_m=example.CLEARANCE_DISTANCE_M,
            weight=example.CLEARANCE_WEIGHT,
            margin_m=example.OMPL_CONTACT_MARGIN_M,
            lvs_rad=lvs_rad,
        )
        digest = hashlib.sha256(np.asarray(positions, dtype=np.float64).tobytes()).hexdigest()
        row = {
            "reason": [r.name for r in case["termination"]],
            "deadline_reached": case["deadline_reached"],
            "ompl_s": example.node_info(result, example.OMPL_NODE).elapsed_time,
            "cost": price.cost,
            "digest": digest[:DIGEST_HEX],
        }
    return row


def _load() -> str:
    return " / ".join(f"{x:.1f}" for x in os.getloadavg())


def repeat(mode: str, seeds: Sequence[int], repeats: int, out: Path) -> list[RepeatRow]:
    """Run every seed `repeats` times, round by round, appending each row to `out` as it lands.

    Raises:
        UnknownModeError: `mode` is not in `MODES`.
        RepeatChildError: a child exited non-zero.
        subprocess.TimeoutExpired: a child outlived `CHILD_TIMEOUT_S`.
    """
    if mode not in MODES:
        raise UnknownModeError(mode)
    out.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    for rep in range(1, repeats + 1):
        for seed in seeds:
            load_start = _load()
            start = time.perf_counter()
            proc = subprocess.run(
                [sys.executable, "-u", __file__, "--child", mode, str(seed)],
                capture_output=True,
                encoding="utf-8",
                errors="replace",
                check=False,
                timeout=CHILD_TIMEOUT_S,
            )
            wall_s = time.perf_counter() - start
            if proc.returncode != 0:
                raise RepeatChildError(
                    f"{mode} seed {seed} exited {proc.returncode}:\n{proc.stderr}"
                )
            fields = json.loads(proc.stdout.strip().splitlines()[-1])
            row = RepeatRow(
                mode=mode,
                seed=seed,
                rep=rep,
                load_start=load_start,
                load_end=_load(),
                child_wall_s=round(wall_s, 2),
                **fields,
            )
            rows.append(row)
            with out.open("a") as f:
                f.write(json.dumps(asdict(row)) + "\n")
            print(json.dumps(asdict(row)), flush=True)
    return rows


def load_rows(path: Path) -> list[RepeatRow]:
    """The rows `repeat` wrote to `path`."""
    return [RepeatRow(**json.loads(line)) for line in path.read_text().splitlines() if line]


def _one_minute(load: str) -> float:
    return float(load.split(" / ")[0])


def summarize(rows: Sequence[RepeatRow]) -> str:
    """A Markdown table: per mode and seed, misses of the threshold and whether the path repeats.

    A miss is a run not ended `[OBJECTIVE_SATISFIED]`. "Paths" counts the distinct path digests
    over the seed's repeats: 1 means every repeat planned the same path.
    """
    lines = [
        "| mode | seed | runs | misses | paths | cost (rad), min to max | OMPL (s), max "
        "| 1-min load |",
        "|---|---|---|---|---|---|---|---|",
    ]
    keys = sorted(
        {(row.mode, row.seed) for row in rows}, key=lambda k: (list(MODES).index(k[0]), k[1])
    )
    for mode, seed in keys:
        group = [row for row in rows if (row.mode, row.seed) == (mode, seed)]
        misses = sum(row.reason != [OBJECTIVE_SATISFIED] for row in group)
        costs = [row.cost for row in group]
        loads = [_one_minute(row.load_start) for row in group] + [
            _one_minute(row.load_end) for row in group
        ]
        lines.append(
            f"| {mode} | {seed} | {len(group)} | {misses} | {len({row.digest for row in group})} "
            f"| {min(costs):.4f} to {max(costs):.4f} | {max(row.ompl_s for row in group):.2f} "
            f"| {min(loads):.1f} to {max(loads):.1f} |"
        )
    return "\n".join(lines) + "\n"


def _seeds(text: str) -> list[int]:
    """`1-10` or `1,2,5`."""
    if "-" in text:
        low, high = text.split("-")
        return list(range(int(low), int(high) + 1))
    return [int(s) for s in text.split(",")]


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--child", nargs=2, metavar=("MODE", "SEED"), help="one run, in-process")
    parser.add_argument("mode", nargs="?", choices=sorted(MODES))
    parser.add_argument("--seeds", type=_seeds, default=list(range(1, 11)))
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    parser.add_argument("--summary", action="store_true", help="print the rows' summary table")
    args = parser.parse_args(argv)
    if args.child is not None:
        print(json.dumps(run_child(args.child[0], int(args.child[1]))))
    elif args.summary:
        rows = [
            row
            for mode in MODES
            if (args.out_dir / f"{mode}.jsonl").exists()
            for row in load_rows(args.out_dir / f"{mode}.jsonl")
        ]
        print(summarize(rows), end="")
    elif args.mode is not None:
        repeat(args.mode, args.seeds, args.repeats, args.out_dir / f"{args.mode}.jsonl")
    else:
        parser.error("a mode, --child or --summary")
    return 0


if __name__ == "__main__":
    sys.exit(main())
