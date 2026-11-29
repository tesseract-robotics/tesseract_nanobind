"""Cost distribution of the clearance example's threshold objective, and its threshold rule (#362).

Implements the protocol of `docs/superpowers/state/ompl-362-gate-clearance-objective-analysis.md`:
batches F2, B2, F2', F1, B1, X, P, then the rule (`derive_threshold`: the smallest 3-decimal value above max(B2); A1-A4), then V and
V1 at the derived `COST_THRESHOLD` (A5, A6). One process per run, serial: OMPL's RNG cannot be
re-seeded once planning started (`RNG_setSeed`). A seed reaches the planner on every platform
(`example.OMPL_SEED_REACHES_PLANNER`, #103).

Each run plans the example's case 2 (`LengthAndClearanceProfile`) through
`FreespaceIfoptOMPLOutputPipeline` and prices the returned OMPL path in Python (`ompl_path_cost`).

Usage:
    python scripts/ompl_cost_distribution.py --batch F2 --out-dir DIR    # rows to DIR/F2.jsonl
    python scripts/ompl_cost_distribution.py --derive --out-dir DIR      # rule, A1-A4
    python scripts/ompl_cost_distribution.py --accept --out-dir DIR      # A3, A5, A6
"""

from __future__ import annotations

import argparse
import dataclasses
import datetime
import hashlib
import json
import math
import os
import subprocess
import sys
import time
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import ompl_seed_report as report
from ompl_path_cost import PathPrice, path_cost

from tesseract_robotics.motion_planners_ompl import (
    RNG_setSeed,
    _motion_planners_ompl,
)
from tesseract_robotics.motion_planners_ompl.termination import (
    parse_termination_reasons,
)
from tesseract_robotics.planning import TaskComposer

example = report.example

FIRST_MODE = "first"  # optimize = False: the first path found
CAP_MODE = "cap"  # threshold -inf: nothing but `planning_time` ends the loop
THRESHOLD_MODE = "threshold"  # the objective's threshold ends the loop
# Cap: `isSatisfied` is `c < threshold`, never true for -inf.
CAP_THRESHOLD = -math.inf
# First-path runs never price (optimize = False); P's runs end at the first pricing.
FIRST_PRICE_THRESHOLD = math.inf
# 1: the cross-check's bracket. The 10 mm margin alone is worth 1.7 % of cost at k = 1.667 /m, so
# 0.1 % catches a wrong margin or sign; nd rounding moves one motion's term by under 2e-5 rad.
PRICE_CHECK_RELATIVE = 1e-3
# The rule's grid: 3 decimals, T in steps of 1/THRESHOLD_SCALE rad.
THRESHOLD_SCALE = 1000
# Grid points tried from one below floor(max * THRESHOLD_SCALE): the floor's product can round
# down past one grid point, and the answer is at most two above the floor.
GRID_SEARCH_SPAN = 4
OBJECTIVE_SATISFIED = "OBJECTIVE_SATISFIED"
# s: one case's OMPL stage, capped at `planning_time` and priced, plus the rest of the child: the
# same shape as the probe's one-case child (`PROBE_CHILD_TIMEOUT_S`).
COST_CHILD_TIMEOUT_S = (
    example.PLANNING_TIME_S + report.CASE_PRICE_BOUND_S + example.CHILD_OVERHEAD_S
)
DEFAULT_OUT_DIR = Path("build/ompl_cost_distribution")
# Digits of the sha256 kept as a path's or a build's identity.
DIGEST_HEX = 16

PROTOCOL_SEEDS = range(1, 31)
HELD_OUT_SEEDS = range(31, 61)
CROSS_CHECK_SEEDS = range(1, 6)


@dataclass(frozen=True)
class Batch:
    """One batch of the protocol: every seed planned in `mode` with `planners` planners."""

    mode: str
    planners: int
    seeds: range


BATCHES = {
    "F2": Batch(FIRST_MODE, example.NUM_PLANNERS, PROTOCOL_SEEDS),
    "B2": Batch(CAP_MODE, example.NUM_PLANNERS, PROTOCOL_SEEDS),
    "F2'": Batch(FIRST_MODE, example.NUM_PLANNERS, PROTOCOL_SEEDS),
    "F1": Batch(FIRST_MODE, 1, PROTOCOL_SEEDS),
    "B1": Batch(CAP_MODE, 1, PROTOCOL_SEEDS),
    "X": Batch(FIRST_MODE, 1, CROSS_CHECK_SEEDS),
    "V": Batch(THRESHOLD_MODE, example.NUM_PLANNERS, HELD_OUT_SEEDS),
    "V1": Batch(THRESHOLD_MODE, 1, PROTOCOL_SEEDS),
    "P": Batch(THRESHOLD_MODE, 1, CROSS_CHECK_SEEDS),
}
# Batches that compare two processes on one seed: X judges a threshold run against its seed's first
# path, V1 is compared against F1 (A6). Only where `example.OMPL_SEED_REACHES_PLANNER`.
PAIRED_BATCHES = frozenset({"X", "V1"})
# P prices one path in C++ at D and at 0; the difference is the C++ clearance's time.
PRICE_TIME_CLEARANCE_DISTANCES_M = (example.CLEARANCE_DISTANCE_M, 0.0)


class PriceCrossCheckError(RuntimeError):
    """A1: the threshold flip disagrees with the Python price; the pricer is not the C++ cost."""


class ThresholdRuleError(RuntimeError):
    """The rule cannot be applied, or acceptance A2-A6 failed; the message names which."""


class UnknownBatchError(KeyError):
    """A batch name the protocol does not define."""


class UnpairedSeedError(RuntimeError):
    """A check pairs two processes on one seed, and the seed cannot reach the planner here (#103)."""


class PriceSanityError(RuntimeError):
    """A child's own price of its path is not a positive finite cost over states - 1 motions."""


def require_paired_seed(what: str) -> None:
    """Refuse `what`, a two-process comparison on one seed, where the seed cannot pair the runs.

    Raises:
        UnpairedSeedError: `example.OMPL_SEED_REACHES_PLANNER` is false (#103), so the two
            processes plan unrelated paths.
    """
    if not example.OMPL_SEED_REACHES_PLANNER:
        raise UnpairedSeedError(
            f"{what} pairs two processes on one seed, and the seed does not reach the planner "
            f"on {sys.platform} (#103)"
        )


def check_price_sane(price: PathPrice, *, states: int) -> None:
    """The child's own sanity on its price: cost and length finite, cost > 0, states - 1 motions.

    Raises:
        PriceSanityError: one of them fails.
    """
    if not (math.isfinite(price.cost) and math.isfinite(price.length_rad)):
        raise PriceSanityError(f"price not finite: {price}")
    if not price.cost > 0:
        raise PriceSanityError(f"cost at or below 0: {price}")
    if price.motions != states - 1:
        raise PriceSanityError(f"{price.motions} motions over {states} states: {price}")


@dataclass(frozen=True)
class RunSpec:
    """One child's run: which batch, seed, planner count, mode, threshold (rad) and D (m)."""

    batch: str
    seed: int
    planners: int
    mode: str
    threshold: float
    clearance_distance_m: float


@dataclass(frozen=True)
class CostRow:
    """One run's OMPL path and its price.

    Attributes:
        batch, seed, planners, mode, threshold, clearance_distance_m: as `RunSpec`.
        reason: The OMPL node's termination tokens.
        ompl_s: The OMPL node's elapsed time (s).
        price_s: The Python pricer's time (s).
        length_rad .. cost: `PathPrice`, at the example's D and w.
        path_digest: sha256 of the path's float64 positions, `DIGEST_HEX` digits.
        build: sha256 of the OMPL extension module, `DIGEST_HEX` digits.
    """

    batch: str
    seed: int
    planners: int
    mode: str
    threshold: float
    clearance_distance_m: float
    reason: list[str]
    ompl_s: float
    price_s: float
    length_rad: float
    motions: int
    mean_clearance_m: float
    min_clearance_m: float
    saturated_share: float
    non_cube_share: float
    cost: float
    path_digest: str
    build: str


# --- the rule and its acceptance, pure ----------------------------------------------------------


def derive_threshold(b2_costs: Sequence[float]) -> float:
    """The rule: T = the smallest value on the 1/`THRESHOLD_SCALE` grid strictly above max(B2) (rad).

    Jelle's decision of 2026-11-11, replacing the median of F2, which A4 refused: every capped
    two-planner run of B2 then costs under T.

    Raises:
        ThresholdRuleError: no cost, or one not finite.
    """
    if not b2_costs:
        raise ThresholdRuleError("rule: B2 holds no cost")
    if not all(math.isfinite(c) for c in b2_costs):
        raise ThresholdRuleError(f"rule: B2 holds a cost that is not finite: {list(b2_costs)}")
    worst = max(b2_costs)
    # Grid points as the correctly rounded doubles of k/1000; float(k) / THRESHOLD_SCALE, from one
    # below the floor upwards, so the first above `worst` is the smallest.
    start = math.floor(worst * THRESHOLD_SCALE) - 1
    return next(
        t
        for t in (k / THRESHOLD_SCALE for k in range(start, start + GRID_SEARCH_SPAN))
        if t > worst
    )


def _satisfied_on(row: CostRow, first: CostRow) -> bool:
    return row.reason == [OBJECTIVE_SATISFIED] and row.path_digest == first.path_digest


def check_price_cross_check(first: Sequence[CostRow], threshold: Sequence[CostRow]) -> None:
    """A1: a threshold above a first path's Python price ends the loop on that path; below, it doesn't.

    A run is "above" when its threshold exceeds its seed's first-path price. Every seed of `first`
    needs one run on each side.

    Raises:
        PriceCrossCheckError: a seed lacks a side, or a side disagrees with the price.
    """
    by_seed = {row.seed: row for row in first}
    for seed, base in by_seed.items():
        runs = [row for row in threshold if row.seed == seed]
        above = [row for row in runs if row.threshold > base.cost]
        below = [row for row in runs if row.threshold < base.cost]
        if not above or not below:
            raise PriceCrossCheckError(
                f"A1: seed {seed} has {len(above)} runs above and {len(below)} below its price "
                f"{base.cost!r}; it needs both"
            )
        for row in above:
            if not _satisfied_on(row, base):
                raise PriceCrossCheckError(
                    f"A1: seed {seed}, T {row.threshold!r} > C_py {base.cost!r} gave {row.reason} "
                    f"on path {row.path_digest} (first path {base.path_digest})"
                )
        for row in below:
            if _satisfied_on(row, base):
                raise PriceCrossCheckError(
                    f"A1: seed {seed}, T {row.threshold!r} < C_py {base.cost!r} still gave "
                    f"{row.reason} on the first path {base.path_digest}"
                )


def check_order_differs(rows: Sequence[CostRow]) -> None:
    """A2: ordering by cost differs from ordering by length in at least one pair.

    Raises:
        ThresholdRuleError: every pair orders alike; the term is inert in practice.
    """
    for i, a in enumerate(rows):
        for b in rows[i + 1 :]:
            if (a.length_rad - b.length_rad) * (a.cost - b.cost) < 0:
                return
    raise ThresholdRuleError(f"A2: cost orders all {len(rows)} paths as length does")


def check_costs_positive(rows: Sequence[CostRow]) -> None:
    """A3: every cost > 0.

    Raises:
        ThresholdRuleError: a cost at or below 0; the sign bound failed.
    """
    bad = [(row.batch, row.seed, row.cost) for row in rows if not row.cost > 0]
    if bad:
        raise ThresholdRuleError(f"A3: costs at or below 0 (batch, seed, C): {bad}")


def check_reach(b2: Sequence[CostRow], threshold: float) -> None:
    """A4: max(B2) < T. B1 is not judged: the one-planner test searches seeds (Jelle, 2026-11-11).

    Raises:
        ThresholdRuleError: B2's largest capped cost is not below T.
    """
    worst = max(b2, key=lambda row: row.cost)
    if not worst.cost < threshold:
        misses = sorted((row.seed, row.cost) for row in b2 if not row.cost < threshold)
        raise ThresholdRuleError(
            f"A4: max(B2) = {worst.cost!r} (seed {worst.seed}) is not below T {threshold!r}; "
            f"(seed, C) not below: {misses}"
        )


def check_validation(rows: Sequence[CostRow], *, expected_runs: int) -> None:
    """A5: all `expected_runs` validation runs report `[OBJECTIVE_SATISFIED]`.

    Raises:
        ThresholdRuleError: a run is missing or reported another reason.
    """
    if len(rows) != expected_runs:
        raise ThresholdRuleError(f"A5: {len(rows)} runs, expected {expected_runs}")
    other = [(row.seed, row.reason) for row in rows if row.reason != [OBJECTIVE_SATISFIED]]
    if other:
        raise ThresholdRuleError(f"A5: runs not ended by the threshold (seed, reason): {other}")


def check_improvement(v1: Sequence[CostRow], f1: Sequence[CostRow], threshold: float) -> list[int]:
    """A6: some seed's first path costs at least T, and its threshold path differs, costing under T.

    Returns:
        The seeds that show it.

    Raises:
        UnpairedSeedError: the seed cannot reach the planner, so V1 and F1 are unrelated streams.
        ThresholdRuleError: a V1 seed has no F1 row, or no seed shows it.
    """
    require_paired_seed("A6 (V1 against F1)")
    firsts = {row.seed: row for row in f1}
    missing = sorted(row.seed for row in v1 if row.seed not in firsts)
    if missing:
        raise ThresholdRuleError(f"A6: V1 seeds without an F1 first path: {missing}")
    improved = [
        row.seed
        for row in v1
        if firsts[row.seed].cost >= threshold
        and row.path_digest != firsts[row.seed].path_digest
        and row.cost < threshold
    ]
    if not improved:
        misses = sorted(s for s, row in firsts.items() if row.cost >= threshold)
        raise ThresholdRuleError(
            f"A6: no seed improved on a first path at or over T {threshold!r}; "
            f"first paths at or over T: {misses}"
        )
    return improved


# --- one run, in a child ------------------------------------------------------------------------


def _digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()[:DIGEST_HEX]


def build_identity() -> str:
    """sha256 of the OMPL extension module this process loaded."""
    return _digest(Path(_motion_planners_ompl.__file__).read_bytes())


def run_one(spec: RunSpec) -> CostRow:
    """Plan case 2 once in this process as `spec` says, and price its OMPL path.

    Raises:
        example.PlanningFailedError: the plan failed.
        PriceSanityError: the price is not a positive finite cost over states - 1 motions.
    """
    composer = TaskComposer.from_config(report.VARIANT_CONFIG)
    composer.warmup([report.VARIANT_PIPELINE])
    RNG_setSeed(spec.seed)
    profile = example.LengthAndClearanceProfile(spec.threshold)
    profile.clearance_distance = spec.clearance_distance_m
    robot, program = example._scene()
    profiles = example._profiles(
        example.PLANNING_TIME_S, profile, num_planners=spec.planners, sqp_callback=None
    )
    # `_profiles` turns the optimize loop on; the first-path mode turns it off after.
    if spec.mode == FIRST_MODE:
        profile.solver_config.optimize = False
    result = composer.plan(robot, program, pipeline=report.VARIANT_PIPELINE, profiles=profiles)
    if not result.successful:
        raise example.PlanningFailedError(f"{spec}: {result.message}")
    info = example.node_info(result, example.OMPL_NODE)
    reason = [r.name for r in parse_termination_reasons(info.status_message)]
    positions = report.program_positions(report.ompl_program(result))
    start = time.perf_counter()
    price = path_cost(
        robot,
        positions,
        clearance_distance_m=example.CLEARANCE_DISTANCE_M,
        weight=example.CLEARANCE_WEIGHT,
        margin_m=profile.contact_manager_config.default_margin,
        lvs_rad=profile.collision_check_config.longest_valid_segment_length,
    )
    price_s = time.perf_counter() - start
    check_price_sane(price, states=len(positions))
    return CostRow(
        **dataclasses.asdict(spec),
        reason=reason,
        ompl_s=info.elapsed_time,
        price_s=price_s,
        **dataclasses.asdict(price),
        path_digest=_digest(np.asarray(positions, dtype=np.float64).tobytes()),
        build=build_identity(),
    )


def run_in_subprocess(spec: RunSpec, *, timeout_s: float = COST_CHILD_TIMEOUT_S) -> CostRow:
    """Run `run_one` in a fresh process and return its row.

    Raises:
        report.SeedHungError: The child outlived `timeout_s`.
        report.SeedRunError: The child exited non-zero; the message carries its stderr.
    """
    try:
        proc = subprocess.run(
            # -u: what the child printed survives the kill.
            [sys.executable, "-u", __file__, "--child", json.dumps(dataclasses.asdict(spec))],
            capture_output=True,
            encoding="utf-8",
            errors="replace",
            check=False,
            timeout=timeout_s,
        )
    except subprocess.TimeoutExpired as expired:
        raise report.SeedHungError(
            spec.seed,
            timeout_s,
            report.captured_text(expired.stdout),
            report.captured_text(expired.stderr),
        ) from expired
    if proc.returncode != 0:
        raise report.SeedRunError(
            f"seed {spec.seed} ({spec.batch}, {spec.mode}) exited {proc.returncode}:\n{proc.stderr}"
        )
    return CostRow(**json.loads(proc.stdout.strip().splitlines()[-1]))


def run_cross_check(seed: int) -> tuple[CostRow, list[CostRow]]:
    """X on one seed: the first path, then thresholds `PRICE_CHECK_RELATIVE` above and below its price."""
    d = example.CLEARANCE_DISTANCE_M
    first = run_in_subprocess(RunSpec("X", seed, 1, FIRST_MODE, FIRST_PRICE_THRESHOLD, d))
    flips = [
        run_in_subprocess(
            RunSpec("X", seed, 1, THRESHOLD_MODE, first.cost * (1 + sign * PRICE_CHECK_RELATIVE), d)
        )
        for sign in (1, -1)
    ]
    return first, flips


# --- batches ------------------------------------------------------------------------------------


def _specs(name: str) -> list[RunSpec]:
    batch = BATCHES[name]
    d = example.CLEARANCE_DISTANCE_M
    if name == "P":
        return [
            RunSpec(name, seed, batch.planners, batch.mode, FIRST_PRICE_THRESHOLD, distance)
            for seed in batch.seeds
            for distance in PRICE_TIME_CLEARANCE_DISTANCES_M
        ]
    if batch.mode == FIRST_MODE:
        threshold = FIRST_PRICE_THRESHOLD
    elif batch.mode == CAP_MODE:
        threshold = CAP_THRESHOLD
    else:
        # V and V1: read once the rule has written it.
        threshold = example.COST_THRESHOLD
    return [RunSpec(name, seed, batch.planners, batch.mode, threshold, d) for seed in batch.seeds]


def _rows_path(out_dir: Path, name: str) -> Path:
    return out_dir / f"{name.replace(chr(39), 'p')}.jsonl"


def _load() -> dict:
    return {"time": datetime.datetime.now().isoformat(timespec="seconds"), "load": os.getloadavg()}


def run_batch(name: str, out_dir: Path) -> list[CostRow]:
    """Run batch `name` serially, appending each row to its JSONL file as it lands.

    Raises:
        UnknownBatchError: `name` is not in `BATCHES`.
        UnpairedSeedError: `name` is in `PAIRED_BATCHES` and the seed cannot reach the planner.
    """
    if name not in BATCHES:
        raise UnknownBatchError(name)
    if name in PAIRED_BATCHES:
        require_paired_seed(f"batch {name}")
    out_dir.mkdir(parents=True, exist_ok=True)
    rows_file = _rows_path(out_dir, name)
    rows_file.write_text("")
    meta = {
        "batch": name,
        "commit": report._commit(),
        "platform": report._platform(),
        "start": _load(),
    }
    rows: list[CostRow] = []

    def keep(row: CostRow) -> None:
        rows.append(row)
        with rows_file.open("a") as f:
            f.write(json.dumps(dataclasses.asdict(row)) + "\n")
        print(
            f"{name} seed {row.seed} D {row.clearance_distance_m} {row.reason} "
            f"L {row.length_rad:.6f} C {row.cost:.6f} ompl {row.ompl_s:.2f} s",
            flush=True,
        )

    if name == "X":
        for seed in BATCHES[name].seeds:
            first, flips = run_cross_check(seed)
            for row in (first, *flips):
                keep(row)
    else:
        for spec in _specs(name):
            keep(run_in_subprocess(spec))
    meta["end"] = _load()
    rows_file.with_suffix(".meta.json").write_text(json.dumps(meta, indent=2))
    return rows


def load_rows(out_dir: Path, name: str) -> list[CostRow]:
    """The rows of batch `name` written by `run_batch`."""
    lines = _rows_path(out_dir, name).read_text().splitlines()
    return [CostRow(**json.loads(line)) for line in lines if line]


def derive(out_dir: Path) -> float:
    """Apply rule (a) to B2 and check A1-A4 on the rows in `out_dir`; returns T."""
    rows = {name: load_rows(out_dir, name) for name in ("F2", "B2", "F2'", "F1", "B1", "X")}
    threshold = derive_threshold([row.cost for row in rows["B2"]])
    x_first = [row for row in rows["X"] if row.mode == FIRST_MODE]
    check_price_cross_check(x_first, [row for row in rows["X"] if row.mode == THRESHOLD_MODE])
    check_order_differs(rows["F2"])
    check_costs_positive([row for batch in rows.values() for row in batch])
    check_reach(rows["B2"], threshold)
    return threshold


def accept(out_dir: Path) -> list[int]:
    """Check A3, A5 and A6 on V and V1; returns A6's improving seeds."""
    v, v1, f1 = (load_rows(out_dir, name) for name in ("V", "V1", "F1"))
    check_costs_positive(v + v1)
    check_validation(v, expected_runs=len(BATCHES["V"].seeds))
    return check_improvement(v1, f1, example.COST_THRESHOLD)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--child", help="RunSpec as JSON: run it in this process")
    parser.add_argument("--batch", choices=sorted(BATCHES))
    parser.add_argument("--derive", action="store_true")
    parser.add_argument("--accept", action="store_true")
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    args = parser.parse_args(argv)
    if args.child is not None:
        print(json.dumps(dataclasses.asdict(run_one(RunSpec(**json.loads(args.child))))))
    elif args.batch is not None:
        run_batch(args.batch, args.out_dir)
    elif args.derive:
        print(f"T = {derive(args.out_dir)} rad; A1-A4 pass")
    elif args.accept:
        print(f"A3, A5, A6 pass; improving seeds {accept(args.out_dir)}")
    else:
        parser.error("one of --child, --batch, --derive, --accept")
    return 0


if __name__ == "__main__":
    sys.exit(main())
