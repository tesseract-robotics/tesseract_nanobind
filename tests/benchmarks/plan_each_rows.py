"""Report first and repeated requests with the cost of unsuccessful attempts."""

import csv
from collections.abc import Callable
from typing import Final, TextIO

from .plan_each_cases import (
    CLEAR,
    OMPL_PLANNERS,
    OMPL_SECONDS,
    WORKERS,
    checked_planning_call,
    make_scene,
)
from .planning_measurements import NANOSECONDS_PER_SECOND, PlanningBenchmarkError, SolveTotals

REPEATS: Final = 7
COLUMNS: Final = (
    "pipeline",
    "api",
    "requests",
    "workers",
    "ompl_planners",
    "ompl_timeout_s",
    "phase",
    "calls",
    "mean_wall_s",
    "valid",
    "attempted",
    "valid_per_s",
    "peak_mib",
    "failures",
    "timeouts",
    "elapsed_solve_s",
    "success_fraction",
    "unchecked",
    "requested",
    "batch_exceptions",
    "batch_timeouts",
    "unobserved_batch_slots",
    "elapsed_wall_s",
)


def write_rows(
    pipeline: str, count: int, batched: bool, output: TextIO, peak_mib: Callable[[], float]
) -> None:
    """Write all independent attempts before failing a case with invalid requests."""
    if not 1 <= count <= len(CLEAR):
        raise PlanningBenchmarkError(f"Expected 1 to {len(CLEAR)} fixed requests, got {count}")
    run = checked_planning_call(make_scene(), pipeline, CLEAR[:count], batched=batched)
    api = "plan_each" if batched else "plan"
    ompl = pipeline == "OMPLPipeline"
    errors: list[str] = []
    writer = csv.writer(output)
    for phase, rounds in (("first", 1), ("repeated", REPEATS)):
        totals = SolveTotals()
        case = f"{pipeline} {api}, {count} requests, {phase}"
        for index in range(1, rounds + 1):
            totals.measure(f"{case}, round {index}", run)
        elapsed = totals.elapsed_wall_ns / NANOSECONDS_PER_SECOND
        solve_time = totals.elapsed_ns / NANOSECONDS_PER_SECOND
        if not elapsed:
            raise PlanningBenchmarkError(f"{case}: no measurable wall time")
        writer.writerow(
            [
                pipeline,
                api,
                count,
                WORKERS,
                OMPL_PLANNERS if ompl else "",
                OMPL_SECONDS if ompl else "",
                phase,
                rounds,
                f"{elapsed / rounds:.6f}",
                totals.valid_plans,
                totals.attempts,
                f"{totals.valid_plans / elapsed:.2f}",
                f"{peak_mib():.1f}",
                totals.failures,
                totals.timeouts,
                f"{solve_time:.9f}",
                f"{totals.valid_plans / totals.attempts:.6f}" if totals.attempts else "",
                ", ".join(sorted(totals.unchecked)),
                count * rounds,
                totals.batch_exceptions,
                totals.batch_timeouts,
                totals.unobserved_batch_slots,
                f"{elapsed:.9f}",
            ]
        )
        output.flush()
        errors.extend(totals.errors)
    if errors:
        raise PlanningBenchmarkError("\n".join(errors))
