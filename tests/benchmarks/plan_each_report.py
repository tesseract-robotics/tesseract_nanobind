"""Time independent plans in fresh processes on Linux and macOS."""

import csv
import multiprocessing
import resource
import sys
from time import perf_counter
from typing import Final

from .plan_each_cases import (
    CLEAR,
    OMPL_PLANNERS,
    OMPL_SECONDS,
    WORKERS,
    make_scene,
    planning_call,
    validate_path,
)

# ru_maxrss is in bytes on Darwin and KiB on Linux.
RSS_UNITS_PER_MIB: Final = 1024**2 if sys.platform == "darwin" else 1024
REPEATS: Final = 7


def measure(pipeline: str, count: int, batched: bool) -> None:
    """Keep process start, scene setup and validation outside the wall time."""
    robot = make_scene()
    requests = CLEAR[:count]
    run = planning_call(robot, pipeline, requests, batched=batched)
    ompl = pipeline == "OMPLPipeline"
    for phase, rounds in (("first", 1), ("repeated", REPEATS)):
        elapsed = 0.0
        valid = 0
        for _ in range(rounds):
            start = perf_counter()
            results = run()
            elapsed += perf_counter() - start
            for request, result in zip(requests, results, strict=True):
                validate_path(robot, result, request)
                valid += 1
            del result, results
        peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / RSS_UNITS_PER_MIB
        csv.writer(sys.stdout).writerow(
            [
                pipeline,
                "plan_each" if batched else "plan",
                count,
                WORKERS,
                OMPL_PLANNERS if ompl else "",
                OMPL_SECONDS if ompl else "",
                phase,
                rounds,
                f"{elapsed / rounds:.6f}",
                valid,
                rounds * count,
                f"{valid / elapsed:.2f}",
                f"{peak:.1f}",
            ]
        )


def main() -> None:
    """Start one case at a time so process memory and CPU budget belong to that case."""
    csv.writer(sys.stdout).writerow(
        [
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
        ]
    )
    context = multiprocessing.get_context("spawn")
    for pipeline in ("TrajOptPipeline", "OMPLPipeline"):
        for count in (1, len(CLEAR)):
            for batched in (False, True):
                child = context.Process(target=measure, args=(pipeline, count, batched))
                child.start()
                child.join()
                if child.exitcode != 0:
                    raise SystemExit(f"{pipeline}, {count} requests, batched={batched} failed")


if __name__ == "__main__":
    main()
