"""Time independent plans in fresh processes on Linux and macOS."""

import csv
import multiprocessing
import resource
import sys
from typing import Final

from .plan_each_cases import CLEAR
from .plan_each_rows import COLUMNS, write_rows

# ru_maxrss is in bytes on Darwin and KiB on Linux.
RSS_UNITS_PER_MIB: Final = 1024**2 if sys.platform == "darwin" else 1024


def _peak_mib() -> float:
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / RSS_UNITS_PER_MIB


def measure(pipeline: str, count: int, batched: bool) -> None:
    """Keep process start, scene setup and validation outside the wall time."""
    write_rows(pipeline, count, batched, sys.stdout, _peak_mib)


def main() -> None:
    """Start one case at a time so process memory and CPU budget belong to that case."""
    csv.writer(sys.stdout).writerow(COLUMNS)
    sys.stdout.flush()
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
