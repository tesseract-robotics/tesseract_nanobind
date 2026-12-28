"""Preserve paired intervals in CSV. Calculate each difference before summarizing."""

import csv
from collections.abc import Sequence
from pathlib import Path

import numpy as np

from .timing import InvalidTimingError, Observations, orders

# Full high-level calls and equivalent prepared kernels occupy different columns.
PATHS = {
    2: ("batch", "cpp"),
    3: ("loop", "batch", "cpp"),
    4: ("loop", "batch", "prepared", "cpp"),
}
FIELDS = (
    "section",
    "operation",
    "inputs",
    "round",
    "order",
    "loop_ns",
    "batch_ns",
    "prepared_ns",
    "cpp_ns",
)
PERCENT = 100
QUARTILES = (50, 25, 75)
type Table = dict[tuple[str, str, int], Observations]


def paired_change(batch: Sequence[int], cpp: Sequence[int]) -> tuple[float, float, float]:
    """Median, lower quartile and upper quartile of the paired elapsed-time change in percent."""
    if len(batch) != len(cpp) or not cpp or min(cpp) <= 0 or min(batch) <= 0:
        raise InvalidTimingError("Expected matched positive timing samples")
    delta = (np.divide(batch, cpp) - 1) * PERCENT
    middle, low, high = np.percentile(delta, QUARTILES)
    return float(middle), float(low), float(high)


def save(path: Path, table: Table) -> None:
    """One row per complete paired round. Missing controls are blank, never zero."""
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        for (section, operation, count), observations in table.items():
            width = len(observations[0])
            paths = PATHS[width]
            schedule = orders(width)
            for index, row in enumerate(observations):
                order = schedule[index % len(schedule)]
                writer.writerow(
                    {
                        "section": section,
                        "operation": operation,
                        "inputs": count,
                        "round": index + 1,
                        "order": " ".join(paths[i] for i in order),
                        **{f"{name}_ns": value for name, value in zip(paths, row, strict=True)},
                    }
                )
