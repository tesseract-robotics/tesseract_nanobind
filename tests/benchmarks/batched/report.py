"""Rebuild the documentation tables from the raw paired measurements."""

import argparse
import csv
from collections import defaultdict
from pathlib import Path
from statistics import median

from .results import paired_change
from .timing import InvalidTimingError

NS_PER_SECOND = 1_000_000_000
NS_PER_MS = 1_000_000
NS_PER_US = 1_000

TITLES = {
    "million": "One million inputs per call",
    "kinematics": "Kinematics by batch size",
    "transforms": "Rigid transforms and vectors",
    "distance-fields": "Signed distance fields",
    "contacts": "Contact managers and result arrays",
    "joint-contacts": "Joint positions to contacts",
    "planning": "Independent planning requests",
}
type Samples = list[dict[str, str]]


def _time(ns: float) -> str:
    if ns >= NS_PER_SECOND / 10:
        return f"{ns / NS_PER_SECOND:.3f} s"
    if ns >= NS_PER_MS:
        return f"{ns / NS_PER_MS:.2f} ms"
    return f"{ns / NS_PER_US:.2f} µs"


def _row(name: str, inputs: int, samples: Samples, *, prepared: bool) -> str:
    def values(field: str) -> list[int]:
        return [int(row[field]) for row in samples]

    batch, cpp = values("batch_ns"), values("cpp_ns")
    control = values("prepared_ns") if prepared else batch
    change, low, high = paired_change(control, cpp)
    method, _, detail = name.partition(" · ")
    label = f"`{method}` {detail}".rstrip()
    cells = [label, f"{inputs:,}"]
    if samples[0]["loop_ns"]:
        loop = median(values("loop_ns"))
        cells += [_time(loop), _time(median(batch)), f"{loop / median(batch):.2f}×"]
    else:
        cells += ["—", _time(median(batch)), "—"]
    if prepared:
        cells.append(_time(median(control)))
    cells += [_time(median(cpp)), f"{change:+.1f}% [{low:+.1f}, {high:+.1f}]"]
    return "| " + " | ".join(cells) + " |"


def render(path: Path) -> str:
    """Group comparable timings, keeping the prepared path in its own column."""
    groups: dict[str, dict[tuple[str, int], Samples]] = {
        section: defaultdict(list) for section in TITLES
    }
    with path.open(newline="", encoding="utf-8") as file:
        for row in csv.DictReader(file):
            section = row["section"]
            if row["operation"].startswith("Robot.contacts_each"):
                section = "joint-contacts"
            groups[section][row["operation"], int(row["inputs"])].append(row)
    blocks = []
    for section, cases in groups.items():
        if not cases:
            continue
        prepared = section in {"planning", "joint-contacts"}
        columns = ["Operation", "Inputs", "Loop", "Batch", "Gain"]
        if prepared:
            columns += ["Prepared Python", "Prepared C++", "Prepared Δ [Q1, Q3]"]
        else:
            columns += ["C++", "Δ [Q1, Q3]"]
        lines = [
            f"### {TITLES[section]}",
            "",
            "| " + " | ".join(columns) + " |",
            "| --- |" + " ---: |" * (len(columns) - 1),
        ]
        for (name, count), samples in cases.items():
            lines.append(_row(name, count, samples, prepared=prepared))
        blocks.append("\n".join(lines))
    if not blocks:
        raise InvalidTimingError(f"No measurements in {path}")
    return "\n\n".join(blocks) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    print(render(parser.parse_args().csv), end="")
