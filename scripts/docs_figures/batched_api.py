"""Batched calls against the Python loop they replace, and their scaling over threads, measured.

The benchmark is `tests/benchmarks/test_batched_api.py` (ABB IRB2400, OPW IK, 1000 random
configurations; 100 x 1000 rows for the thread runs). `pixi run docs-figures-measure batched_api`
runs it serially through pytest-benchmark and distills the result into
`docs/assets/figures/data/batched_api.json` (per benchmark: rows, median, min and IQR, plus the
hardware, OS, library build and timestamp of the run); the figure renders deterministically from
that file. An existing pytest-benchmark JSON distills the same way:

    pixi run python -m scripts.docs_figures.batched_api --distill RUN.json [LATER_RUN.json ...]

A benchmark present in several runs takes its stats from the last run that has it.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Final

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.figure import Figure
from matplotlib.ticker import FixedLocator, NullFormatter, NullLocator

from scripts.docs_figures.style import (
    BLUE,
    COLUMN_WIDTH_IN,
    FIGURES_DIR,
    GREEN,
    ORANGE,
    PURPLE,
    REPO_ROOT,
    Theme,
)

DATA_PATH: Final[Path] = FIGURES_DIR / "data" / "batched_api.json"
DATA_FORMAT: Final[int] = 1
BENCHMARK: Final[Path] = REPO_ROOT / "tests" / "benchmarks" / "test_batched_api.py"
RAW_JSON: Final[Path] = REPO_ROOT / "build" / "docs-figures-measure" / "batched_api-raw.json"
# s: 30 benchmarks of about 1 s each (pytest-benchmark's default max time per benchmark) plus
# calibration; 20 x that on a loaded machine.
MEASURE_TIMEOUT_S: Final[float] = 1200.0
# ns per s: the figure's unit is ns per row.
NS_PER_S: Final[float] = 1e9

# (case in tests/benchmarks/test_batched_api.py CASES, label), drawn top to bottom.
OPERATIONS: Final[tuple[tuple[str, str], ...]] = (
    ("fwd_kin", "FK, one link"),
    ("jacobian", "Jacobian"),
    ("jacobian_relative", "relative Jacobian"),
    ("inv_kin", "IK, OPW"),
    ("link_transforms", "environment FK"),
    ("compose", "compose"),
    ("manipulability", "manipulability"),
)
THREADS: Final[tuple[int, ...]] = (1, 2, 4, 8)
# (series key, label, colour, line style, loop case of its reference line or None)
THREAD_SERIES: Final[tuple[tuple[str, str, str, str, str | None], ...]] = (
    ("fwd_kin", "FK", BLUE, "-", "fwd_kin"),
    ("inv_kin", "IK", ORANGE, "-", "inv_kin"),
    ("jacobian", "Jacobian, one shared group", GREEN, "--", "jacobian"),
    ("jacobian_group_per_thread", "Jacobian, one group per thread", GREEN, "-", None),
)
# Loop cases whose reference-line label sits below the line: the FK and Jacobian loops are
# within 25 % of each other, so their labels go on opposite sides.
LABEL_BELOW: Final[frozenset[str]] = frozenset({"jacobian"})
LOOP_COLOR: Final[str] = PURPLE
BATCHED_COLOR: Final[str] = BLUE

_VS_LOOP: Final[re.Pattern[str]] = re.compile(r"test_batched_vs_loop\[(\w+)-(loop|batched)\]")
_THREADS: Final[re.Pattern[str]] = re.compile(r"test_batched_threads\[(\w+)-(\d+)\]")
_GROUP_PER_THREAD: Final[re.Pattern[str]] = re.compile(
    r"test_jacobian_threads_group_per_thread\[(\d+)\]"
)


class MeasurementDataError(ValueError):
    """The committed measurement JSON does not have the shape the figure draws."""


# --------------------------------------------------------------------------- measuring


def _row(benchmark: dict[str, Any], run: int) -> dict[str, Any]:
    """One pytest-benchmark entry, its stats in seconds, tagged with the run it came from."""
    stats = benchmark["stats"]
    return {
        "name": benchmark["name"],
        "group": benchmark["group"],
        "rows": benchmark["extra_info"]["rows"],
        "median_s": stats["median"],
        "min_s": stats["min"],
        "iqr_s": stats["iqr"],
        "rounds": stats["rounds"],
        "run": run,
    }


def _run(report: dict[str, Any], load_average: list[float] | None) -> dict[str, Any]:
    """What one pytest-benchmark report says about where and on what it ran."""
    machine = report["machine_info"]
    commit = report["commit_info"]
    return {
        "measured_at": report["datetime"],
        "hardware": {
            "cpu": machine["cpu"]["brand_raw"],
            "logical_cpus": machine["cpu"]["count"],
            "os": f"{machine['system']}-{machine['release']}-{machine['machine']}",
            "python": machine["python_version"],
            # Machine load when the run started: other work on the host inflates times. A report
            # distilled after the fact does not carry it (None).
            "load_average_1_5_15": load_average,
        },
        "git_commit": commit["id"],
        "git_dirty": commit["dirty"],
    }


def distill(
    reports: list[dict[str, Any]], load_averages: list[list[float] | None]
) -> dict[str, Any]:
    """The figure's data from pytest-benchmark reports, later reports overriding earlier ones.

    Args:
        reports: pytest-benchmark `--benchmark-json` contents, oldest first.
        load_averages: Per report, the 1/5/15-min load average when it started, or None.

    Returns:
        The measurement JSON content: runs (hardware, commit, timestamp), library build, rows.
    """
    from importlib.metadata import version

    from tesseract_robotics.build_identity import UPSTREAM_SOURCES

    rows: dict[str, dict[str, Any]] = {}
    for run, report in enumerate(reports):
        for benchmark in report["benchmarks"]:
            rows[benchmark["name"]] = _row(benchmark, run)
    return {
        "format": DATA_FORMAT,
        "benchmark": BENCHMARK.relative_to(REPO_ROOT).as_posix(),
        "runs": [_run(r, load) for r, load in zip(reports, load_averages, strict=True)],
        "library": {
            "tesseract_robotics": version("tesseract-robotics-nanobind"),
            "upstream": {s.repository: s.sha for s in UPSTREAM_SOURCES},
        },
        "rows": sorted(rows.values(), key=lambda r: r["name"]),
    }


def _write(data: dict[str, Any]) -> Path:
    DATA_PATH.parent.mkdir(parents=True, exist_ok=True)
    DATA_PATH.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")
    return DATA_PATH


def measure() -> Path:
    """Run the benchmark file serially (no xdist) and write the measurement JSON."""
    load = [round(x, 2) for x in os.getloadavg()]
    RAW_JSON.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            sys.executable,
            "-m",
            "pytest",
            BENCHMARK.relative_to(REPO_ROOT).as_posix(),
            "--benchmark-only",
            "-p",
            "no:cacheprovider",
            "-p",
            "no:xdist",
            f"--benchmark-json={RAW_JSON}",
        ],
        cwd=REPO_ROOT,
        check=True,
        timeout=MEASURE_TIMEOUT_S,
    )
    return _write(distill([json.loads(RAW_JSON.read_text())], [load]))


# --------------------------------------------------------------------------- drawing


@dataclass(frozen=True)
class Measurement:
    """The committed measurement, as ns per row."""

    loop_ns: dict[str, float]  # case -> median ns per row, Python loop
    batched_ns: dict[str, float]  # case -> median ns per row, batched call
    threads_ns: dict[str, dict[int, float]]  # series key -> threads -> median ns per row
    runs: list[dict[str, Any]]


def _per_row_ns(row: dict[str, Any]) -> float:
    return row["median_s"] * NS_PER_S / row["rows"]


def compute() -> Measurement:
    """Load and validate the committed measurement (never measures)."""
    if not DATA_PATH.exists():
        raise MeasurementDataError(
            f"{DATA_PATH.relative_to(REPO_ROOT)} is missing: "
            "run `pixi run docs-figures-measure batched_api`"
        )
    data = json.loads(DATA_PATH.read_text())
    if data.get("format") != DATA_FORMAT:
        raise MeasurementDataError(f"format {data.get('format')!r}, expected {DATA_FORMAT}")
    loop: dict[str, float] = {}
    batched: dict[str, float] = {}
    threads: dict[str, dict[int, float]] = {key: {} for key, *_ in THREAD_SERIES}
    for row in data["rows"]:
        if match := _VS_LOOP.fullmatch(row["name"]):
            case, path = match.groups()
            (loop if path == "loop" else batched)[case] = _per_row_ns(row)
        elif match := _THREADS.fullmatch(row["name"]):
            threads[match[1]][int(match[2])] = _per_row_ns(row)
        elif match := _GROUP_PER_THREAD.fullmatch(row["name"]):
            threads["jacobian_group_per_thread"][int(match[1])] = _per_row_ns(row)
        else:
            raise MeasurementDataError(f"unknown benchmark {row['name']!r}")
    cases = {case for case, _ in OPERATIONS}
    if set(loop) != cases or set(batched) != cases:
        raise MeasurementDataError(f"loop {sorted(loop)} / batched {sorted(batched)} != {cases}")
    for key, by_threads in threads.items():
        if set(by_threads) != set(THREADS):
            raise MeasurementDataError(f"{key}: threads {sorted(by_threads)} != {THREADS}")
    return Measurement(loop_ns=loop, batched_ns=batched, threads_ns=threads, runs=data["runs"])


def _bars(ax, data: Measurement, theme: Theme) -> None:
    y = np.arange(len(OPERATIONS))
    height = 0.38
    loop = [data.loop_ns[case] for case, _ in OPERATIONS]
    batched = [data.batched_ns[case] for case, _ in OPERATIONS]
    ax.barh(y - height / 2, loop, height, color=LOOP_COLOR, label="Python loop")
    ax.barh(y + height / 2, batched, height, color=BATCHED_COLOR, label="batched call")
    ax.set_xscale("log")
    ax.set_xlim(5, 1e5)
    ax.xaxis.set_major_locator(FixedLocator([10, 100, 1000, 10000]))
    ax.xaxis.set_minor_formatter(NullFormatter())
    ax.set_xticklabels(["10", "100", "1000", "10 000"])
    for yi, (lo, ba) in enumerate(zip(loop, batched, strict=True)):
        ratio = lo / ba
        ax.text(
            lo * 1.15,
            yi - height / 2,
            f"{ratio:.0f}×" if ratio >= 10 else f"{ratio:.1f}×",
            va="center",
            ha="left",
            fontsize=8.0,
            color=theme.ink,
            fontweight="bold",
        )
    ax.set_yticks(y, [label for _, label in OPERATIONS])
    ax.set_ylim(len(OPERATIONS) - 0.5, -0.5)
    ax.grid(axis="y", visible=False)
    ax.set_xlabel("ns per row (log scale)")
    ax.set_title("Loop vs batched, 1000 rows: ratio = loop / batched")
    ax.legend(loc="lower right")


def _threads(ax, data: Measurement, theme: Theme) -> None:
    for key, label, color, style, _ in THREAD_SERIES:
        values = [data.threads_ns[key][t] for t in THREADS]
        ax.plot(THREADS, values, style, color=color, marker="o", ms=4.0, label=label)
    for key, label, color, _, loop_case in THREAD_SERIES:
        if loop_case is None:
            continue
        level = data.loop_ns[loop_case]
        ax.axhline(level, color=color, lw=0.9, ls=":")
        below = loop_case in LABEL_BELOW
        ax.text(
            THREADS[-1],
            level / 1.08 if below else level * 1.08,
            f"{label.split(',')[0]}, Python loop",
            ha="right",
            va="top" if below else "bottom",
            fontsize=7.5,
            color=theme.muted,
        )
    ax.set_xscale("log", base=2)
    ax.set_yscale("log")
    ax.set_xticks(THREADS, [str(t) for t in THREADS])
    ax.xaxis.set_minor_locator(NullLocator())
    ax.yaxis.set_major_locator(FixedLocator([50, 100, 200, 500, 1000, 2000, 5000]))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.set_yticklabels(["50", "100", "200", "500", "1000", "2000", "5000"])
    ax.set_ylim(50, 9000)
    ax.set_xlabel("threads (rows split with np.array_split)")
    ax.set_ylabel("ns per row (log scale)")
    ax.set_title("Batched calls over threads, 100 000 rows")
    ax.legend(loc="lower left", ncols=2)


def _run_note(run: dict[str, Any]) -> str:
    load = run["hardware"]["load_average_1_5_15"]
    return f"{run['measured_at'][:16].replace('T', ' ')} UTC" + (
        f", 1-min load {load[0]:.0f}" if load is not None else ""
    )


def draw(data: Measurement, theme: Theme) -> Figure:
    """Loop vs batched per operation (top), and the batched calls over threads (bottom)."""
    fig = plt.figure(figsize=(COLUMN_WIDTH_IN, 6.4))
    grid = fig.add_gridspec(2, 1, left=0.2, right=0.97, bottom=0.11, top=0.96, hspace=0.42)
    _bars(fig.add_subplot(grid[0]), data, theme)
    _threads(fig.add_subplot(grid[1]), data, theme)
    hw = data.runs[-1]["hardware"]
    fig.text(
        0.0,
        0.005,
        f"Median of pytest-benchmark rounds; ABB IRB2400. {hw['cpu']}, {hw['logical_cpus']} "
        f"logical CPUs, Python {hw['python']}. Runs: "
        + "; ".join(_run_note(r) for r in data.runs)
        + ".",
        fontsize=7.0,
        color=theme.muted,
        ha="left",
        va="bottom",
        wrap=True,
    )
    return fig


def inputs() -> list[Path]:
    """The committed measurement: the figure draws nothing else."""
    return [DATA_PATH]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--distill",
        type=Path,
        nargs="+",
        required=True,
        metavar="RUN.json",
        help="pytest-benchmark JSON reports, oldest first; writes the measurement JSON",
    )
    reports = [json.loads(path.read_text()) for path in parser.parse_args().distill]
    print(_write(distill(reports, [None] * len(reports))).relative_to(REPO_ROOT))
