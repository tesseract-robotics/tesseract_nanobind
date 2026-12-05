"""Run the collision-backend benchmarks (#488) and write their tables into the docs.

```bash
pixi run python -m tests.benchmarks.collision_backend_report
```

runs tests/benchmarks/test_collision_backend_benchmarks.py serially, saves pytest-benchmark's
JSON to build/collision_backend_benchmarks.json, and replaces the generated block of
docs/developer/collision-backend-benchmarks.md with the tables. The block is rendered from the
JSON alone, so the same JSON always gives the same block. `--json PATH` renders an existing run
without benchmarking again; `--compare A B` prints how far two runs' minima and medians differ,
case by case.

The estimate of each case is the minimum over its rounds: other work on a shared machine can
only add time to a call, never remove it. The median stands beside it to show the spread.
"""

import argparse
import importlib.metadata
import json
import os
import statistics
import subprocess
import sys
from pathlib import Path

from ..contact_manager_backends import CONTINUOUS_MANAGERS, DISCRETE_MANAGERS

ROOT = Path(__file__).resolve().parents[2]
BENCHMARKS = Path(__file__).resolve().parent / "test_collision_backend_benchmarks.py"
JSON_PATH = ROOT / "build" / "collision_backend_benchmarks.json"
PAGE = ROOT / "docs" / "developer" / "collision-backend-benchmarks.md"
BEGIN = "<!-- collision-backend-benchmarks:begin (generated; do not edit) -->"
END = "<!-- collision-backend-benchmarks:end -->"
COMMAND = "pixi run python -m tests.benchmarks.collision_backend_report"
DISTRIBUTION = "tesseract-robotics-nanobind"
# Seconds to microseconds, for the query tables, and to milliseconds, for the plan table.
US_PER_S = 1e6
MS_PER_S = 1e3
# Significant digits of a reported time: the spread is rarely tighter than 1 %.
SIGNIFICANT = 3
# The order rows appear in; the benchmark file parametrizes the same names.
SCENES = ("robot", "primitives", "mesh", "convex")
TRANSFORMS_ONLY = "transforms"
TEST_TYPES = (TRANSFORMS_ONLY, "FIRST", "CLOSEST", "ALL")


class GeneratedBlockError(LookupError):
    """The docs page lacks the begin/end markers of the generated block."""


class MissingRunError(LookupError):
    """A row of a table has no run for one of its managers."""


def _fmt(value: float) -> str:
    return f"{value:.{SIGNIFICANT}g}"


def _row_label(scene: str, test_type: str) -> str:
    if test_type == TRANSFORMS_ONLY:
        return f"{scene}, transforms only"
    return f"{scene} `{test_type}`"


def _margins(runs: list[dict]) -> str:
    margins: dict[str, set[float]] = {}
    for run in runs:
        info = run["extra_info"]
        if info["kind"] == "query":
            margins.setdefault(info["scene"], set()).add(info["margin_m"])
    return ", ".join(
        f"{scene} {' / '.join(f'{m:g}' for m in sorted(margins[scene]))} m"
        for scene in SCENES
        if scene in margins
    )


def _query_table(runs: list[dict], managers: tuple[str, ...], kind: str) -> list[str]:
    """Minimum µs per scene and test type (rows) and manager (columns), the median beside it."""
    cells = {
        (r["extra_info"]["scene"], r["extra_info"]["test_type"], r["extra_info"]["manager"]): r
        for r in runs
        if r["extra_info"]["kind"] == "query" and r["extra_info"]["manager"] in managers
    }
    lines = [
        f"| {kind} query | " + " | ".join(f"`{m}`" for m in managers) + " |",
        "|---|" + "---|" * len(managers),
    ]
    for scene in SCENES:
        for test_type in TEST_TYPES:
            row = [cells.get((scene, test_type, m)) for m in managers]
            if not any(row):
                continue
            missing = [m for m, run in zip(managers, row, strict=True) if run is None]
            if missing:
                raise MissingRunError(f"{scene} {test_type}: no run for {missing}")
            fastest = min(run["stats"]["min"] for run in row)
            counts = {run["extra_info"]["contacts"] for run in row}
            out = []
            for run in row:
                stats = run["stats"]
                text = f"{_fmt(stats['min'] * US_PER_S)} ({_fmt(stats['median'] * US_PER_S)})"
                if stats["min"] == fastest:
                    text = f"**{text}**"
                if len(counts) > 1:
                    text += f" [{run['extra_info']['contacts']} contacts]"
                out.append(text)
            lines.append(f"| {_row_label(scene, test_type)} | " + " | ".join(out) + " |")
    return lines


def _plan_table(runs: list[dict]) -> list[str]:
    order = {name: i for i, name in enumerate((*DISCRETE_MANAGERS, *CONTINUOUS_MANAGERS))}
    plans = sorted(
        (r for r in runs if r["extra_info"]["kind"] == "plan"),
        key=lambda r: order[r["extra_info"]["manager"]],
    )
    fastest = {
        evaluator: min(
            r["stats"]["min"] for r in plans if r["extra_info"]["evaluator"] == evaluator
        )
        for evaluator in {r["extra_info"]["evaluator"] for r in plans}
    }
    lines = [
        "| manager | evaluator | minimum (ms) | median (ms) | rounds |",
        "|---|---|---|---|---|",
    ]
    for run in plans:
        stats, info = run["stats"], run["extra_info"]
        minimum = _fmt(stats["min"] * MS_PER_S)
        if stats["min"] == fastest[info["evaluator"]]:
            minimum = f"**{minimum}**"
        lines.append(
            f"| `{info['manager']}` | `{info['evaluator']}` | {minimum} "
            f"| {_fmt(stats['median'] * MS_PER_S)} | {stats['rounds']} |"
        )
    return lines


def render(data: dict) -> str:
    """The generated block of the docs page, from pytest-benchmark's JSON alone.

    Args:
        data: pytest-benchmark's JSON, with the `context` this script adds.

    Returns:
        The markdown between the begin and end markers, markers included.
    """
    machine, context = data["machine_info"], data["context"]
    runs = data["benchmarks"]
    lines = [BEGIN, ""]
    lines += [
        f"- Date: {data['datetime'][:10]}",
        f"- Platform: {machine['system']} {machine['release']} {machine['machine']}, "
        f"{machine['cpu']['brand_raw']}, {machine['cpu']['count']} logical CPUs",
        f"- Python {machine['python_version']}, `{DISTRIBUTION}` {context['wheel_version']}",
        f"- Load average when the run started: {context['load_average']:.1f}",
        f"- Command: `{COMMAND}`",
        f"- Contact margin: {_margins(runs)}",
        "",
        "Contact queries, minimum µs per call over the rounds (median in brackets); the manager",
        "with the lowest minimum of each row in bold. A query sets the transforms and runs",
        "`contactTest`; the transforms-only rows time the first part alone.",
        "",
        *_query_table(runs, DISCRETE_MANAGERS, "discrete"),
        "",
        *_query_table(runs, CONTINUOUS_MANAGERS, "cast"),
        "",
        "Glass-upright TrajOpt plan, one held `TaskComposer`, one warm-up plan per manager; the",
        "lowest minimum per evaluator in bold:",
        "",
        *_plan_table(runs),
        "",
        END,
    ]
    return "\n".join(lines)


def write_page(block: str, page: Path = PAGE) -> None:
    """Replace the generated block of `page` with `block`.

    Raises:
        GeneratedBlockError: `page` lacks the markers.
    """
    text = page.read_text(encoding="utf-8")
    if BEGIN not in text or END not in text:
        raise GeneratedBlockError(f"{page}: no generated block between {BEGIN!r} and {END!r}")
    head, rest = text.split(BEGIN, 1)
    _, tail = rest.split(END, 1)
    page.write_text(head + block + tail, encoding="utf-8")


def run_benchmarks(json_path: Path) -> None:
    """Run the benchmarks serially (pytest-benchmark disables itself under xdist)."""
    load_average = os.getloadavg()[0]
    json_path.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            sys.executable,
            "-m",
            "pytest",
            str(BENCHMARKS),
            "-q",
            "-p",
            "no:cacheprovider",
            f"--benchmark-json={json_path}",
        ],
        cwd=ROOT,
        check=True,
    )
    data = json.loads(json_path.read_text(encoding="utf-8"))
    data["context"] = {
        "load_average": load_average,
        "wheel_version": importlib.metadata.version(DISTRIBUTION),
    }
    json_path.write_text(json.dumps(data, indent=2), encoding="utf-8")


def _case(run: dict) -> tuple[str, ...]:
    info = run["extra_info"]
    if info["kind"] == "plan":
        return ("plan", info["evaluator"], info["manager"])
    return (info["scene"], info["test_type"], info["manager"])


def compare(first: dict, second: dict) -> dict[str, dict[str, float]]:
    """How far two runs differ, case by case, in their minima and in their medians.

    Args:
        first: One run's pytest-benchmark JSON.
        second: Another run's, of the same cases.

    Returns:
        For `"min"` and `"median"`: the median and the largest |ratio − 1| over the cases, and
        the case with the largest.

    Raises:
        MissingRunError: The runs do not hold the same cases.
    """
    a = {_case(r): r["stats"] for r in first["benchmarks"]}
    b = {_case(r): r["stats"] for r in second["benchmarks"]}
    if a.keys() != b.keys():
        raise MissingRunError(f"cases in one run only: {sorted(a.keys() ^ b.keys())}")
    out = {}
    for statistic in ("min", "median"):
        deviations = sorted(
            (abs(b[case][statistic] / a[case][statistic] - 1.0), case) for case in a
        )
        worst, worst_case = deviations[-1]
        out[statistic] = {
            "median": statistics.median(d for d, _ in deviations),
            "worst": worst,
            "worst_case": " ".join(worst_case),
        }
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--json", type=Path, help="render this JSON instead of benchmarking")
    parser.add_argument(
        "--compare", type=Path, nargs=2, metavar=("A", "B"), help="compare two runs' JSON"
    )
    args = parser.parse_args()
    if args.compare:
        first, second = (json.loads(p.read_text(encoding="utf-8")) for p in args.compare)
        for statistic, result in compare(first, second).items():
            print(
                f"{statistic}: median |ratio - 1| {result['median']:.1%}, "
                f"worst {result['worst']:.1%} ({result['worst_case']})"
            )
        return
    json_path = args.json or JSON_PATH
    if args.json is None:
        run_benchmarks(json_path)
    block = render(json.loads(json_path.read_text(encoding="utf-8")))
    write_page(block)
    print(block)


if __name__ == "__main__":
    main()
