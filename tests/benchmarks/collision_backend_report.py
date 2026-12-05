"""Run the collision-backend benchmarks (#488) and write their tables into the docs.

```bash
pixi run python -m tests.benchmarks.collision_backend_report
```

runs tests/benchmarks/test_collision_backend_benchmarks.py serially, saves pytest-benchmark's
JSON to build/collision_backend_benchmarks.json, and replaces the generated block of
docs/developer/collision-backend-benchmarks.md with the tables. The block is rendered from the
JSON alone, so the same JSON always gives the same block. `--json PATH` renders an existing run
without benchmarking again; `--preliminary` marks the run as taken on a loaded machine.
"""

import argparse
import importlib.metadata
import json
import os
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
# Seconds to microseconds, for the query tables.
US_PER_S = 1e6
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
    """Median µs per scene and test type (rows) and manager (columns), Q1–Q3 beside it."""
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
            fastest = min(run["stats"]["median"] for run in row)
            counts = {run["extra_info"]["contacts"] for run in row}
            out = []
            for run in row:
                stats = run["stats"]
                text = (
                    f"{_fmt(stats['median'] * US_PER_S)} "
                    f"({_fmt(stats['q1'] * US_PER_S)}–{_fmt(stats['q3'] * US_PER_S)})"
                )
                if stats["median"] == fastest:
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
    lines = [
        "| manager | evaluator | median (s) | Q1–Q3 (s) | rounds |",
        "|---|---|---|---|---|",
    ]
    for run in plans:
        stats, info = run["stats"], run["extra_info"]
        lines.append(
            f"| `{info['manager']}` | `{info['evaluator']}` | {_fmt(stats['median'])} "
            f"| {_fmt(stats['q1'])}–{_fmt(stats['q3'])} | {stats['rounds']} |"
        )
    return lines


def render(data: dict, preliminary: bool) -> str:
    """The generated block of the docs page, from pytest-benchmark's JSON alone.

    Args:
        data: pytest-benchmark's JSON, with the `context` this script adds.
        preliminary: Mark the run as taken on a machine other work was loading.

    Returns:
        The markdown between the begin and end markers, markers included.
    """
    machine, context = data["machine_info"], data["context"]
    runs = data["benchmarks"]
    lines = [BEGIN, ""]
    if preliminary:
        lines += [
            '!!! warning "Preliminary"',
            "    Measured while other test suites ran on the same machine. Rerun on a quiet",
            "    machine before drawing conclusions from small differences.",
            "",
        ]
    lines += [
        f"- Date: {data['datetime'][:10]}",
        f"- Platform: {machine['system']} {machine['release']} {machine['machine']}, "
        f"{machine['cpu']['brand_raw']}, {machine['cpu']['count']} logical CPUs",
        f"- Python {machine['python_version']}, `{DISTRIBUTION}` {context['wheel_version']}",
        f"- Load average when the run started: {context['load_average']:.1f}",
        f"- Command: `{COMMAND}`",
        f"- Contact margin: {_margins(runs)}",
        "",
        "Contact queries, median µs per call (Q1–Q3); the fastest manager of each row in bold.",
        "A query sets the transforms and runs `contactTest`; the transforms-only rows time the",
        "first part alone.",
        "",
        *_query_table(runs, DISCRETE_MANAGERS, "discrete"),
        "",
        *_query_table(runs, CONTINUOUS_MANAGERS, "cast"),
        "",
        "Glass-upright TrajOpt plan, one held `TaskComposer`, one warm-up plan per manager:",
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


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--json", type=Path, help="render this JSON instead of benchmarking")
    parser.add_argument("--preliminary", action="store_true", help="mark the run preliminary")
    args = parser.parse_args()
    json_path = args.json or JSON_PATH
    if args.json is None:
        run_benchmarks(json_path)
    block = render(json.loads(json_path.read_text(encoding="utf-8")), args.preliminary)
    write_page(block)
    print(block)


if __name__ == "__main__":
    main()
