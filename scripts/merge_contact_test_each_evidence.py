"""Merge the contactTest_each evidence runs into the docs data file, with the paired statistics.

Takes the JSON of one `scaling` run and two `msweep` runs of `scripts/bench_contact_test_each.py`
(Coal, then Bullet) and writes `docs/assets/figures/data/contact_test_each.json`: the three runs
as they are, plus `paired_summary`, the per-round ratios the user guide quotes (median and
quartiles over the rounds). A run made from a dirty tree, or the three from different commits,
is refused: the data file names one commit.

Run with `pixi run merge-contact-test-each-evidence --scaling S.json --msweep M.json
--msweep-bullet B.json`.
"""

import argparse
import json
from collections.abc import Callable, Sequence
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
OUT_DEFAULT = REPO / "docs/assets/figures/data/contact_test_each.json"


class EvidenceProvenanceError(RuntimeError):
    """A run was made from a dirty tree, or the runs come from different commits."""


def quartiles(values: Sequence[float]) -> dict[str, float]:
    q25, q50, q75 = np.quantile(np.asarray(values, dtype=np.float64), [0.25, 0.5, 0.75])
    return {"median": float(q50), "q25": float(q25), "q75": float(q75), "iqr": float(q75 - q25)}


def commit_of(runs: dict[str, dict]) -> str:
    """The one clean `git describe` every run was made at."""
    described = {name: run["machine"]["versions"]["bench_source_git"] for name, run in runs.items()}
    dirty = [name for name, d in described.items() if d.endswith("-dirty")]
    if dirty:
        raise EvidenceProvenanceError(f"made from a dirty tree: {dirty} ({described})")
    if len(set(described.values())) != 1:
        raise EvidenceProvenanceError(f"runs from different commits: {described}")
    return next(iter(described.values()))


def per_round(records: list[dict], f: Callable[[dict], float]) -> dict[str, float]:
    return quartiles([f(r) for r in records])


def msweep_pairs(run: dict) -> dict[str, dict]:
    result = run["result"]
    out = {}
    for m, by_m in result["by_m"].items():
        recs = by_m["records"]
        for t in result["threads"]:
            h, d, e = f"handle@{t}", f"dynamic@{t}", f"each@{t}"

            def wall(a: str, b: str) -> dict[str, float]:
                return per_round(recs, lambda r: r["seconds"][a] / r["seconds"][b])

            def cpu(a: str, b: str) -> dict[str, float]:
                return per_round(recs, lambda r: r["cpu_seconds"][a] / r["cpu_seconds"][b])

            out[f"M={m}/t={t}"] = {
                "handle_speedup_over_dynamic_wall": wall(d, h),
                "handle_speedup_over_serial_wall": wall("serial", h),
                "handle_speedup_over_each1_wall": wall("each@1", h),
                "handle_speedup_over_each_wall": wall(e, h),
                "dynamic_cpu_over_handle_cpu": cpu(d, h),
                "handle_cpu_over_each_cpu": cpu(h, e),
                "handle_cpu_over_each1_cpu": cpu(h, "each@1"),
                "handle_cpu_over_serial_cpu": cpu(h, "serial"),
                "serial_cpu_over_each1_cpu": cpu("serial", "each@1"),
            }
    return out


def scaling_pairs(run: dict) -> dict[str, dict]:
    result = run["result"]
    recs = result["records"]
    out = {}
    for t in result["counts"]:
        h = f"handle@{t}"
        out[f"t={t}"] = {
            "handle_cpu_over_handle1_cpu": per_round(
                recs, lambda r, h=h: r["cpu_seconds"][h] / r["cpu_seconds"]["handle@1"]
            ),
            "handle_wall_s": per_round(recs, lambda r, h=h: r["seconds"][h]),
        }
    return out


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--scaling", type=Path, required=True, help="a `scaling` run (Coal)")
    p.add_argument("--msweep", type=Path, required=True, help="an `msweep` run (Coal)")
    p.add_argument("--msweep-bullet", type=Path, required=True, help="an `msweep` run (Bullet)")
    p.add_argument("--out", type=Path, default=OUT_DEFAULT)
    return p


def main() -> None:
    args = parser().parse_args()
    runs = {
        "scaling": json.loads(args.scaling.read_text()),
        "msweep": json.loads(args.msweep.read_text()),
        "msweep_bullet": json.loads(args.msweep_bullet.read_text()),
    }
    out: dict[str, object] = {"commit": commit_of(runs), **runs}
    out["paired_summary"] = {
        "scaling": scaling_pairs(runs["scaling"]),
        "msweep": msweep_pairs(runs["msweep"]),
        "msweep_bullet": msweep_pairs(runs["msweep_bullet"]),
    }
    args.out.write_text(json.dumps(out, indent=1) + "\n")
    print(f"{args.out}: commit {out['commit']}")


if __name__ == "__main__":
    main()
