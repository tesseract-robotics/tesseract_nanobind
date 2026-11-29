"""scripts/ompl_threshold_repeats.py: per-seed repeats of the clearance example's threshold case (#362).

The summary runs on canned rows and plans nothing.
"""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts"))

import ompl_threshold_repeats as repeats  # noqa: E402

pytestmark = pytest.mark.ompl


def _row(seed, rep, reason, cost, digest, load="10.0 / 5.0 / 1.0", mode="alone2"):
    return repeats.RepeatRow(
        mode=mode,
        seed=seed,
        rep=rep,
        reason=[reason],
        deadline_reached=[reason == "TIME_LIMIT"],
        ompl_s=10.1 if reason == "TIME_LIMIT" else 0.1,
        cost=cost,
        digest=digest,
        load_start=load,
        load_end=load,
        child_wall_s=12.0,
    )


def test_summary_counts_misses_and_distinct_paths():
    rows = [
        _row(5, 1, "OBJECTIVE_SATISFIED", 3.4794, "a", load="17.0 / 5.0 / 1.0"),
        _row(5, 2, "TIME_LIMIT", 3.5347, "b", load="87.0 / 5.0 / 1.0"),
        _row(5, 3, "OBJECTIVE_SATISFIED", 3.4794, "a"),
        _row(9, 1, "OBJECTIVE_SATISFIED", 3.2821, "c", mode="alone1"),
    ]
    table = repeats.summarize(rows).splitlines()
    assert table[2] == "| alone2 | 5 | 3 | 1 | 2 | 3.4794 to 3.5347 | 10.10 | 10.0 to 87.0 |"
    assert table[3] == "| alone1 | 9 | 1 | 0 | 1 | 3.2821 to 3.2821 | 0.10 | 10.0 to 10.0 |"


def test_rows_round_trip_through_their_file(tmp_path):
    import json
    from dataclasses import asdict

    rows = [_row(1, 1, "OBJECTIVE_SATISFIED", 3.2384, "d")]
    path = tmp_path / "alone2.jsonl"
    path.write_text("".join(json.dumps(asdict(row)) + "\n" for row in rows))
    assert repeats.load_rows(path) == rows


def test_an_unknown_mode_is_refused(tmp_path):
    with pytest.raises(repeats.UnknownModeError):
        repeats.repeat("alone3", [1], 1, tmp_path / "x.jsonl")


@pytest.mark.parametrize(("text", "seeds"), [("1-3", [1, 2, 3]), ("2,5", [2, 5])])
def test_seed_lists(text, seeds):
    assert repeats._seeds(text) == seeds
