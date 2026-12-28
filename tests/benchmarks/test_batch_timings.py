"""The batch report must compare the same work, independent of call order."""

import csv
from collections import Counter
from pathlib import Path

import pytest

from .batched.report import render
from .batched.results import paired_change, save
from .batched.timing import InvalidTimingError, measure, orders


def test_rotate_first_call_and_report_per_input_medians() -> None:
    order: list[str] = []

    def sample(name: str, duration: int) -> int:
        order.append(name)
        return duration

    units = 10
    repeats = 6
    timings = measure(
        units,
        lambda: sample("loop", 120),
        lambda: sample("batch", 30),
        lambda: sample("cpp", 27),
        repeats=repeats,
    )
    assert timings == (12.0, 3.0, 2.7)
    assert order[:3] == ["loop", "batch", "cpp"]  # Warm up each path once.
    assert Counter(order[3::3]) == {"loop": 2, "batch": 2, "cpp": 2}


def test_exclude_warmup_and_reject_a_missing_measurement() -> None:
    samples = iter([900, 20, 10, 30])
    assert measure(2, lambda: next(samples), repeats=3) == (10.0,)
    with pytest.raises(InvalidTimingError):
        measure(1, lambda: 0, repeats=2)


def test_keep_raw_calls_paired_even_when_run_order_changes() -> None:
    rows: list[tuple[int, ...]] = []
    measure(10, lambda: 300, lambda: 200, lambda: 111, lambda: 100, records=rows)
    assert rows == [(300, 200, 111, 100)] * 24
    assert len(set(orders(4))) == 24
    assert len(set(orders(3))) == 6
    assert len(set(orders(2))) == 2


def test_changes_use_the_paired_times_not_a_ratio_of_medians() -> None:
    # Median paired ratio = 2, ratio of the two medians = 1.
    assert paired_change([10, 20, 200], [5, 100, 20]) == pytest.approx((100, 10, 500))


def test_csv_distinguishes_public_and_prepared_calls(tmp_path: Path) -> None:
    path = tmp_path / "timings.csv"
    save(
        path,
        {
            ("million", "forward", 1_000_000): [(200, 190)],
            ("planning", "plan", 4): [(400, 200, 120, 100)],
        },
    )
    with path.open(newline="", encoding="utf-8") as file:
        forward, plan = csv.DictReader(file)
    assert forward["loop_ns"] == forward["prepared_ns"] == ""
    assert (forward["batch_ns"], forward["cpp_ns"]) == ("200", "190")
    assert (plan["loop_ns"], plan["batch_ns"], plan["prepared_ns"], plan["cpp_ns"]) == (
        "400",
        "200",
        "120",
        "100",
    )
    assert sorted(plan["order"].split()) == ["batch", "cpp", "loop", "prepared"]


def test_report_compares_the_prepared_executor_and_times_whole_calls(tmp_path: Path) -> None:
    csv_path = tmp_path / "timings.csv"
    save(
        csv_path,
        {
            ("million", "forward", 1_000_000): [(500_000_000, 490_000_000)],
            ("planning", "plan", 4): [(10_000_000, 5_000_000, 2_200_000, 2_000_000)],
        },
    )
    report = render(csv_path)
    assert "0.500 s" in report
    assert "5.00 ms" in report
    assert "2.00×" in report
    assert "+10.0%" in report
    assert "+150.0%" not in report
