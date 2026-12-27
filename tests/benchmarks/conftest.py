"""Use pytest-benchmark's reporting hook to exclude invalid planning measurements."""

from typing import TypedDict

import pytest


class BenchmarkRow(TypedDict):
    extra_info: dict[str, object]


@pytest.hookimpl(tryfirst=True)
def pytest_benchmark_group_stats(benchmarks: list[BenchmarkRow]) -> None:
    """Filter the terminal table before the plugin groups it. JSON excludes failed tests."""
    benchmarks[:] = [
        row for row in benchmarks if row["extra_info"].get("plans_verified") is not False
    ]
