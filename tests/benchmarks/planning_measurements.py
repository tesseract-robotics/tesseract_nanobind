"""Measure planning calls and validate each returned path before using it."""

from __future__ import annotations

from collections import deque
from collections.abc import Callable, Iterator, Sequence
from contextvars import ContextVar
from dataclasses import dataclass, field
from time import perf_counter_ns
from typing import Protocol

from ..planning_validity import PlannedPath, TrajectoryInvalidError

DEFAULT_ROUNDS = 5
NANOSECONDS_PER_SECOND = 1_000_000_000
_WALL_TIME_NS: ContextVar[int] = ContextVar("planning_wall_time_ns", default=0)


def solve_timer() -> float:
    """pytest-benchmark's clock in seconds through result collection, before validation."""
    return _WALL_TIME_NS.get() / NANOSECONDS_PER_SECOND


class PlanningBenchmarkError(AssertionError):
    """At least one planning measurement could not be validated."""


class _RoundFailedError(Exception):
    """Stop a dependent phase after recording the failed solve."""


class PlanningBenchmark(Protocol):
    group: str | None

    @property
    def name(self) -> str: ...

    @property
    def extra_info(self) -> dict[str, object]: ...

    @property
    def enabled(self) -> bool: ...

    def pedantic(
        self,
        target: Callable[[], None],
        *,
        teardown: Callable[[], None],
        rounds: int,
        warmup_rounds: int,
    ) -> object: ...


@dataclass
class SolveTotals:
    """Counts for one measurement series, independent of the reporting frontend.

    Attempts count scalar calls and batch slots with attributable results.
    """

    attempts: int = 0
    valid_plans: int = 0
    failures: int = 0
    timeouts: int = 0
    elapsed_ns: int = 0
    elapsed_wall_ns: int = 0
    errors: list[str] = field(default_factory=list)
    unchecked: set[str] = field(default_factory=set)
    batch_exceptions: int = 0
    batch_timeouts: int = 0
    unobserved_batch_slots: int = 0

    def measure(self, label: str, run: Callable[[PlanningRound], None]) -> None:
        """Check each solve and stop dependent phases after any failure."""
        round_ = PlanningRound(label, self)
        try:
            run(round_)
        except _RoundFailedError:
            return  # The failure is recorded. Independent rounds can still run.
        if not round_.solves:
            self.errors.append(f"{label}: no planning call was made")

    def summary(self) -> dict[str, object]:
        wall_s = self.elapsed_wall_ns / NANOSECONDS_PER_SECOND
        return {
            "attempts": self.attempts,
            "valid_plans": self.valid_plans,
            "failures": self.failures,
            "timeouts": self.timeouts,
            "requests": self.attempts + self.unobserved_batch_slots,
            "batch_exceptions": self.batch_exceptions,
            "batch_timeouts": self.batch_timeouts,
            "unobserved_batch_slots": self.unobserved_batch_slots,
            "elapsed_solve_s": self.elapsed_ns / NANOSECONDS_PER_SECOND,
            "elapsed_wall_s": wall_s,
            "valid_plans_per_second": self.valid_plans / wall_s if wall_s else None,
            "unchecked": sorted(self.unchecked),
            "plans_verified": not self.errors,
        }

    def require_valid(self) -> None:
        if self.errors:
            counts = ", ".join(f"{key}={value}" for key, value in self.summary().items())
            raise PlanningBenchmarkError("\n".join([*self.errors, counts]))


class PlanningRound:
    """Measure a caller interval and its planner calls, then validate the exact results."""

    def __init__(self, label: str, totals: SolveTotals) -> None:
        self.label = label
        self.totals = totals
        self.errors = totals.errors
        self.unchecked = totals.unchecked
        self.solves = 0

    def _measure_wall[Result](self, collect: Callable[[], Result]) -> Result:
        begin = perf_counter_ns()
        try:
            return collect()
        finally:
            elapsed = perf_counter_ns() - begin
            self.totals.elapsed_wall_ns += elapsed
            _WALL_TIME_NS.set(_WALL_TIME_NS.get() + elapsed)

    def _time[Result](self, solve: Callable[[], Result]) -> Result:
        self.solves += 1
        begin = perf_counter_ns()
        try:
            return solve()
        finally:
            self.totals.elapsed_ns += perf_counter_ns() - begin

    def _scalar[Result: PlannedPath](self, solve: Callable[[], Result], request: int) -> Result:
        self.totals.attempts += 1
        try:
            return self._time(solve)
        except Exception as error:
            if isinstance(error, TimeoutError):
                self.totals.timeouts += 1
            else:
                self.totals.failures += 1
            self.errors.append(
                f"{self.label}, solve {self.solves}, request {request}: {type(error).__name__}: {error}"
            )
            raise _RoundFailedError from None

    def _check[Result: PlannedPath](
        self, result: Result, check: Callable[[Result], None], request: int, *, solve_index: int
    ) -> None:
        label = f"{self.label}, solve {solve_index}, request {request}"
        if not result.successful:
            message = result.message.casefold()
            if "timeout" in message or "timed out" in message or "time limit exceeded" in message:
                self.totals.timeouts += 1
            else:
                self.totals.failures += 1
            self.errors.append(f"{label}: planning failed: {result.message}")
            return
        try:
            check(result)
        except TrajectoryInvalidError as error:
            self.totals.failures += 1
            self.errors.append(f"{label}: {error}")
        except Exception as error:
            self.totals.failures += 1
            self.errors.append(f"{label}: validation raised {type(error).__name__}: {error}")
        else:
            self.totals.valid_plans += 1

    def solve[Result: PlannedPath](
        self, solve: Callable[[], Result], check: Callable[[Result], None], *, request: int = 1
    ) -> Result:
        result = self._measure_wall(lambda: self._scalar(solve, request))
        error_count = len(self.errors)
        self._check(result, check, request, solve_index=self.solves)
        if len(self.errors) != error_count:
            raise _RoundFailedError
        return result

    def solve_series[Result: PlannedPath](
        self, calls: Sequence[tuple[Callable[[], Result], Callable[[Result], None]]]
    ) -> None:
        """Collect the complete scalar loop before checking independent requests."""

        def submit() -> Iterator[tuple[int, int, Result, Callable[[Result], None]]]:
            for request, (solve, check) in enumerate(calls, start=1):
                try:
                    result = self._scalar(solve, request)
                except _RoundFailedError:
                    continue  # Failure recorded. The next request is independent.
                yield self.solves, request, result, check

        error_count = len(self.errors)
        results = self._measure_wall(lambda: deque(submit()))
        while results:
            solve_index, request, result, check = results.popleft()
            self._check(result, check, request, solve_index=solve_index)
        if len(self.errors) != error_count:
            raise _RoundFailedError

    def solve_batch[Result: PlannedPath](
        self, solve: Callable[[], Sequence[Result]], checks: Sequence[Callable[[Result], None]]
    ) -> None:
        """Measure one blocking batch and validate every result against its own request."""
        if not checks:
            self.errors.append(f"{self.label}: batch has no requests")
            raise _RoundFailedError
        try:
            results = self._measure_wall(lambda: deque(self._time(solve)))
        except Exception as error:
            self.totals.batch_exceptions += 1
            self.totals.batch_timeouts += int(isinstance(error, TimeoutError))
            self.totals.unobserved_batch_slots += len(checks)
            self.errors.append(
                f"{self.label}, solve {self.solves}: batch raised {type(error).__name__}: {error}"
            )
            raise _RoundFailedError from None
        if len(results) != len(checks):
            self.totals.unobserved_batch_slots += len(checks)
            self.errors.append(
                f"{self.label}, solve {self.solves}: cannot match {len(results)} batch results "
                f"to {len(checks)} requests"
            )
            raise _RoundFailedError
        self.totals.attempts += len(checks)
        error_count = len(self.errors)
        for index, check in enumerate(checks, start=1):
            self._check(results.popleft(), check, index, solve_index=self.solves)
        if len(self.errors) != error_count:
            raise _RoundFailedError


def benchmark_plans(
    benchmark: PlanningBenchmark,
    run: Callable[[PlanningRound], None],
    *,
    rounds: int = DEFAULT_ROUNDS,
    warmup_rounds: int = 1,
) -> None:
    """Use one invocation per round. Pedantic rounds have no calibration runs."""
    totals = SolveTotals()
    benchmark.extra_info["plans_verified"] = False
    index = 0

    def target() -> None:
        nonlocal index
        index += 1
        measured = benchmark.enabled and warmup_rounds < index <= warmup_rounds + rounds
        if not benchmark.enabled:
            label = "untimed check"
        elif index <= warmup_rounds:
            label = f"warm-up {index}"
        elif measured:
            label = f"round {index - warmup_rounds}"
        else:
            label = "profiling"
        # Warm-up, profiler and disabled runs must still fail loudly. Only their
        # diagnostics belong to the measurement, never their durations or counts.
        counts = (
            totals if measured else SolveTotals(errors=totals.errors, unchecked=totals.unchecked)
        )
        counts.measure(f"{benchmark.name}, {label}", run)

    def finish() -> None:
        benchmark.extra_info.update(totals.summary())
        totals.require_valid()

    def teardown() -> None:
        if index >= warmup_rounds + rounds:
            finish()

    token = _WALL_TIME_NS.set(0)
    try:
        benchmark.pedantic(target, teardown=teardown, rounds=rounds, warmup_rounds=warmup_rounds)
        if not benchmark.enabled:  # pytest-benchmark omits teardown when disabled.
            finish()
    finally:
        _WALL_TIME_NS.reset(token)
