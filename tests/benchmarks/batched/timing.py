"""Interleave full API calls. Only divide by input count after measuring the batch."""

from collections.abc import Callable
from itertools import permutations
from random import Random
from statistics import median
from time import perf_counter_ns

import numpy as np
from numpy.typing import NDArray

type Matrix = NDArray[np.float64]
type PoseStack = np.ndarray[tuple[int, int, int], np.dtype[np.float64]]
type PointsMetres = np.ndarray[tuple[int, int], np.dtype[np.float64]]
type Sample = Callable[[], int]
# A full set of execution orders for up to four paths, including both prepared executors.
ROUNDS = 24
ORDER_SEED = 2026
type Calls = tuple[Sample, ...]
type Case = tuple[str, Calls]
type Observations = list[tuple[int, ...]]


class InvalidTimingError(RuntimeError):
    """The measured work or elapsed clock interval was empty."""


def wall_time(call: Callable[[], object]) -> Sample:
    """Finish the clock before releasing the returned objects, as a caller retaining them does."""

    def sample() -> int:
        start = perf_counter_ns()
        result = call()
        elapsed = perf_counter_ns() - start
        del result
        return elapsed

    return sample


def orders(width: int) -> tuple[tuple[int, ...], ...]:
    """Balance each position and both directions of every adjacent pair."""
    schedule = list(permutations(range(width)))
    Random(ORDER_SEED).shuffle(schedule)
    return tuple(schedule)


def measure(
    count: int, *samples: Sample, repeats: int = ROUNDS, records: Observations | None = None
) -> tuple[float, ...]:
    """Median wall nanoseconds per input, in the order the sample functions were given."""
    if count <= 0 or not samples or repeats <= 0:
        raise InvalidTimingError("Expected inputs, timed calls and at least one round")
    schedule = orders(len(samples))
    times: Observations = []
    for sample in samples:
        sample()
    for round_index in range(repeats):
        row = [0] * len(samples)
        for index in schedule[round_index % len(schedule)]:
            elapsed_ns = samples[index]()
            if elapsed_ns <= 0:
                raise InvalidTimingError(
                    f"Non-positive interval for call {index} in round {round_index}"
                )
            row[index] = elapsed_ns
        times.append(tuple(row))
    if records is not None:
        records.extend(times)
    return tuple(median(values) / count for values in zip(*times, strict=True))


def dense(
    loop: Callable[[], object],
    batch: Callable[[], Matrix],
    native: Callable[[], tuple[int, Matrix]],
) -> Calls:
    """Check all output rows before comparing the two Python paths and native loop."""
    expected = batch()
    np.testing.assert_array_equal(expected, loop())
    _, matrices = native()
    np.testing.assert_array_equal(matrices.reshape(expected.shape), expected)
    return wall_time(loop), wall_time(batch), lambda: native()[0]
