"""Bounds shared by joint coordinates and motion of the relative TCP."""

from __future__ import annotations

import math
from dataclasses import dataclass
from fractions import Fraction
from typing import Literal

import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.planning._trajectory_time import Seconds

type Vector = NDArray[np.float64]
# Relative round-off in differencing poses and evaluating rates at an exact cap.
_RATE_ROUNDOFF = 128 * math.ulp(1.0)


class InvalidTimingError(ValueError):
    """Missing or inconsistent timestamps, limits or TCP context."""


class UnsupportedTimingError(ValueError):
    """The requested guarantee cannot be obtained from these samples."""


class TimingViolation(ValueError):
    """A sample or necessary bound violates a rate or dwell constraint."""


@dataclass(frozen=True)
class _Sample:
    time_s: Seconds
    q: Vector
    v: Vector | None
    a: Vector | None


def _finite(value: float) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float, np.integer, np.floating)):
        return False
    try:
        # A nonzero extended-precision limit must not become zero in ramp arithmetic.
        number = float(value)
        return math.isfinite(number) and (number != 0 or value == 0)
    except OverflowError:
        # A Python integer can exceed the range of the native double.
        return False


def _check(where: str, value: float, limit: float | None, unit: str) -> None:
    if limit is None:
        return
    if not math.isfinite(value) or (
        float(value) > float(limit) and not math.isclose(value, limit, rel_tol=_RATE_ROUNDOFF)
    ):
        raise TimingViolation(f"{where} {value} {unit} exceeds {limit} {unit}")


def _check_signed_ramps(
    where: str,
    positions: tuple[float, float],
    times: tuple[Seconds, Seconds],
    initial_rate: float,
    final_rate: float,
    *,
    velocity: float | None,
    acceleration: float,
    unit: Literal["m", "rad"],
) -> None:
    """Bound both forward progress and the minimum travel needed to brake."""
    for sign in (1, -1):
        _check_ramps(
            where,
            (sign * positions[0], sign * positions[1]),
            times,
            sign * initial_rate,
            sign * final_rate,
            velocity=velocity,
            acceleration=acceleration,
            unit=unit,
        )


def _exact_ramp_mean(
    initial_rate: float,
    final_rate: float,
    dt: Fraction,
    acceleration: float,
    velocity: float | None,
) -> Fraction:
    """Recompute a cancelling signed bound from the supplied binary values."""
    first = Fraction(float(initial_rate))
    last = Fraction(float(final_rate))
    rise = Fraction(float(acceleration)) * dt
    peak = (first + last + rise) / 2
    if velocity is not None:
        peak = min(peak, Fraction(float(velocity)))
    return peak - ((peak - first) ** 2 + (peak - last) ** 2) / (2 * rise)


def _check_ramps(
    where: str,
    positions: tuple[float, float],
    times: tuple[Seconds, Seconds],
    initial_rate: float,
    final_rate: float,
    *,
    velocity: float | None,
    acceleration: float,
    unit: Literal["m", "rad"],
) -> None:
    """Bound travel by integrating the largest possible rate between known endpoints.

    Joint, single-axis angular and projected TCP motion retain signed progress.
    For feed or multi-axis rotation only a lower bound on travel is available.
    The rate cannot exceed either v0 + a*t or v1 + a*(dt - t), or the speed cap.
    """
    # NumPy scalars can otherwise round mixed arithmetic to float32.
    acceleration = float(acceleration)
    if velocity is not None:
        velocity = float(velocity)
    progress = positions[1] - positions[0]
    dt = times[1] - times[0]
    change = abs(final_rate - initial_rate) / dt
    _check(where + " rate-change bound", change, acceleration, unit + "/s²")
    if initial_rate == final_rate == 0:
        if progress <= 0:
            return
        # Two ramps alone cover peak² / acceleration. Any extra distance is cruise.
        peak = math.sqrt(progress) * math.sqrt(acceleration)
        if velocity is not None:
            peak = min(peak, velocity)
        minimum = progress / peak + peak / acceleration
        _check(where + " rest-to-rest minimum", minimum, dt, "s")
        return
    rise = acceleration * dt
    peak = initial_rate / 2 + final_rate / 2 + rise / 2
    if velocity is not None:
        peak = min(peak, velocity)
    if rise == 0 or not math.isfinite(rise) or not math.isfinite(peak):
        raise InvalidTimingError(f"{where} cannot represent the ramp over {dt} s")
    # Subtract the triangular deficits from a full interval at peak speed.
    up = peak - initial_rate
    down = peak - final_rate
    deficit = (up * (up / rise) + down * (down / rise)) / 2
    mean = progress / dt
    fastest = peak - deficit
    if not math.isfinite(mean) or not math.isfinite(fastest):
        raise InvalidTimingError(f"{where} cannot represent the mean rate over {dt} s")
    # Near the decision boundary, rounding any term of mean - peak + deficit
    # can change the verdict. Recover both differences from the input samples.
    if abs(mean - fastest) <= _RATE_ROUNDOFF * (abs(mean) + abs(peak) + deficit):
        duration = Fraction(times[1]) - Fraction(times[0])
        distance = Fraction(float(positions[1])) - Fraction(float(positions[0]))
        actual = distance / duration
        bound = _exact_ramp_mean(initial_rate, final_rate, duration, acceleration, velocity)
        # A cancelled mean can have less relative allowance than one rounding
        # step of the terms above. In that case compare the exact signed areas.
        allowance = Fraction(_RATE_ROUNDOFF) * max(abs(actual), abs(bound))
        if allowance < math.ulp(max(abs(peak), deficit)):
            allowance = Fraction(0)
        if actual > bound + allowance:
            raise TimingViolation(
                f"{where} mean rate bound {float(actual)} {unit}/s exceeds {float(bound)} {unit}/s"
            )
        return
    _check(where + " mean rate bound", mean, fastest, unit + "/s")
