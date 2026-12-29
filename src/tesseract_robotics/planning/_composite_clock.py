"""Reconstruct local and inherited clocks in nested command programs."""

from __future__ import annotations

from collections.abc import Callable, Iterator, Sequence
from dataclasses import dataclass
from math import isfinite, nextafter

from tesseract_robotics.command_language import CompositeInstruction, MoveInstructionPoly
from tesseract_robotics.planning._trajectory_time import Seconds

ZERO_S = Seconds(0.0)


class CompositeClockError(RuntimeError):
    """A planned waypoint cannot be placed on the enclosing program's timeline."""


@dataclass
class CompositeClock:
    offset_s: Seconds | None = None
    previous_s: Seconds = ZERO_S


def composite_moves(
    composite: CompositeInstruction, parent_clocks: tuple[CompositeClock, ...] = ()
) -> Iterator[tuple[MoveInstructionPoly, tuple[CompositeClock, ...]]]:
    """Yield moves in execution order with their enclosing clocks."""
    clocks = (*parent_clocks, CompositeClock(offset_s=None if parent_clocks else ZERO_S))
    for instruction in composite:
        if instruction.isCompositeInstruction():
            yield from composite_moves(instruction.asCompositeInstruction(), clocks)
        elif instruction.isMoveInstruction():
            yield instruction.asMoveInstruction(), clocks


def elapsed_times(
    times_s: Sequence[Seconds | None],
    move_clocks: list[tuple[CompositeClock, ...]],
    same_pose: Callable[[int], bool],
) -> list[Seconds]:
    """Return seconds since program start. An untimed state can still open a child clock."""
    elapsed_times_s: list[Seconds] = []
    for index, (time_s, clocks) in enumerate(zip(times_s, move_clocks, strict=True)):
        previous_elapsed_s = elapsed_times_s[-1] if elapsed_times_s else ZERO_S
        offset_s = ZERO_S
        # A child inherits its parent's clock unless it starts over at the boundary.
        for depth, scope in enumerate(clocks):
            if scope.offset_s is None:
                if time_s in (None, 0.0) and offset_s < previous_elapsed_s:
                    if time_s is not None and not same_pose(index):
                        raise CompositeClockError(
                            f"move {index} clock restart changes the boundary pose"
                        )
                    offset_s = previous_elapsed_s
                elif depth:
                    # Inheriting a clock includes its raw reading. Adding the
                    # offset first can round a real reversal to an equal time.
                    scope.previous_s = clocks[depth - 1].previous_s
                scope.offset_s = offset_s
            offset_s = scope.offset_s

        if time_s is None:
            elapsed_times_s.append(previous_elapsed_s)
            continue

        clock = clocks[-1]
        if time_s < clock.previous_s:
            raise CompositeClockError(
                f"move {index} time decreases from {clock.previous_s} s to {time_s} s"
            )
        elapsed_s = Seconds(offset_s + time_s)
        if not isfinite(elapsed_s):
            raise CompositeClockError(f"move {index} has nonfinite elapsed time {elapsed_s} s")
        if elapsed_s < previous_elapsed_s:
            previous = move_clocks[index - 1]
            child = previous[-1]
            # Adding a restarted child's duration can round one ULP above
            # the parent's boundary (0.1 + 0.2 versus 0.3 seconds).
            if child is clock and time_s == clock.previous_s:
                # An exact repeat retains the normalized parent boundary.
                elapsed_s = previous_elapsed_s
            elif (
                len(previous) > len(clocks)
                and previous[len(clocks) - 1] is clock
                and child.offset_s is not None
                and child.offset_s > offset_s
                and child.previous_s > 0.0
                and nextafter(elapsed_s, previous_elapsed_s) == previous_elapsed_s
                and same_pose(index)
            ):
                elapsed_s = previous_elapsed_s
            else:
                raise CompositeClockError(
                    f"move {index} elapsed time decreases from {previous_elapsed_s} s to {elapsed_s} s"
                )
        if elapsed_times_s and elapsed_s == previous_elapsed_s and not same_pose(index):
            raise CompositeClockError(
                f"move {index} changes pose without advancing elapsed time ({elapsed_s} s)"
            )
        elapsed_times_s.append(elapsed_s)
        for scope in reversed(clocks):
            if scope.offset_s != offset_s:
                break
            scope.previous_s = time_s
    return elapsed_times_s
