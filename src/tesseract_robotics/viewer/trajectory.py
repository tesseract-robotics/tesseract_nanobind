"""Joint-space trajectory the viewer animates."""

from __future__ import annotations

from collections.abc import Iterator, Sequence
from dataclasses import dataclass
from math import isfinite

import numpy as np
from numpy.typing import ArrayLike, NDArray

from tesseract_robotics.command_language import (
    CompositeInstruction,
    JointWaypointPoly,
    MoveInstructionPoly,
    MoveInstructionType,
    StateWaypointPoly,
)
from tesseract_robotics.planning._joint_vectors import joint_order, joint_vector
from tesseract_robotics.planning.errors import (
    DuplicateJointError,
    JointCountMismatchError,
    JointNamesRequiredError,
    JointNamesTypeError,
    JointNotFoundError,
    NonFiniteJointValueError,
)

from .errors import (
    EmptyTrajectoryError,
    TrajectoryShapeError,
    UnplannedWaypointError,
    UntimedTrajectoryError,
)


def _composite_moves(
    composite: CompositeInstruction, *, starts_child: bool = False
) -> Iterator[tuple[MoveInstructionPoly, bool]]:
    """Yield moves in execution order with the start of each child marked."""
    for instruction in composite:
        if instruction.isCompositeInstruction():
            for entry in _composite_moves(instruction.asCompositeInstruction(), starts_child=True):
                yield entry
                starts_child = False
        elif instruction.isMoveInstruction():
            yield instruction.asMoveInstruction(), starts_child
            starts_child = False


def _elapsed_times(
    times_s: list[float], child_starts: list[bool], rows: list[NDArray[np.float64]]
) -> list[float]:
    elapsed_times_s: list[float] = []
    offset_s = previous_s = 0.0
    for index, (time_s, starts_child) in enumerate(zip(times_s, child_starts, strict=True)):
        if time_s < previous_s:
            if not starts_child or time_s != 0.0:
                raise TrajectoryShapeError(
                    f"move {index} time decreases from {previous_s} s to {time_s} s "
                    "outside a child clock restart at zero"
                )
            if not np.array_equal(rows[index - 1], rows[index]):
                raise TrajectoryShapeError(f"move {index} clock restart changes the boundary pose")
            # As in toJointTrajectory, start the next segment at the elapsed boundary.
            offset_s = elapsed_times_s[-1]
        elapsed_s = offset_s + time_s
        if not isfinite(elapsed_s):
            raise TrajectoryShapeError(f"move {index} has nonfinite elapsed time {elapsed_s} s")
        elapsed_times_s.append(elapsed_s)
        previous_s = time_s
    return elapsed_times_s


@dataclass(frozen=True)
class Trajectory:
    """Joint positions over time.

    Attributes:
        joint_names: Joint name per column of `positions`.
        positions: `(N, J)` joint values, one row per waypoint.
        times_s: `(N,)` non-decreasing waypoint times [s].
        move_types: Per waypoint, the motion arriving at it; the first arrives from nowhere.
    """

    joint_names: tuple[str, ...]
    positions: NDArray[np.float64]
    times_s: NDArray[np.float64]
    move_types: tuple[MoveInstructionType, ...]

    @classmethod
    def build(
        cls,
        joint_names: Sequence[str],
        positions: ArrayLike,
        times_s: ArrayLike,
        move_types: Sequence[MoveInstructionType] | None = None,
    ) -> Trajectory:
        """Validate and build a trajectory.

        Args:
            joint_names: Joint name per column.
            positions: `(N, J)` joint values.
            times_s: `(N,)` waypoint times [s].
            move_types: `(N,)` motion arriving at each waypoint. Default: joint
                interpolation, which is all joint values alone can say.

        Returns:
            The trajectory.

        Raises:
            EmptyTrajectoryError: no waypoints.
            TrajectoryShapeError: shapes disagree, or times decrease.
        """
        q = np.asarray(positions, dtype=np.float64)
        t = np.asarray(times_s, dtype=np.float64)
        if q.size == 0 or t.size == 0:
            raise EmptyTrajectoryError("trajectory has no waypoints")
        if q.ndim != 2 or q.shape[1] != len(joint_names) or t.shape != (q.shape[0],):
            raise TrajectoryShapeError(
                f"positions {q.shape}, times {t.shape} and {len(joint_names)} joint names disagree"
            )
        if np.any(np.diff(t) < 0.0):
            raise TrajectoryShapeError("waypoint times decrease")
        moves = (MoveInstructionType.FREESPACE,) * len(q) if move_types is None else move_types
        if len(moves) != len(q):
            raise TrajectoryShapeError(f"{len(moves)} move types for {len(q)} waypoints")
        return cls(tuple(joint_names), q, t, tuple(moves))

    @classmethod
    def from_rows(cls, joint_names: Sequence[str], rows: ArrayLike) -> Trajectory:
        """Build from rows of `[q_1, ..., q_J, t]`.

        Args:
            joint_names: Joint name per joint column.
            rows: `(N, J + 1)` joint values with the time [s] as last column.

        Returns:
            The trajectory.

        Raises:
            EmptyTrajectoryError: no rows.
            TrajectoryShapeError: `rows` is not 2-D, or its shape disagrees with `joint_names`.
        """
        a = np.asarray(rows, dtype=np.float64)
        if a.size == 0:
            raise EmptyTrajectoryError("trajectory has no waypoints")
        if a.ndim != 2:
            raise TrajectoryShapeError(f"rows must be 2-D (N, J + 1), got shape {a.shape}")
        return cls.build(joint_names, a[:, :-1], a[:, -1])

    @classmethod
    def from_composite(
        cls, composite: CompositeInstruction, *, untimed_step_s: float | None = None
    ) -> Trajectory:
        """Build from a planned program, descending into child composites.

        State waypoints use elapsed seconds. A child can restart its clock at zero
        when its first move repeats the preceding joint pose. Both boundary moves
        are kept. A program of joint waypoints or position-only states at zero has
        no clock of its own. With an explicit step, waypoint `i` is placed at
        `i * untimed_step_s`. Columns follow the first waypoint's joint order.

        Args:
            composite: Planner output, e.g. `PlanningResult.raw_results`.
            untimed_step_s: Time between waypoints [s] for a program without times;
                `None` raises on such a program instead of inventing a clock.

        Returns:
            The trajectory.

        Raises:
            EmptyTrajectoryError: no move instruction.
            UnplannedWaypointError: a move has a Cartesian waypoint.
            UntimedTrajectoryError: the program has no times and `untimed_step_s` is `None`.
            TrajectoryShapeError: invalid joint state, time, clock restart or untimed step.
        """
        if untimed_step_s is not None and (not isfinite(untimed_step_s) or untimed_step_s <= 0.0):
            raise TrajectoryShapeError(
                f"untimed_step_s must be finite and positive, got {untimed_step_s}"
            )
        joint_names: list[str] | None = None
        rows: list[NDArray[np.float64]] = []
        times_s: list[float] = []
        child_starts: list[bool] = []
        move_types: list[MoveInstructionType] = []
        has_timing = False
        first_joint_move: int | None = None
        for index, (move, starts_child) in enumerate(_composite_moves(composite)):
            wp = move.getWaypoint()
            waypoint: StateWaypointPoly | JointWaypointPoly
            if wp.isStateWaypoint():
                state = wp.asStateWaypoint()
                waypoint = state
                time_s = state.getTime()
                if not isfinite(time_s) or time_s < 0.0:
                    raise TrajectoryShapeError(f"move {index} has invalid time {time_s} s")
                times_s.append(time_s)
                child_starts.append(starts_child)
                # Like planning, distinguish default zero from a state carrying timing data.
                has_timing = (
                    has_timing
                    or time_s != 0.0
                    or state.getVelocity().size != 0
                    or state.getAcceleration().size != 0
                )
            elif wp.isJointWaypoint():
                waypoint = wp.asJointWaypoint()
                if first_joint_move is None:
                    first_joint_move = index
            else:
                raise UnplannedWaypointError(
                    f"move {index} has a Cartesian waypoint; plan it first"
                )
            try:
                names, columns = joint_order(waypoint.getJointIds(), joint_names)
                row = joint_vector(waypoint.getPosition(), "positions", names, columns)
            except (
                DuplicateJointError,
                JointCountMismatchError,
                JointNamesRequiredError,
                JointNamesTypeError,
                JointNotFoundError,
                NonFiniteJointValueError,
            ) as error:
                raise TrajectoryShapeError(
                    f"move {index} has invalid joint state (expected joints {joint_names}): {error}"
                ) from error
            joint_names = names
            rows.append(row)
            move_types.append(move.getMoveType())
        if joint_names is None:
            raise EmptyTrajectoryError("no state or joint waypoint in the program")
        if has_timing:
            if first_joint_move is not None:
                raise TrajectoryShapeError(
                    "the program mixes timed state and untimed joint waypoints "
                    f"at move {first_joint_move}"
                )
            elapsed_times_s = _elapsed_times(times_s, child_starts, rows)
            return cls.build(joint_names, np.stack(rows), elapsed_times_s, move_types)
        if untimed_step_s is None:
            raise UntimedTrajectoryError(
                "the program carries no waypoint times (not time-parameterized); "
                "time-parameterize it, or pass untimed_step_s to place waypoint i at i * step"
            )
        steps = [index * untimed_step_s for index in range(len(rows))]
        if not isfinite(steps[-1]):
            raise TrajectoryShapeError(
                f"untimed_step_s gives nonfinite time at move {len(rows) - 1}"
            )
        return cls.build(joint_names, np.stack(rows), steps, move_types)

    @property
    def duration_s(self) -> float:
        """Time of the last waypoint [s]."""
        return float(self.times_s[-1])

    def sample(self, t_s: float) -> NDArray[np.float64]:
        """Joint values at `t_s`, linearly interpolated and clamped to the trajectory.

        Args:
            t_s: Time [s].

        Returns:
            `(J,)` joint values.
        """
        return np.array([np.interp(t_s, self.times_s, column) for column in self.positions.T])
