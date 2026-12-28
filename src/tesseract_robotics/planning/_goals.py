"""Match the original request to planned states before evaluating hard targets."""

from __future__ import annotations

from collections.abc import Iterator
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.command_language import (
    CompositeInstruction,
    CompositeInstructionOrder,
    MoveInstructionPoly,
    ProfileDictionary,
    WaypointPoly,
    moveFilter,
)
from tesseract_robotics.common import Isometry3d, ManipulatorInfo
from tesseract_robotics.planning._goal_constraints import check_waypoint
from tesseract_robotics.planning._goal_request import PlanningScene
from tesseract_robotics.planning._joint_vectors import joint_order, joint_vector
from tesseract_robotics.planning.errors import GoalConfigurationError, GoalValidationError
from tesseract_robotics.planning.program import MotionProgram

if TYPE_CHECKING:
    from tesseract_robotics.planning.composer import PlanningResult
    from tesseract_robotics.planning.core import Robot


def _same_frames(a: ManipulatorInfo, b: ManipulatorInfo) -> bool:
    if a != b:
        return False
    left, right = a.tcp_offset, b.tcp_offset
    if isinstance(left, Isometry3d) and isinstance(right, Isometry3d):
        return np.array_equal(left.matrix, right.matrix)
    return left == right


def _same_target(a: WaypointPoly, b: WaypointPoly) -> bool:
    # Native equality is approximate. A smaller change can still move a requested
    # tolerance boundary past the reached value. Compare the actual inputs as well.
    if a != b:
        return False
    if a.isStateWaypoint():
        return np.array_equal(a.asStateWaypoint().getPosition(), b.asStateWaypoint().getPosition())
    if a.isCartesianWaypoint():
        left, right = a.asCartesianWaypoint(), b.asCartesianWaypoint()
        return (
            np.array_equal(left.getTransform().matrix, right.getTransform().matrix)
            and np.array_equal(left.getLowerTolerance(), right.getLowerTolerance())
            and np.array_equal(left.getUpperTolerance(), right.getUpperTolerance())
        )
    if a.isJointWaypoint():
        first, second = a.asJointWaypoint(), b.asJointWaypoint()
        return (
            np.array_equal(first.getPosition(), second.getPosition())
            and np.array_equal(first.getLowerTolerance(), second.getLowerTolerance())
            and np.array_equal(first.getUpperTolerance(), second.getUpperTolerance())
        )
    raise GoalConfigurationError("Unknown waypoint type")


def _matches(
    program: MotionProgram | CompositeInstruction, original: CompositeInstruction, names: list[str]
) -> bool:
    if program is original:
        return True
    if isinstance(program, CompositeInstruction):
        if program != original:
            return False
        current = program
    else:
        current = program.to_composite_instruction(names)
    # A builder generates fresh UUIDs. Compare its contents only. All occurrence
    # matching below uses the original conversion saved before seeding.
    if (
        not _same_frames(current.getManipulatorInfo(), original.getManipulatorInfo())
        or current.getProfile() != original.getProfile()
        or current.getProfileOverrides() != original.getProfileOverrides()
        or len(current) != len(original)
    ):
        return False
    for old, new in zip(original.flatten(moveFilter), current.flatten(moveFilter), strict=True):
        a, b = old.asMoveInstruction(), new.asMoveInstruction()
        if (
            not _same_target(a.getWaypoint(), b.getWaypoint())
            or a.getMoveType() != b.getMoveType()
            or a.getProfile() != b.getProfile()
            or a.getProfileOverrides() != b.getProfileOverrides()
            or not _same_frames(a.getManipulatorInfo(), b.getManipulatorInfo())
        ):
            return False
    return True


def _moves(
    program: CompositeInstruction, inherited: ManipulatorInfo
) -> Iterator[tuple[MoveInstructionPoly, ManipulatorInfo]]:
    """Resolve each leaf in its own enclosing frames, before matching UUIDs."""
    if program.getOrder() != CompositeInstructionOrder.ORDERED:
        raise GoalConfigurationError("Goal correspondence requires an ordered program")
    info = inherited.getCombined(program.getManipulatorInfo())
    for item in program:
        if item.isCompositeInstruction():
            yield from _moves(item.asCompositeInstruction(), info)
        elif item.isMoveInstruction():
            move = item.asMoveInstruction()
            yield move, info.getCombined(move.getManipulatorInfo())


def capture_tools(program: CompositeInstruction, scene: PlanningScene) -> None:
    """Resolve the requested tool before the executor can call a mutable calibration provider."""
    for move, info in _moves(program, ManipulatorInfo()):
        if move.getWaypoint().isCartesianWaypoint():
            scene.tool_offset(info)


def _states(
    raw: CompositeInstruction, result: PlanningResult, names: list[str]
) -> dict[str, tuple[int, NDArray[np.float64], ManipulatorInfo]]:
    moves = list(_moves(raw, ManipulatorInfo()))
    if len(moves) != len(result):
        raise GoalValidationError(f"Expected {len(moves)} states, got {len(result)}")
    states = {}
    for i, ((move, info), point) in enumerate(zip(moves, result, strict=True)):
        waypoint = move.getWaypoint()
        if not waypoint.isStateWaypoint():
            raise GoalValidationError(f"No planned state at sample {i}")
        state = waypoint.asStateWaypoint()
        try:
            _, columns = joint_order(state.getJointIds(), names)
            planned = joint_vector(state.getPosition(), "planned", names, columns)
            _, columns = joint_order(point.joint_names, names)
            q = joint_vector(point.positions, "trajectory", names, columns)
        except (KeyError, TypeError, ValueError) as error:
            raise GoalValidationError(f"Invalid sample {i}: {error}") from error
        if not np.array_equal(q, planned):
            raise GoalValidationError(f"Trajectory differs from planned state at sample {i}")
        uuid = move.getUUID()
        if uuid in states:
            raise GoalValidationError(f"Duplicate planned move at sample {i}")
        states[uuid] = i, q, info
    return states


def check_goals(
    robot: Robot,
    program: MotionProgram | CompositeInstruction,
    result: PlanningResult,
    profiles: ProfileDictionary | None,
) -> None:
    if not result.successful or not result.trajectory or result.raw_results is None:
        raise GoalValidationError(f"Failed or empty plan: {result.message}")
    request = result._goals
    if request is None:
        raise GoalConfigurationError("No unambiguous planning request recorded for this result")
    scene = request.scene.for_check(robot.env)
    original = request.original
    root = original.getManipulatorInfo()
    try:
        names = robot.get_joint_names(root.manipulator)
        matches = _matches(program, original, names)
    except (KeyError, TypeError, ValueError, RuntimeError) as error:
        raise GoalConfigurationError(f"Cannot match program: {error}") from error

    if not matches:
        raise GoalConfigurationError("Program differs from the planned request")

    states = _states(result.raw_results, result, names)
    previous = -1
    seen: set[str] = set()
    for number, (move, info) in enumerate(_moves(original, ManipulatorInfo()), 1):
        direct = root.getCombined(move.getManipulatorInfo())
        if not _same_frames(info, direct) or info.manipulator != root.manipulator:
            raise GoalConfigurationError(f"move {number}: Conflicting nested manipulator or frames")
        uuid = move.getUUID()
        if uuid in seen:
            raise GoalConfigurationError(f"move {number} repeats a request UUID")
        seen.add(uuid)
        if uuid not in states or states[uuid][0] <= previous:
            raise GoalValidationError(f"move {number} is missing or out of order")
        previous, q, returned = states[uuid]
        if number == 1 and previous != 0:
            raise GoalValidationError("Trajectory starts before move 1")
        try:
            profile = request.profile(move.getProfile(request.namespace), profiles)
            check_waypoint(scene, info, returned, move.getWaypoint(), profile, names, q)
        except GoalValidationError as error:
            raise GoalValidationError(f"move {number} {error}") from error
        except (KeyError, TypeError, ValueError, RuntimeError) as error:
            raise GoalConfigurationError(f"move {number}: {error}") from error
    if previous != len(result) - 1:
        raise GoalValidationError(
            f"Trajectory continues past the last requested move ({len(seen)})"
        )
