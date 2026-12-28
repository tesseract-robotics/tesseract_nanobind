"""Capture the scene and requested goals at each scalar planning call in a benchmark."""

from collections.abc import Generator, Sequence
from contextlib import contextmanager
from math import isfinite
from unittest.mock import patch

from tesseract_robotics.command_language import (
    CompositeInstruction,
    JointWaypointPoly,
    MoveInstructionPoly,
    ProfileDictionary,
    StateWaypointPoly,
    WaypointPoly,
)
from tesseract_robotics.common import ManipulatorInfo
from tesseract_robotics.planning import MotionProgram, Robot, TaskComposer
from tesseract_robotics.planning.composer import PlanningResult

from ..planning_validity import (
    CARTESIAN_ORIENTATION_TOL_RAD,
    CARTESIAN_POSITION_TOL_M,
    JOINT_GOAL_TOL_RAD,
    CartesianGoal,
    JointGoal,
    TrajectoryInvalidError,
    _check_goal,
    assert_trajectory_valid,
)
from .planning_measurements import PlanningRound


def _named_state(waypoint: WaypointPoly) -> dict[str, float] | None:
    state: StateWaypointPoly | JointWaypointPoly
    if waypoint.isStateWaypoint():
        state = waypoint.asStateWaypoint()
    elif waypoint.isJointWaypoint() and waypoint.asJointWaypoint().isConstrained():
        state = waypoint.asJointWaypoint()
    else:
        return None
    return dict(
        zip(
            (joint.name() for joint in state.getJointIds()),
            map(float, state.getPosition()),
            strict=True,
        )
    )


def _request_goal(
    scene: Robot, info: ManipulatorInfo, move: MoveInstructionPoly, names: list[str]
) -> JointGoal | CartesianGoal | None:
    waypoint = move.getWaypoint()
    joints = _named_state(waypoint)
    if joints is not None:
        if joints.keys() != set(names) or not all(map(isfinite, joints.values())):
            return None
        return JointGoal.build([joints[name] for name in names])
    if waypoint.isCartesianWaypoint():
        frames = info.getCombined(move.getManipulatorInfo())
        if frames.working_frame not in scene.env.getJointGroup(info.manipulator).getActiveLinkIds():
            return CartesianGoal(
                scene.env.getLinkTransform(frames.working_frame)
                * waypoint.asCartesianWaypoint().getTransform(),
                frames.tcp_frame.name(),
                scene.env.findTCPOffset(frames),
            )
    return None


def _check_intermediate_goals(
    robot: Robot,
    result: PlanningResult,
    goals: Sequence[JointGoal | CartesianGoal | None],
    *,
    group: str,
) -> None:
    """Match requested interior moves to successive states of an already checked path."""
    states = iter(result.trajectory[1:-1])
    for move, goal in enumerate(goals, start=2):
        if goal is None:
            raise TrajectoryInvalidError(f"uncheckable intermediate goal at move {move}")
        for state in states:
            try:
                _check_goal(robot, group, state.positions, goal)
            except TrajectoryInvalidError:
                continue
            break
        else:
            raise TrajectoryInvalidError(
                f"trajectory misses intermediate goal at move {move} in request order "
                f"(joint tolerance {JOINT_GOAL_TOL_RAD:g} rad, TCP tolerances "
                f"{CARTESIAN_POSITION_TOL_M:g} m and {CARTESIAN_ORIENTATION_TOL_RAD:g} rad)"
            )


@contextmanager
def check_plans(
    composer: TaskComposer, round_: PlanningRound, *, pick_contact: bool = False
) -> Generator[None, None, None]:
    """Route each example phase through the same measure-and-check path as a scalar solve."""
    plan = composer.plan

    def checked_plan(
        robot: Robot,
        program: MotionProgram | CompositeInstruction,
        pipeline: str = "TrajOptPipeline",
        profiles: ProfileDictionary | None = None,
        auto_seed: bool = True,
    ) -> PlanningResult:
        scene = Robot.build(robot.env.clone())
        request = (
            program.to_composite_instruction(scene.get_joint_names(program.group_name))
            if isinstance(program, MotionProgram)
            else program
        )
        info = request.getManipulatorInfo()
        group = info.manipulator
        names = scene.get_joint_names(group)
        moves = [inst.asMoveInstruction() for inst in request.flatten() if inst.isMoveInstruction()]
        if not moves:
            raise TrajectoryInvalidError("benchmark request has no move instructions")
        start = _named_state(moves[0].getWaypoint())
        goal = _request_goal(scene, info, moves[-1], names)
        intermediate = [_request_goal(scene, info, move, names) for move in moves[1:-1]]
        solve_number = round_.solves + 1
        check_collision = not (pick_contact and solve_number == 1)
        if start is None:
            round_.unchecked.add(f"solve {solve_number}: no independent named joint start")
        if goal is None:
            round_.unchecked.add(f"solve {solve_number}: no checkable endpoint goal")
        for index, target in enumerate(intermediate, start=2):
            if target is None:
                round_.unchecked.add(f"solve {solve_number}: uncheckable goal at move {index}")
        if not check_collision:
            round_.unchecked.add(
                f"solve {solve_number}: collision check omitted for intended pick contact"
            )

        def check(result: PlanningResult) -> None:
            if start is None:
                raise TrajectoryInvalidError("no independent named joint start")
            if goal is None:
                raise TrajectoryInvalidError("no checkable endpoint goal")
            assert_trajectory_valid(
                scene, result, goal, group=group, check_collision=check_collision, start=start
            )
            if intermediate:
                _check_intermediate_goals(scene, result, intermediate, group=group)

        return round_.solve(lambda: plan(robot, program, pipeline, profiles, auto_seed), check)

    with patch.object(composer, "plan", checked_plan):
        yield
