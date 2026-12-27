"""Capture the scene and endpoints at each scalar planning call in a benchmark."""

from collections.abc import Iterator
from contextlib import contextmanager
from unittest.mock import patch

from tesseract_robotics.command_language import (
    CompositeInstruction,
    JointWaypointPoly,
    ProfileDictionary,
    StateWaypointPoly,
    WaypointPoly,
)
from tesseract_robotics.planning import MotionProgram, Robot, TaskComposer
from tesseract_robotics.planning.composer import PlanningResult

from ..planning_validity import (
    CartesianGoal,
    JointGoal,
    TrajectoryInvalidError,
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


@contextmanager
def check_plans(
    composer: TaskComposer, round_: PlanningRound, *, pick_contact: bool = False
) -> Iterator[None]:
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
        last = moves[-1].getWaypoint()
        joint_goal = _named_state(last)
        goal: JointGoal | CartesianGoal | None = None
        if joint_goal is not None:
            goal = JointGoal.build([joint_goal[name] for name in names])
        elif last.isCartesianWaypoint():
            info = info.getCombined(moves[-1].getManipulatorInfo())
            if info.working_frame not in scene.env.getJointGroup(group).getActiveLinkIds():
                goal = CartesianGoal(
                    scene.env.getLinkTransform(info.working_frame)
                    * last.asCartesianWaypoint().getTransform(),
                    info.tcp_frame.name(),
                    scene.env.findTCPOffset(info),
                )
        solve_number = round_.solves + 1
        check_collision = not (pick_contact and solve_number == 1)
        if start is None:
            round_.unchecked.add(f"solve {solve_number}: no independent named joint start")
        if goal is None:
            round_.unchecked.add(f"solve {solve_number}: no checkable endpoint goal")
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

        return round_.solve(lambda: plan(robot, program, pipeline, profiles, auto_seed), check)

    with patch.object(composer, "plan", checked_plan):
        yield
