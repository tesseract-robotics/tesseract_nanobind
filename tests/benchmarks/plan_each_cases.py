"""A fixed IRB 2400 scene for independent requests, shared by tests and benchmarks."""

from collections.abc import Callable, Sequence
from functools import partial
from typing import Final, NewType

import numpy as np

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import (
    JointTarget,
    MotionProgram,
    PlanningResult,
    Robot,
    StateTarget,
    TaskComposer,
    box,
    create_obstacle,
)
from tesseract_robotics.planning.profiles import create_ompl_default_profiles
from tesseract_robotics.planning.profiles.pipelines import default_profiles_for

from ..planning_validity import JOINT_GOAL_TOL_RAD, JointGoal, assert_trajectory_valid
from .planning_measurements import PlanningBenchmark, PlanningRound, benchmark_plans

BaseAngleRad = NewType("BaseAngleRad", float)
type Request = tuple[JointGoal, JointGoal]

# One RRTConnect per request. Easy open sweeps normally take milliseconds. A second
# gives a cold CI worker room to find a path and bounds the blocked-goal case.
OMPL_PLANNERS: Final = 1
OMPL_SECONDS: Final = 1.0
# Two waves of work for the eight-request case.
WORKERS: Final = 4
FIXTURE_EDGE_M: Final = 0.18


def _joints(angle: BaseAngleRad) -> JointGoal:
    return JointGoal.build([angle, 0, 0, 0, 0, 0])


# Vary both ends while staying to the left of the fixture at 1.1 rad.
CLEAR: Final = tuple(
    (_joints(BaseAngleRad(start)), _joints(BaseAngleRad(goal)))
    for start, goal in (
        (-0.40, -0.05),
        (-0.35, 0.15),
        (-0.30, 0.20),
        (-0.25, 0.25),
        (-0.20, 0.30),
        (-0.10, 0.35),
        (0.05, 0.40),
        (0.15, 0.55),
    )
)
BLOCKED: Final = (_joints(BaseAngleRad(0.0)), _joints(BaseAngleRad(1.1)))


def make_scene() -> Robot:
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    at_goal = robot.fk("manipulator", BLOCKED[1].positions, "tool0")
    create_obstacle(robot, "fixture", box(FIXTURE_EDGE_M, FIXTURE_EDGE_M, FIXTURE_EDGE_M), at_goal)
    return robot


def planner_profiles(pipeline: str) -> ProfileDictionary:
    if pipeline == "OMPLPipeline":
        return create_ompl_default_profiles(
            num_planners=OMPL_PLANNERS, planning_time=OMPL_SECONDS, max_solutions=1, optimize=False
        )
    return default_profiles_for(pipeline)


def make_program(request: Request) -> MotionProgram:
    start, goal = request
    return (
        MotionProgram("manipulator", "tool0", "base_link")
        .move_to(StateTarget(start.positions.copy()))
        .move_to(JointTarget(goal.positions.copy()))
    )


def validate_path(robot: Robot, result: PlanningResult, request: Request) -> None:
    start, goal = request
    names = robot.get_joint_names("manipulator")
    requested = dict(zip(names, map(float, start.positions), strict=True))
    assert_trajectory_valid(robot, result, goal, start=requested)
    # The start, like the goal, is a hard joint constraint.
    np.testing.assert_allclose(
        result[0].positions, start.positions, atol=JOINT_GOAL_TOL_RAD, rtol=0
    )


def _prepare(
    pipeline: str, requests: Sequence[Request]
) -> tuple[TaskComposer, ProfileDictionary, list[MotionProgram]]:
    composer = TaskComposer.from_config(num_threads=WORKERS)
    profiles = planner_profiles(pipeline)
    programs = [make_program(pair) for pair in requests]
    return composer, profiles, programs


def planning_call(
    robot: Robot, pipeline: str, requests: Sequence[Request], *, batched: bool
) -> Callable[[], list[PlanningResult]]:
    """Keep scene, profiles, programs and plugin loading outside the timed interval."""
    composer, profiles, programs = _prepare(pipeline, requests)

    def run() -> list[PlanningResult]:
        if batched:
            return composer.plan_each(robot, programs, pipeline, profiles)
        return [composer.plan(robot, program, pipeline, profiles) for program in programs]

    return run


def checked_planning_call(
    robot: Robot, pipeline: str, requests: Sequence[Request], *, batched: bool
) -> Callable[[PlanningRound], None]:
    """Use one independent scene snapshot and one checked call for each fixed request set."""
    scene = Robot.build(robot.env.clone())
    checks = [partial(validate_path, scene, request=pair) for pair in requests]
    if batched:
        submit = planning_call(robot, pipeline, requests, batched=True)
        return lambda sample: sample.solve_batch(submit, checks)

    composer, profiles, programs = _prepare(pipeline, requests)
    calls = [
        (partial(composer.plan, robot, program, pipeline, profiles), check)
        for program, check in zip(programs, checks, strict=True)
    ]
    return lambda sample: sample.solve_series(calls)


def benchmark_independent_plans(
    benchmark: PlanningBenchmark, pipeline: str, count: int, batched: bool
) -> None:
    """Apply identical accounting to the scalar and batched ABB requests."""
    robot = make_scene()
    requests = CLEAR[:count]
    run = checked_planning_call(robot, pipeline, requests, batched=batched)
    benchmark.extra_info.update(requests_per_call=count, workers=WORKERS, pipeline=pipeline)
    benchmark_plans(benchmark, run)
