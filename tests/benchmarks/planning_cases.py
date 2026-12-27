"""Scalar planning workloads shared by timing runs and their correctness tests."""

from collections.abc import Callable
from dataclasses import dataclass

from tesseract_robotics.collision import CollisionEvaluatorType
from tesseract_robotics.examples.basic_cartesian_example import run as basic_cartesian_example
from tesseract_robotics.examples.car_seat_example import run as car_seat_example
from tesseract_robotics.examples.chain_example import run as chain_example
from tesseract_robotics.examples.freespace_hybrid_example import run as freespace_hybrid_example
from tesseract_robotics.examples.freespace_ompl_example import run as freespace_ompl_example
from tesseract_robotics.examples.glass_upright_example import END_JOINTS_RAD, START_JOINTS_RAD
from tesseract_robotics.examples.glass_upright_example import run as glass_upright_example
from tesseract_robotics.examples.online_planning_example import run as online_planning_example
from tesseract_robotics.examples.pick_and_place_example import run as pick_and_place_example
from tesseract_robotics.examples.raster_example import run as raster_example
from tesseract_robotics.planning import Robot, TaskComposer

from ..contact_manager_backends import activate_manager
from ..planning_validity import JointGoal, assert_trajectory_valid
from ..tesseract_motion_planners.test_trajopt_backends import (
    GROUP,
    PIPELINE,
    _profiles,
    _program,
    _robot,
)
from .freespace_problems import GOAL, JOINT_START, freespace_problem, freespace_profiles
from .planning_measurements import PlanningBenchmark, PlanningRound, benchmark_plans
from .planning_requests import check_plans

# OMPL's budget with optimize=True: it runs to this limit, so it bounds the timed call (s).
OPTIMIZE_PLANNING_TIME_S = 2.0
# OMPL's budget with optimize=False: a ceiling only, the first solution ends the call (s).
FIRST_SOLUTION_TIMEOUT_S = 30.0
# Timed plans per manager, after one untimed warm-up plan. The report takes the minimum, which a
# loaded machine reaches only if some rounds run undisturbed; a plan takes 10-50 ms, so 50 rounds
# cost at most 2.5 s per manager.
GLASS_ROUNDS = 50


@dataclass(frozen=True)
class Case:
    """A planning example and whether its pick phase deliberately makes contact."""

    run: Callable[..., object]
    pick_contact: bool = False

    def __str__(self) -> str:
        return self.run.__module__.rsplit(".", 1)[-1]

    def run_checked(self, composer: TaskComposer, round_: PlanningRound) -> None:
        """Check each solve before the example starts its next phase."""
        with check_plans(composer, round_, pick_contact=self.pick_contact):
            self.run(composer=composer)


EXAMPLES = [
    Case(freespace_ompl_example),
    Case(pick_and_place_example, pick_contact=True),
    Case(car_seat_example, pick_contact=True),
    Case(glass_upright_example),
    Case(basic_cartesian_example),
    Case(raster_example),
    Case(online_planning_example),
    Case(chain_example),
    Case(freespace_hybrid_example),
]

# Examples whose problem the FreespacePipeline solves and whose planner count `run()` applies.
FREESPACE_EXAMPLES = [Case(freespace_ompl_example), Case(freespace_hybrid_example)]


def benchmark_freespace(
    benchmark: PlanningBenchmark,
    composer: TaskComposer,
    num_planners: int,
    num_obstacles: int,
    *,
    optimize: bool,
) -> None:
    robot, program = freespace_problem(num_obstacles)
    start = dict(zip(robot.get_joint_names("manipulator"), JOINT_START, strict=True))
    budget = OPTIMIZE_PLANNING_TIME_S if optimize else FIRST_SOLUTION_TIMEOUT_S
    profiles = freespace_profiles(num_planners, optimize, budget)
    benchmark.extra_info.update(
        num_planners=num_planners, num_obstacles=num_obstacles, planning_time_s=budget
    )

    def run(round_: PlanningRound) -> None:
        scene = Robot.build(robot.env.clone())
        round_.solve(
            lambda: composer.plan(robot, program, pipeline="FreespacePipeline", profiles=profiles),
            lambda result: assert_trajectory_valid(scene, result, GOAL, start=start),
        )

    benchmark_plans(benchmark, run)


def benchmark_glass_upright(
    benchmark: PlanningBenchmark,
    composer: TaskComposer,
    evaluator: CollisionEvaluatorType,
    manager_name: str,
) -> None:
    robot = _robot()
    activate_manager(robot.env, manager_name)
    program = _program(robot)
    profiles = _profiles(evaluator)
    start = dict(zip(robot.get_joint_names(GROUP), START_JOINTS_RAD, strict=True))
    goal = JointGoal.build(END_JOINTS_RAD)

    benchmark.group = "glass-upright TrajOpt"
    benchmark.extra_info.update(kind="plan", evaluator=evaluator.name, manager=manager_name)

    def run(round_: PlanningRound) -> None:
        scene = Robot.build(robot.env.clone())
        round_.solve(
            lambda: composer.plan(robot, program, pipeline=PIPELINE, profiles=profiles),
            lambda result: assert_trajectory_valid(scene, result, goal, group=GROUP, start=start),
        )

    benchmark_plans(benchmark, run, rounds=GLASS_ROUNDS)
