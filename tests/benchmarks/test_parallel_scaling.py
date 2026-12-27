"""
Parallel scaling benchmarks: OMPL planner count vs solve time on one sphere obstacle.

Measured 2026-10-15 on an Apple M1 Max, one held composer (no plugin load in the
timer, #137), FreespacePipeline, 5 rounds, mean:

| planners | optimize=False (planning_time 30 s) | optimize=True (planning_time 2 s) |
|---|---|---|
| 1 | 85 ms | 128 ms |
| 2 | 85 ms | 106 ms |
| 4 | 102 ms | 106 ms |
| 8 | 133 ms | 150 ms |

More planners do not make this problem faster: it is solved within ~100 ms by
one planner, so extra threads only add overhead (8 planners: 1.6x slower in
first-solution mode). Neither mode runs to its planning_time here; why
optimize=True returns well before 2 s is not established.

The table this replaces (1 planner 6.05 s vs 4 planners 3.83 s, "1.58x faster")
timed a fresh TaskComposer per call, i.e. ~4.3 s of plugin load per round.

Run with: pytest tests/benchmarks/test_parallel_scaling.py -v --benchmark-enable
Or use:   ./scripts/run_scaling_benchmarks.sh
"""

import pytest

from tesseract_robotics.planning import Robot, TaskComposer

from ..planning_validity import assert_trajectory_valid
from .freespace_problems import GOAL, JOINT_START, freespace_problem, freespace_profiles
from .planning_measurements import PlanningBenchmark, PlanningRound, benchmark_plans, solve_timer

# OMPL's budget with optimize=True: it runs to this limit, so it bounds the timed call (s).
OPTIMIZE_PLANNING_TIME_S = 2.0
# OMPL's budget with optimize=False: a ceiling only, the first solution ends the call (s).
FIRST_SOLUTION_TIMEOUT_S = 30.0

pytestmark = pytest.mark.benchmark(timer=solve_timer)


def _benchmark_freespace(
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


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    """One composer for the module, so the plugin load (#137) stays out of the timed call."""
    return TaskComposer.from_config()


class TestOptimizeModeScaling:
    """Planner count vs solve time with optimize=True (planning_time 2 s)."""

    @pytest.mark.parametrize("num_planners", [1, 2, 4, 8])
    def test_optimize_true(
        self, benchmark: PlanningBenchmark, composer: TaskComposer, num_planners: int
    ) -> None:
        """optimize=True with `num_planners` parallel planners."""
        benchmark.extra_info["mode"] = "optimize=True"
        _benchmark_freespace(benchmark, composer, num_planners, 1, optimize=True)


class TestFirstSolutionScaling:
    """Planner count vs solve time with optimize=False (first solution wins)."""

    @pytest.mark.parametrize("num_planners", [1, 2, 4, 8])
    def test_optimize_false(
        self, benchmark: PlanningBenchmark, composer: TaskComposer, num_planners: int
    ) -> None:
        """optimize=False with `num_planners` parallel planners."""
        benchmark.extra_info["mode"] = "optimize=False"
        _benchmark_freespace(benchmark, composer, num_planners, 1, optimize=False)


class TestHarderProblemScaling:
    """Benchmark with harder problems where parallelism helps more.

    Easy problems (1 obstacle) find solutions in < 100ms - overhead dominates.
    Harder problems (3+ obstacles) need more exploration - parallelism helps.
    """

    @pytest.mark.parametrize("num_planners", [1, 2, 4, 8])
    @pytest.mark.parametrize("num_obstacles", [1, 3, 5])
    def test_difficulty_scaling(
        self,
        benchmark: PlanningBenchmark,
        composer: TaskComposer,
        num_planners: int,
        num_obstacles: int,
    ) -> None:
        """Test how problem difficulty affects parallel scaling."""
        benchmark.extra_info["mode"] = "optimize=False"
        _benchmark_freespace(benchmark, composer, num_planners, num_obstacles, optimize=False)


class TestScalingSummary:
    """Direct comparison of scaling behavior.

    Run these tests together to see the difference:
    pytest -k TestScalingSummary --benchmark-group-by=param:mode
    """

    @pytest.mark.parametrize("num_planners", [1, 4])
    @pytest.mark.parametrize("mode", ["optimize", "first_solution"])
    def test_comparison(
        self, benchmark: PlanningBenchmark, composer: TaskComposer, num_planners: int, mode: str
    ) -> None:
        """Side-by-side comparison of modes."""
        benchmark.extra_info["mode"] = mode
        _benchmark_freespace(benchmark, composer, num_planners, 3, optimize=mode == "optimize")
