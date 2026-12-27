"""
Planning performance benchmarks using pytest-benchmark.

Each round runs the example and measures only its planning calls. Each returned trajectory
is checked against the scene and request of its call before the example continues.

Run with: pytest tests/benchmarks/ --benchmark-only -v
Compare runs: pytest tests/benchmarks/ --benchmark-compare
Save JSON: pytest tests/benchmarks/ --benchmark-only --benchmark-json=results.json
"""

import os
from functools import partial

import pytest

from tesseract_robotics.planning import TaskComposer

from .plan_each_cases import CLEAR, WORKERS, make_scene, planning_call, validate_path
from .planning_cases import EXAMPLES, FREESPACE_EXAMPLES, Case
from .planning_measurements import PlanningBenchmark, PlanningRound, benchmark_plans, solve_timer
from .planning_requests import check_plans


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    """One composer for the module, so rounds time planning, not plugin loading."""
    return TaskComposer.from_config()


@pytest.mark.benchmark(timer=solve_timer)
class TestExampleBenchmarks:
    """Benchmark planning examples with default settings."""

    @pytest.mark.parametrize("case", EXAMPLES, ids=str)
    def test_default(
        self, benchmark: PlanningBenchmark, case: Case, composer: TaskComposer
    ) -> None:
        benchmark.extra_info.update(example=str(case), cpus=os.cpu_count())

        benchmark_plans(benchmark, partial(case.run_checked, composer))


@pytest.mark.parametrize("pipeline", ["TrajOptPipeline", "OMPLPipeline"])
@pytest.mark.parametrize("count", [1, len(CLEAR)])
@pytest.mark.parametrize("batched", [False, True], ids=["plan", "plan_each"])
def test_independent_plans(benchmark, pipeline, count, batched):
    """Same scene, requests, profiles and worker budget for both entry points."""
    robot = make_scene()
    requests = CLEAR[:count]
    run = planning_call(robot, pipeline, requests, batched=batched)
    results = benchmark(run)
    for request, result in zip(requests, results, strict=True):
        validate_path(robot, result, request)
    benchmark.extra_info.update(requests=count, workers=WORKERS, pipeline=pipeline)


@pytest.mark.benchmark(timer=solve_timer)
class TestOMPLScaling:
    """Benchmark the freespace examples with OMPL parallel planners at different CPU counts.

    The other examples need TrajOpt's Cartesian or constraint handling, or ignore `num_planners`,
    so a planner-count sweep of them would time the same call four times.
    """

    @pytest.mark.parametrize("case", FREESPACE_EXAMPLES, ids=str)
    @pytest.mark.parametrize("num_planners", [1, 2, 4, 8])
    def test_scaling(
        self, benchmark: PlanningBenchmark, case: Case, num_planners: int, composer: TaskComposer
    ) -> None:
        benchmark.extra_info.update(
            example=str(case), num_planners=num_planners, cpus=os.cpu_count()
        )

        def run(round_: PlanningRound) -> None:
            with check_plans(composer, round_):
                case.run(pipeline="FreespacePipeline", num_planners=num_planners, composer=composer)

        benchmark_plans(benchmark, run)
