"""
Planning performance benchmarks using pytest-benchmark.

Each round runs the example and measures only its planning calls. Each returned trajectory
is checked against the scene and request of its call before the example continues.

Run with: pytest tests/benchmarks/ --benchmark-only -v
Compare runs: pytest tests/benchmarks/ --benchmark-compare
Save JSON: pytest tests/benchmarks/ --benchmark-only --benchmark-json=results.json
"""

import os
from collections.abc import Callable
from dataclasses import dataclass

import pytest

from tesseract_robotics.examples.basic_cartesian_example import run as basic_cartesian_example
from tesseract_robotics.examples.car_seat_example import run as car_seat_example
from tesseract_robotics.examples.chain_example import run as chain_example
from tesseract_robotics.examples.freespace_hybrid_example import run as freespace_hybrid_example
from tesseract_robotics.examples.freespace_ompl_example import run as freespace_ompl_example
from tesseract_robotics.examples.glass_upright_example import run as glass_upright_example
from tesseract_robotics.examples.online_planning_example import run as online_planning_example
from tesseract_robotics.examples.pick_and_place_example import run as pick_and_place_example
from tesseract_robotics.examples.raster_example import run as raster_example
from tesseract_robotics.planning import TaskComposer

from .plan_each_cases import CLEAR, WORKERS, make_scene, planning_call, validate_path
from .planning_measurements import PlanningBenchmark, PlanningRound, benchmark_plans, solve_timer
from .planning_requests import check_plans


@dataclass(frozen=True)
class Case:
    """A planning example and whether its pick phase deliberately makes contact."""

    run: Callable[..., object]
    pick_contact: bool = False

    def __str__(self) -> str:
        return self.run.__module__.rsplit(".", 1)[-1]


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

        def run(round_: PlanningRound) -> None:
            with check_plans(composer, round_, pick_contact=case.pick_contact):
                case.run(composer=composer)

        benchmark_plans(benchmark, run)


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


# Examples whose problem the FreespacePipeline solves and whose planner count `run()` applies.
FREESPACE_EXAMPLES = [Case(freespace_ompl_example), Case(freespace_hybrid_example)]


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
