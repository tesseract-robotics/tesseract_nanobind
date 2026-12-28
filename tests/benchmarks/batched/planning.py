"""Report complete plans separately from the cost of running prepared task graphs."""

from collections.abc import Iterator
from time import perf_counter_ns

import _batch_cpp as cpp

from tesseract_robotics.motion_planners import assignCurrentStateAsSeed
from tesseract_robotics.planning import PlanningResult, Robot, TaskComposer
from tesseract_robotics.task_composer import (
    AnyPoly_as_CompositeInstruction,
    AnyPoly_wrap_CompositeInstruction,
    AnyPoly_wrap_EnvironmentConst,
    AnyPoly_wrap_ProfileDictionary,
    TaskComposerContext,
    TaskComposerDataStorage,
    TaskComposerNode,
)

from ..plan_each_cases import (
    CLEAR,
    WORKERS,
    checked_planning_call,
    make_program,
    make_scene,
    planner_profiles,
    validate_path,
)
from ..planning_measurements import PlanningBenchmarkError, SolveTotals
from .timing import Case, Sample


def _plans(robot: Robot, pipeline: str, count: int, *, batched: bool) -> Sample:
    run = checked_planning_call(robot, pipeline, CLEAR[:count], batched=batched)

    def sample() -> int:
        totals = SolveTotals()
        totals.measure(pipeline, run)
        totals.require_valid()
        if totals.valid_plans != count:
            raise PlanningBenchmarkError(f"{pipeline} returned {totals.valid_plans}/{count} plans")
        return totals.elapsed_wall_ns

    return sample


def _executor(robot: Robot, pipeline: str, count: int, *, native: bool) -> Sample:
    """Start both clocks after creating fresh tasks and contexts. Stop after the last wait."""
    composer = TaskComposer.from_config(num_threads=WORKERS)
    executor = composer.executor
    profiles = planner_profiles(pipeline)
    requests = CLEAR[:count]
    names = robot.get_joint_names("manipulator")
    programs = [make_program(pair).to_composite_instruction(names) for pair in requests]

    def sample() -> int:
        tasks: list[TaskComposerNode] = []
        contexts: list[TaskComposerContext] = []
        scene = robot.env.clone()
        for program in programs:
            task = composer.factory.createTaskComposerNode(pipeline)
            ports = task.getInputPortMappings()
            key = ports.single("planning_input" if ports.contains("planning_input") else "program")
            data = TaskComposerDataStorage()
            data.setData(key, AnyPoly_wrap_CompositeInstruction(program))
            data.setData("environment", AnyPoly_wrap_EnvironmentConst(scene))
            data.setData("profiles", AnyPoly_wrap_ProfileDictionary(profiles))
            tasks.append(task)
            contexts.append(TaskComposerContext("run", data))

        if native:
            elapsed, completed = cpp.execute(executor, tasks, contexts)
        else:
            start = perf_counter_ns()
            runs = [executor.run(task, ctx) for task, ctx in zip(tasks, contexts, strict=True)]
            for run in runs:
                run.wait()
            elapsed = perf_counter_ns() - start
            completed = [run.context for run in runs]

        for task, context, pair in zip(tasks, completed, requests, strict=True):
            if not context.isSuccessful():
                raise PlanningBenchmarkError(f"{pipeline} failed on a prepared graph")
            output = task.getOutputPortMappings().single("program")
            composite = AnyPoly_as_CompositeInstruction(context.data_storage.getData(output))
            result = PlanningResult(True, trajectory=composer._extract_trajectory(composite))
            validate_path(robot, result, pair)
        return elapsed

    # These are joint goals. Use the same seed convention as TaskComposer.plan.
    for program in programs:
        assignCurrentStateAsSeed(program, robot.env)
    return sample


def planning() -> Iterator[tuple[int, Case]]:
    robot = make_scene()
    for pipeline in ("TrajOptPipeline", "OMPLPipeline"):
        for count in (1, WORKERS):
            yield (
                count,
                (
                    f"TaskComposer.plan_each · {pipeline}",
                    (
                        _plans(robot, pipeline, count, batched=False),
                        _plans(robot, pipeline, count, batched=True),
                        _executor(robot, pipeline, count, native=False),
                        _executor(robot, pipeline, count, native=True),
                    ),
                ),
            )
