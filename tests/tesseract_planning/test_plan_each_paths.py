"""Every candidate belongs to its own start and goal, even around a failed solve."""

import numpy as np
import pytest

from tesseract_robotics.planning import TaskComposer

from ..benchmarks.plan_each_cases import (
    BLOCKED,
    CLEAR,
    make_program,
    make_scene,
    planner_profiles,
    validate_path,
)


@pytest.mark.parametrize("workers", [1, 2])
@pytest.mark.parametrize(
    "pipeline", ["TrajOptPipeline", pytest.param("OMPLPipeline", marks=pytest.mark.ompl)]
)
def test_independent_paths_on_either_side_of_a_fixture(workers, pipeline):
    robot = make_scene()
    initial = robot.env.getCurrentJointValues().copy()
    composer = TaskComposer.from_config(num_threads=workers)
    profiles = planner_profiles(pipeline)
    requests = [CLEAR[0], BLOCKED, CLEAR[-1]]
    programs = [make_program(pair) for pair in requests]
    reference = [composer.plan(robot, program, pipeline, profiles) for program in programs]
    assert [r.successful for r in reference] == [True, False, True]
    validate_path(robot, reference[0], requests[0])
    validate_path(robot, reference[2], requests[2])

    # Reverse the programs on the same executor: stale slots can still look plausible.
    for order in ([0, 1, 2], [2, 1, 0]):
        results = composer.plan_each(robot, [programs[i] for i in order], pipeline, profiles)
        for result, index in zip(results, order, strict=True):
            assert result.successful == reference[index].successful
            assert result.data_storage is not None
            if result.successful:
                validate_path(robot, result, requests[index])
            else:
                planner = pipeline.removesuffix("Pipeline") + "MotionPlannerTask"
                assert result.message.startswith(f"{planner}: "), result.message
                assert any(i.name == planner and i.status_code <= 0 for i in result.task_infos)
                assert result.raw_results is None and not result.trajectory
    np.testing.assert_array_equal(robot.env.getCurrentJointValues(), initial)
