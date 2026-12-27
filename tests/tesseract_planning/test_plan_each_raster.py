"""A raster pass submits an internal graph and returns its moves inside a segment."""

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import (
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionType,
    StateWaypoint,
    StateWaypointPoly,
    toJointTrajectory,
)
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.examples.raster_example import (
    RASTER_X_M,
    RASTER_Y_M,
    RASTER_Z_M,
    TOOL_DOWN_QUAT_XYZW,
)
from tesseract_robotics.planning import CartesianTarget, MotionProgram, Pose, Robot, TaskComposer
from tesseract_robotics.planning.profiles import create_raster_pipeline_profiles

from ..planning_validity import CartesianGoal, assert_trajectory_valid

# Terminate the worker process if an internal graph ever runs out of workers again.
# Allow a cold plugin load and three full planning requests on CI.
RASTER_DEADLINE_S = 90


def _pass(poses):
    segment = MotionProgram("manipulator", "tool0", "base_link")
    for pose in poses:
        segment.linear_to(CartesianTarget(pose))
    child = segment.to_composite_instruction()
    program = CompositeInstruction("DEFAULT")
    program.setManipulatorInfo(child.getManipulatorInfo())
    program.push_back(child)
    return program


@pytest.mark.timeout(RASTER_DEADLINE_S, method="thread")
@pytest.mark.parametrize("workers", [1, 2])
def test_nested_raster_preserves_each_pass_and_its_goal(workers):
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    poses = [
        Pose.from_xyz_quat([RASTER_X_M, y, RASTER_Z_M], TOOL_DOWN_QUAT_XYZW) for y in RASTER_Y_M
    ]
    programs = [_pass(poses), _pass(reversed(poses))]
    profiles = create_raster_pipeline_profiles(num_threads=1, num_planners=1)
    composer = TaskComposer.from_config(num_threads=workers)
    pipeline = "RasterFtOnlyPipeline"
    scalar = composer.plan(robot, programs[0], pipeline, profiles)
    batch = composer.plan_each(robot, programs, pipeline, profiles)

    for result, end in zip([scalar, *batch], [poses[-1], poses[-1], poses[0]], strict=True):
        assert_trajectory_valid(robot, result, CartesianGoal(end, "tool0"))
        raw = result.raw_results
        assert raw is not None and raw[0].isCompositeInstruction()
        assert len(result) == raw.getMoveInstructionCount()
        native = toJointTrajectory(raw)
        np.testing.assert_array_equal(
            result.to_numpy(), [state.position for state in native.states]
        )


def test_segment_clock_restarts_match_the_native_trajectory():
    program = CompositeInstruction("DEFAULT")
    for positions in ((0.0, 0.5), (0.5, 1.0)):
        segment = CompositeInstruction("DEFAULT")
        for seconds, radians in enumerate(positions):
            state = StateWaypoint(["joint"], [radians])
            state.setVelocity([0.5])
            state.setTime(seconds)
            segment.push_back(MoveInstruction(StateWaypointPoly(state), MoveInstructionType.LINEAR))
        program.push_back(segment)
    result = TaskComposer.from_config(num_threads=1)._extract_trajectory(program)
    native = toJointTrajectory(program)
    assert (
        [point.time for point in result] == [state.time for state in native.states] == [0, 1, 1, 2]
    )
