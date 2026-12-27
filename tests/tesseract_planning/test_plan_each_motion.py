"""Preserve named targets and nested move leaves across the batch boundary (#578, #579)."""

from __future__ import annotations

from typing import NewType

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import CompositeInstruction, toJointTrajectory
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import JointTarget, MotionProgram, Robot, StateTarget, TaskComposer
from tests.planning_validity import (
    JOINT_GOAL_TOL_RAD,
    CartesianGoal,
    JointGoal,
    assert_trajectory_valid,
)

Radians = NewType("Radians", float)
GROUP = "manipulator"
FLANGE = "tool0"
# A waist turn moves the flange. A wrist roll of the same angle cannot substitute for it.
WAIST = Radians(0.30)
# Off the direct waist-only path, so checking just the endpoints would miss its loss.
SHOULDER = Radians(0.20)


@pytest.fixture(scope="module")
def robot() -> Robot:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    return Robot.from_tesseract_support("abb_irb2400", locator)


@pytest.fixture(scope="module", params=[1, 2])
def composer(request: pytest.FixtureRequest) -> TaskComposer:
    return TaskComposer.from_config(num_threads=request.param)


@pytest.mark.parametrize("target", [JointTarget, StateTarget])
def test_named_turns_reach_their_own_flange_poses(
    robot: Robot, composer: TaskComposer, target: type[JointTarget] | type[StateTarget]
) -> None:
    order = robot.get_joint_names(GROUP)[::-1]
    goals = []
    programs = []
    for angle in (WAIST, -WAIST):
        goal = dict.fromkeys(order, 0.0)
        goal["joint_1"] = angle
        goals.append(goal)
        program = MotionProgram(GROUP, FLANGE, "base_link").set_joint_names(order)
        programs.append(
            program.move_to(target(np.zeros(len(order)))).move_to(target([goal[k] for k in order]))
        )

    # Both entry forms share a batch. Neither scalar conversion nor a batch slot is the oracle.
    results = composer.plan_each(robot, [programs[0], programs[1].to_composite_instruction()])
    for result, goal in zip(results, goals, strict=True):
        pose = robot.env.getState(goal).link_transforms[FLANGE]
        assert_trajectory_valid(robot, result, CartesianGoal(pose, FLANGE))
        assert result.trajectory[-1].as_dict() == pytest.approx(goal, abs=JOINT_GOAL_TOL_RAD)


def test_same_endpoints_keep_the_nested_shoulder_target(
    robot: Robot, composer: TaskComposer
) -> None:
    names = robot.get_joint_names(GROUP)
    home = np.zeros(len(names))
    end = home.copy()
    end[names.index("joint_1")] = WAIST
    shoulder = home.copy()
    shoulder[names.index("joint_2")] = SHOULDER

    direct = MotionProgram(GROUP, FLANGE, "base_link").set_joint_names(names)
    flat = direct.add_targets([JointTarget(home), JointTarget(end)]).to_composite_instruction()
    via = MotionProgram(GROUP, FLANGE, "base_link").set_joint_names(names)
    child = CompositeInstruction()
    child.setManipulatorInfo(flat.getManipulatorInfo())
    child.push_back(via.move_to(JointTarget(shoulder)).to_composite_instruction())
    mixed = CompositeInstruction()
    mixed.setManipulatorInfo(flat.getManipulatorInfo())
    mixed.push_back(flat[0])
    mixed.push_back(child)
    mixed.push_back(flat[1])

    straight, detour = composer.plan_each(robot, [flat, mixed])
    for result in (straight, detour):
        assert_trajectory_valid(robot, result, JointGoal.build(end))
        assert result.raw_results is not None
        native = toJointTrajectory(result.raw_results)
        for point, state in zip(result.trajectory, native, strict=True):
            assert point.joint_names == [joint.name() for joint in state.joint_ids]
            np.testing.assert_array_equal(point.positions, state.position)
            np.testing.assert_array_equal(point.velocities, state.velocity)
            np.testing.assert_array_equal(point.accelerations, state.acceleration)
            assert point.time == state.time
    assert any(np.max(np.abs(p.positions - shoulder)) <= JOINT_GOAL_TOL_RAD for p in detour)
