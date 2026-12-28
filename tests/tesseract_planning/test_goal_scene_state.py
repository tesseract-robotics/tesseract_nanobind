"""A Cartesian goal keeps the external work frame used by its plan."""

import gc
import weakref
from collections.abc import Callable

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import CompositeInstruction
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.environment import Environment, Event
from tesseract_robotics.motion_planners import assignCurrentStateAsSeed
from tesseract_robotics.planning import (
    CartesianTarget,
    GoalConfigurationError,
    MotionProgram,
    Pose,
    Robot,
    StateTarget,
    TaskComposer,
)
from tesseract_robotics.planning import composer as planning
from tesseract_robotics.scene_graph import Joint, JointLimits, JointType, Link
from tesseract_robotics.task_composer import AnyPoly, AnyPoly_wrap_EnvironmentConst

# Move an external prismatic axis 125 mm. Its state does not affect the scene revision.
TRAVEL_M = 0.125


@pytest.mark.parametrize("slots", [None, 1, 2], ids=["scalar", "serial", "concurrent"])
@pytest.mark.parametrize("initial_m", [0.0, -TRAVEL_M])
def test_cartesian_goal_keeps_positioner_state(initial_m: float, slots: int | None) -> None:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    positioner = Joint("positioner_slide")
    positioner.type = JointType.PRISMATIC
    positioner.parent_link_id = "base_link"
    positioner.child_link_id = "workpiece"
    positioner.axis = [1.0, 0.0, 0.0]
    positioner.limits = JointLimits(-1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
    robot.add_link(Link("workpiece"), positioner)

    env = robot.env
    env.setState({"positioner_slide": initial_m})
    names = robot.get_joint_names("manipulator")
    assert "positioner_slide" not in names
    q = np.zeros(len(names))
    state = env.getState(names, q).link_transforms
    goal = state["workpiece"].inverse() * state["tool0"]
    program = MotionProgram("manipulator", "tool0", "workpiece")
    program.add_targets([StateTarget(q), CartesianTarget(Pose(goal)), StateTarget(q)])

    composer = TaskComposer.from_config(num_threads=2)
    if slots is None:
        results = [composer.plan(robot, program)]
    else:
        results = composer.plan_each(robot, [program] * 3, max_in_flight=slots)
        assert len(results) == 3
    for result in results:
        assert result.successful, result.message
        robot.check_goals(program, result)

    scene, revision = env.getSceneGraph(), env.getRevision()
    env.setState({"positioner_slide": initial_m + TRAVEL_M})
    assert env.getSceneGraph() is scene
    assert env.getRevision() == revision
    moved = env.getState(names, q).link_transforms
    live_pose = moved["workpiece"].inverse() * moved["tool0"]
    displacement = float(np.linalg.norm(live_pose.translation - goal.translation))
    assert displacement == TRAVEL_M

    for result in results:
        robot.check_goals(program, result)
    assert env.getState().joints["positioner_slide"] == initial_m + TRAVEL_M

    other = Robot.build(env.clone())
    assert other.env.getRevision() == revision
    with pytest.raises(GoalConfigurationError, match="scene has changed"):
        other.check_goals(program, results[0])
    robot.remove_link("workpiece")
    assert env.getRevision() != revision
    with pytest.raises(GoalConfigurationError, match="scene has changed"):
        robot.check_goals(program, results[0])


@pytest.mark.parametrize("slots", [1, 2])
def test_one_batch_snapshot_for_seeds_and_solves(
    slots: int, monkeypatch: pytest.MonkeyPatch
) -> None:
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    seeded: list[Environment] = []
    submitted: list[Environment] = []

    def seed(composite: CompositeInstruction, env: Environment) -> None:
        seeded.append(env)
        assignCurrentStateAsSeed(composite, env)

    def wrap(env: Environment) -> AnyPoly:
        submitted.append(env)
        return AnyPoly_wrap_EnvironmentConst(env)

    monkeypatch.setattr(planning, "assignCurrentStateAsSeed", seed)
    monkeypatch.setattr(planning, "AnyPoly_wrap_EnvironmentConst", wrap)
    q = np.zeros(6)
    pose = robot.fk("manipulator", q, "tool0")
    program = MotionProgram("manipulator", "tool0", "base_link")
    program.add_targets([StateTarget(q), CartesianTarget(Pose(pose)), StateTarget(q)])
    composer = TaskComposer.from_config(num_threads=2)
    results = composer.plan_each(robot, [program] * 3, max_in_flight=slots)
    assert all(results) and len(results) == len(seeded) == len(submitted) == 3
    assert submitted[0] is not robot.env
    assert all(env is submitted[0] for env in seeded + submitted)


@pytest.mark.parametrize("batch", [False, True], ids=["scalar", "batch"])
def test_retained_joint_group_releases_discarded_goal_scenes(batch: bool) -> None:
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    group = robot.env.getJointGroup("manipulator")
    q = np.zeros(len(group.getJointIds()))
    goal = group.calcFwdKin(q)["tool0"]
    program = MotionProgram("manipulator", "tool0", "base_link")
    program.add_targets([StateTarget(q), CartesianTarget(Pose(goal)), StateTarget(q)])
    composer = TaskComposer.from_config(num_threads=2)

    def discard_plan() -> weakref.ReferenceType[Callable[[Event], None]]:
        results = (
            composer.plan_each(robot, [program, program], max_in_flight=2)
            if batch
            else [composer.plan(robot, program)]
        )
        for result in results:
            assert result.successful, result.message
            robot.check_goals(program, result)
        request = results[0]._goals
        assert request is not None
        assert request.scene.environment is not robot.env

        # A native Environment owns its callbacks and cannot itself be weakly referenced.
        def observer(_: Event) -> None:
            return None

        request.scene.environment.addEventCallback(observer)
        reference: weakref.ReferenceType[Callable[[Event], None]] = weakref.ref(observer)
        del observer
        assert reference() is not None
        return reference

    snapshots = [discard_plan() for _ in range(3)]
    gc.collect()
    assert sum(ref() is not None for ref in snapshots) == 0
    np.testing.assert_array_equal(group.calcFwdKin(q)["tool0"].matrix, goal.matrix)
