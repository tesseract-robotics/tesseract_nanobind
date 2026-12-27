"""A failed TrajOpt solve must still surface an unknown move profile."""

import pytest

from tesseract_robotics.planning import (
    CartesianTarget,
    GoalConfigurationError,
    JointTarget,
    MotionProgram,
    Pose,
    Robot,
    TaskComposer,
    create_trajopt_default_profiles,
)
from tesseract_robotics.task_composer import (
    TaskComposerDataStorage,
    TaskComposerExecutor,
    TaskComposerFuture,
    TaskComposerNode,
)

from .test_plan_each_motion import composer as composer
from .test_plan_each_motion import robot as robot


@pytest.mark.parametrize("batch", [False, True])
@pytest.mark.parametrize("offset_m", [0.0, 10.0])
def test_custom_cartesian_move_profile(
    robot: Robot,
    composer: TaskComposer,
    batch: bool,
    offset_m: float,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    home = [0.0] * 6
    fk = robot.fk("manipulator", [0.1, *home[1:]], "tool0")
    goal = Pose(fk * Pose.from_xyz(offset_m, 0, 0))
    profiles = create_trajopt_default_profiles(["DEFAULT", "CUSTOM"])
    good = MotionProgram("manipulator", "tool0", "base_link")
    good.move_to(JointTarget(home)).move_to(CartesianTarget(goal, profile="CUSTOM"))
    bad = MotionProgram("manipulator", "tool0", "base_link")
    bad.move_to(JointTarget(home)).move_to(CartesianTarget(goal, profile="CUSOTM"))

    valid = composer.plan(robot, good, profiles=profiles)
    if offset_m == 0:
        assert valid.successful and valid.trajectory, valid.message
        robot.check_goals(good, valid)
    else:
        assert not valid.successful and not valid.trajectory
        assert valid.message.startswith("TrajOptMotionPlannerTask: Failed to find valid solution:")
        assert valid.data_storage is not None

    # The valid request may start. A misspelled move profile must never reach the executor.
    submissions = 0
    run = composer.executor.run

    def submit(
        executor: TaskComposerExecutor, node: TaskComposerNode, data: TaskComposerDataStorage
    ) -> TaskComposerFuture:
        nonlocal submissions
        submissions += 1
        return run(node, data)

    monkeypatch.setattr(type(composer.executor), "run", submit)
    with pytest.raises(
        GoalConfigurationError, match="move 2: Unknown move profile TrajOptMotionPlannerTask/CUSOTM"
    ) as exc:
        if batch:
            composer.plan_each(robot, [good, bad], profiles=profiles)
        else:
            composer.plan(robot, bad, profiles=profiles)
    assert submissions == int(batch)
    if batch:
        assert any("programs[1]" in note for note in exc.value.__notes__)
