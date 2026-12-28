"""checkTrajectory must validate every joint row before changing the manager."""

import numpy as np
import pytest

from tesseract_robotics.collision import CollisionCheckProgramType
from tesseract_robotics.common import NonFiniteJointValueError
from tesseract_robotics.environment import checkTrajectory

from ..contact_manager_backends import activate_manager
from . import test_check_trajectory as ref


@ref.EVALUATORS
@ref.OVERLOADS
def test_invalid_trajectory_leaves_manager_untouched(evaluator, manager_name, overload):
    env = ref._fresh_env()
    manager = activate_manager(env, manager_name)
    before = {
        link: manager.getCollisionObjectsTransform(link).matrix.copy()
        for link in manager.getCollisionObjects()
    }
    assert before
    ids = env.getGroupJointIds(ref.GROUP)
    if overload == "state_solver":
        args = (env.getStateSolver(), ids)
    else:
        args = (env.getJointGroup(ref.GROUP),)

    # Even a row the evaluator won't visit must be checked before the first pose is applied.
    config = ref._config(evaluator)
    config.check_program_mode = CollisionCheckProgramType.START_ONLY
    rows = np.stack([ref.COLLIDING_STATE, ref.FREE_STATE])
    for bad in (np.column_stack(([0.0, 1.0], rows)), rows[:, :-1]):
        with pytest.raises(ValueError, match="checkTrajectory: .*traj columns"):
            checkTrajectory(manager, *args, bad, config)

    for value in (np.nan, np.inf, -np.inf):
        bad = rows.copy()
        bad[1, -1] = value
        message = f"checkTrajectory: row 1: joint '{ids[-1]}' must be finite"
        with pytest.raises(NonFiniteJointValueError, match=message):
            checkTrajectory(manager, *args, bad, config)

    for link, pose in before.items():
        np.testing.assert_array_equal(manager.getCollisionObjectsTransform(link).matrix, pose)
    result, _ = checkTrajectory(manager, *args, rows, config)
    assert result.numContacts() > 0


@ref.EVALUATORS
@ref.OVERLOADS
def test_trajectory_minimum_rows(evaluator, manager_name, overload):
    env = ref._fresh_env()
    rows = ref._traj(ref.FREE_STATE)
    minimum = 1 if evaluator == ref.DISCRETE else 2
    with pytest.raises(RuntimeError, match="checkTrajectory"):
        ref._call(env, evaluator, manager_name, overload, rows[: minimum - 1])
    result, contacts = ref._call(env, evaluator, manager_name, overload, rows[:minimum])
    assert result.numContacts() == 0
    assert len(contacts) == 1
