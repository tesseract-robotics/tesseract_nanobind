"""A named state assigns each joint once. A read may request it more than once."""

import numpy as np
import pytest

from tesseract_robotics import common
from tesseract_robotics.planning import errors
from tesseract_robotics.state_solver import StateSolver

from . import test_state_solver as cases


@pytest.mark.parametrize("kind", sorted(cases.SOLVERS))
def test_duplicate_assignment_leaves_state_unchanged(kind: str) -> None:
    solver: StateSolver = cases._solver(kind)
    solver.setState(cases.ACTIVE_JOINTS, cases.JOINT_VALUES)
    before = solver.getState()
    ids: list[str | common.JointId] = ["joint_1", "joint_2", common.JointId("joint_1")]

    with pytest.raises(errors.DuplicateJointError, match="setState.*joint_1.*columns 0 and 2"):
        solver.setState(ids, -cases.JOINT_VALUES)

    after = solver.getState()
    assert after.joints == before.joints
    np.testing.assert_array_equal(
        after.link_transforms[cases.TIP_LINK].matrix, before.link_transforms[cases.TIP_LINK].matrix
    )
    np.testing.assert_array_equal(after.getJointValues(ids), cases.JOINT_VALUES[[0, 1, 0]])


@pytest.mark.parametrize("kind", sorted(cases.SOLVERS))
def test_equal_values_still_duplicate_a_column(kind: str) -> None:
    assert common.DuplicateJointError is errors.DuplicateJointError
    assert issubclass(common.DuplicateJointError, ValueError)
    solver: StateSolver = cases._solver(kind)
    ids = ["joint_2", "joint_2"]
    values = np.zeros(len(ids))
    with pytest.raises(common.DuplicateJointError, match="getState.*joint_2"):
        solver.getState(ids, values)
    with pytest.raises(common.DuplicateJointError, match="getLinkTransforms.*joint_2"):
        solver.getLinkTransforms(ids, values)
    with pytest.raises(common.DuplicateJointError, match="getJacobian.*joint_2"):
        solver.getJacobian(ids, values, cases.TIP_LINK)


def test_lengths_and_unknown_names_take_priority() -> None:
    solver: StateSolver = cases._solver("ofkt")
    ids = ["joint_1", "joint_1"]
    values = np.zeros(len(ids))
    with pytest.raises(ValueError, match="joint_ids length"):
        solver.getState(ids, values[:1])
    with pytest.raises(ValueError, match="unknown or non-active joint names: missing"):
        solver.getState([*ids, "missing"], cases.JOINT_VALUES)
    with pytest.raises(ValueError, match="unknown or non-active joint names: ''"):
        solver.getState([common.JointId()], values[:1])
    with pytest.raises(ValueError, match="unknown floating joint names: missing"):
        solver.setState(ids, values, {"missing": cases.FLOATING_TARGET})
    with pytest.raises(KeyError, match="missing"):
        solver.getJacobian(ids, values, "missing")
