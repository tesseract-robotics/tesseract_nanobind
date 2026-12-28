"""State queries and collision checks reject nonfinite floating-joint transforms."""

from collections.abc import Callable

import numpy as np
import pytest

from tesseract_robotics.common import GeneralResourceLocator, NonFiniteJointValueError
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning import Pose, Robot
from tesseract_robotics.urdf import parseURDFString

from .test_tesseract_environment import _FLOATING_ARM_URDF


@pytest.fixture
def arm() -> Environment:
    env = Environment()
    assert env.init(parseURDFString(_FLOATING_ARM_URDF, GeneralResourceLocator()))
    return env


@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
@pytest.mark.parametrize("use_solver", [False, True])
def test_nonfinite_floating_joint_rejected(
    arm: Environment, use_solver: bool, value: float
) -> None:
    model = arm.getStateSolver() if use_solver else arm
    names = ["arm_joint"]
    q = np.array([0.5])
    joints = {"arm_joint": 0.5}
    floating = {"float_joint": Pose.from_xyz(value, 0, 0)}
    before = model.getState().link_transforms["arm"].matrix
    calls: list[Callable[[], object]] = [
        lambda: model.getState(floating),
        lambda: model.getState(joints, floating),
        lambda: model.getState(names, q, floating),
        lambda: model.getLinkTransforms(names, q, floating),
    ]
    if not isinstance(model, Environment):
        solver = model
        calls.extend(
            [
                lambda: solver.getState(q, floating),
                lambda: solver.getJacobian(names, q, "arm", floating),
                lambda: solver.getJacobian(q, "arm", floating),
            ]
        )
    for call in calls:
        with pytest.raises(NonFiniteJointValueError, match="joint 'float_joint' must be finite"):
            call()
    np.testing.assert_array_equal(model.getState().link_transforms["arm"].matrix, before)


@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
def test_stored_nonfinite_pose_rejected_by_queries_and_contacts(
    arm: Environment, value: float
) -> None:
    floating = {"float_joint": Pose.from_xyz(value, 0, 0)}
    for model in (arm.getStateSolver(), arm):
        model.setState({"arm_joint": 0.5}, floating)
        stored = model.getState().floating_joints
        assert not np.isfinite(stored["float_joint"].matrix).all()
        with pytest.raises(NonFiniteJointValueError, match="float_joint"):
            model.getState(stored)
    with pytest.raises(NonFiniteJointValueError, match="float_joint"):
        Robot(arm).contacts()


def test_finite_floating_joint_is_used(arm: Environment) -> None:
    for model in (arm, arm.getStateSolver()):
        state = model.getState({"arm_joint": 0.5}, {"float_joint": Pose.from_xyz(1, 0, 0)})
        np.testing.assert_array_equal(state.link_transforms["arm"].translation, [1.5, 0, 0])
