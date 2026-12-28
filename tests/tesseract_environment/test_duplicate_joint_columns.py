"""Named joint columns must identify distinct physical joints."""

from collections.abc import Callable

import numpy as np
import pytest

from tesseract_robotics import environment
from tesseract_robotics.collision import CollisionCheckConfig, CollisionEvaluatorType
from tesseract_robotics.common import DuplicateJointError, Isometry3d, JointId, LinkId

from ..contact_manager_backends import activate_manager, evaluator_cases
from . import test_tesseract_environment
from .test_check_trajectory import COLLIDING_STATE, NUM_STEPS

_fresh_env: Callable[[], environment.Environment] = test_tesseract_environment._fresh_env
_floating_arm_env: Callable[[], environment.Environment] = (
    test_tesseract_environment._floating_arm_env
)


def test_batch_rejects_duplicate_names() -> None:
    env = _fresh_env()
    with pytest.raises(DuplicateJointError, match="link_transforms_batch: .*joint_a1"):
        env.link_transforms_batch(["joint_a1", "joint_a1"], [[0.2, 0.8]], ["tool0"])


def test_empty_batch_rejects_alias() -> None:
    env = _fresh_env()
    with pytest.raises(DuplicateJointError, match="link_transforms_batch: .*joint_a1"):
        env.link_transforms_batch([JointId("joint_a1"), "joint_a1"], np.empty((0, 2)), ["tool0"])


@pytest.mark.parametrize(
    ("evaluator", "manager_name"),
    evaluator_cases(CollisionEvaluatorType.DISCRETE, CollisionEvaluatorType.CONTINUOUS),
)
def test_trajectory_rejects_alias_before_moving_links(
    evaluator: CollisionEvaluatorType, manager_name: str
) -> None:
    env = _fresh_env()
    manager = activate_manager(env, manager_name)
    before = {
        link: manager.getCollisionObjectsTransform(link).matrix.copy()
        for link in manager.getCollisionObjects()
    }
    assert before
    solver = env.getStateSolver()
    ids = ("joint_a1", "joint_a2", JointId("joint_a1"))
    traj = np.array([[0.2, 0.3, 0.2], [0.4, 0.5, 0.8]])
    config = CollisionCheckConfig(type=evaluator)
    with pytest.raises(DuplicateJointError, match="checkTrajectory: .*joint_a1"):
        environment.checkTrajectory(manager, solver, ids, traj, config)
    with pytest.raises(ValueError, match="checkTrajectory: joint_ids length"):
        environment.checkTrajectory(manager, solver, ids, traj[:, :2], config)
    with pytest.raises(
        ValueError, match="checkTrajectory: unknown or non-active joint ids: missing"
    ):
        environment.checkTrajectory(
            manager, solver, ["joint_a1", "joint_a1", "missing"], traj, config
        )
    for link, pose in before.items():
        np.testing.assert_array_equal(manager.getCollisionObjectsTransform(link).matrix, pose)

    # Recreate the seven-joint self-collision using just the two moving joints, in reverse order.
    subset = ["joint_a4", "joint_a2"]
    columns = [test_tesseract_environment._IIWA_JOINTS.index(name) for name in subset]
    folded = np.linspace(np.zeros(len(subset)), COLLIDING_STATE[columns], NUM_STEPS)
    result, contacts = environment.checkTrajectory(manager, solver, subset, folded, config)
    assert [joint.name() for joint in result.joint_ids] == subset
    assert result.numContacts() > 0
    assert any(step.count() > 0 for step in contacts)


@pytest.mark.parametrize("names", [["arm_joint"], ["arm_joint", "arm_joint"]])
def test_empty_floating_id_is_rejected_before_storing_arm_position(names: list[str]) -> None:
    env = _floating_arm_env()
    offset = Isometry3d.Identity().pretranslate([0.0, 0.0, 0.25])
    env.setState({"arm_joint": -0.25}, {"float_joint": offset})
    before = env.getState()
    with pytest.raises(ValueError, match="unknown floating joint names: ''"):
        env.setState(names, np.full(len(names), 0.5), {JointId(): Isometry3d.Identity()})
    after = env.getState()
    assert after.joints == before.joints
    np.testing.assert_array_equal(
        after.floating_joints["float_joint"].matrix, before.floating_joints["float_joint"].matrix
    )


def test_default_ids_are_reported_even_when_no_joint_rows_are_requested() -> None:
    env = _fresh_env()
    with pytest.raises(ValueError, match="unknown link ids: ''"):
        env.link_transforms_batch(["joint_a1"], np.empty((0, 1)), [LinkId()])
    with pytest.raises(KeyError, match="''"):
        env.getCurrentJointValues([JointId()])
    with pytest.raises(ValueError, match="unknown joint names: ''"):
        env.getActiveLinkIds([JointId()])


def test_set_state_rejects_alias_before_mutation() -> None:
    env = _fresh_env()
    env.setState({"joint_a2": -0.5})
    before = env.getCurrentJointValues().copy()
    with pytest.raises(ValueError, match="setState: .*joint_a1.*columns 1 and 2") as exc:
        env.setState(["joint_a2", "joint_a1", JointId("joint_a1")], [0.3, 0.2, 0.8])
    assert type(exc.value) is DuplicateJointError
    np.testing.assert_array_equal(env.getCurrentJointValues(), before)


def test_link_transforms_rejects_repeated_ids() -> None:
    env = _fresh_env()
    joint = JointId("joint_a1")
    with pytest.raises(DuplicateJointError, match="getLinkTransforms: .*joint_a1"):
        env.getLinkTransforms([joint, joint], [0.2, 0.8])


def test_first_repeat_in_input_order() -> None:
    env = _fresh_env()
    ids = ["joint_a1", "joint_a2", "joint_a2", "joint_a1"]
    with pytest.raises(DuplicateJointError, match="joint_a2"):
        env.getState(ids, np.zeros(len(ids)))


def test_unknown_ids_take_priority_in_input_order() -> None:
    env = _fresh_env()
    ids = (JointId(), "joint_a1", "joint_a1", "missing_z", "missing_a")
    with pytest.raises(
        ValueError, match="unknown or non-active joint ids: '', missing_z, missing_a"
    ):
        env.getState(ids, np.zeros(len(ids)))


def test_reordered_subset_and_repeated_links() -> None:
    env = _fresh_env()
    env.setState({"joint_a2": -0.5})
    world_tool = env.getState({"joint_a1": 0.2, "joint_a3": 0.8}).link_transforms["tool0"]
    batch = env.link_transforms_batch(["joint_a3", "joint_a1"], [[0.8, 0.2]], ["tool0", "tool0"])
    np.testing.assert_array_equal(batch[0], [world_tool.matrix, world_tool.matrix])
    selected = env.getCurrentJointValues(["joint_a2", JointId("joint_a2")])
    np.testing.assert_array_equal(selected, [-0.5, -0.5])
