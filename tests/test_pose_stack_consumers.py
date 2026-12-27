"""The other native modules must raise common.NotRotationError before using a pose."""

from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics import collision, get_tesseract_resource_path, get_tesseract_support_path
from tesseract_robotics.common import GeneralResourceLocator, Isometry3d, NotRotationError
from tesseract_robotics.environment import Environment
from tesseract_robotics.geometry import Sphere

from .contact_manager_backends import ContactManager

RADIUS_M = 0.1


def _add_probe(manager: ContactManager) -> None:
    for name in ("probe", "obstacle"):
        assert manager.addCollisionObject(name, 0, [Sphere(RADIUS_M)], [Isometry3d()])
    manager.setActiveCollisionObjects(["probe"])


def test_reflection_prevents_all_object_moves(contact_manager: ContactManager) -> None:
    ids = ["first", "second"]
    for name in ids:
        assert contact_manager.addCollisionObject(name, 0, [Sphere(RADIUS_M)], [Isometry3d()])
    poses = np.tile(np.eye(4), (2, 1, 1))
    poses[0, 0, 3] = 0.1
    poses[1, 0, 0] = -1.0
    with pytest.raises(NotRotationError, match=r"transforms\[1\].*determinant"):
        contact_manager.setCollisionObjectsTransform(ids, poses)
    for name in ids:
        np.testing.assert_array_equal(
            contact_manager.getCollisionObjectsTransform(name).matrix, np.eye(4)
        )


def test_discrete_queries_reject_reflection(
    discrete_manager: collision.DiscreteContactManager,
) -> None:
    _add_probe(discrete_manager)
    poses = np.tile(np.eye(4), (3, 1, 1, 1))
    poses[:, 0, 0, 3] = RADIUS_M
    handle = collision.ContactTestEach(discrete_manager, threads=1)
    for query in (discrete_manager.contactTest_each, handle.run):
        query(["probe"], poses, collision.ContactRequest())
        poses[2, 0, 1, 1] = -1.0
        with pytest.raises(NotRotationError, match=r"transforms\[2, 0\].*determinant"):
            query(["probe"], poses, collision.ContactRequest())
        poses[2, 0, 1, 1] = 1.0


def test_sweep_rejects_either_reflected_endpoint(
    continuous_manager: collision.ContinuousContactManager,
) -> None:
    _add_probe(continuous_manager)
    starts = np.tile(np.eye(4), (3, 1, 1, 1))
    starts[:, 0, 0, 3] = RADIUS_M
    ends = starts.copy()
    ends[:, 0, 0, 3] = 3 * RADIUS_M
    continuous_manager.contactTest_each(["probe"], starts, ends, collision.ContactRequest())
    for field, poses in (("starts", starts), ("ends", ends)):
        poses[1, 0, 2, 2] = -1.0
        with pytest.raises(NotRotationError, match=rf"{field}\[1, 0\].*determinant"):
            continuous_manager.contactTest_each(["probe"], starts, ends, collision.ContactRequest())
        poses[1, 0, 2, 2] = 1.0


def test_ik_rejects_reflection_for_both_seed_forms() -> None:
    env = Environment()
    urdf = Path(get_tesseract_support_path()) / "urdf"
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    assert env.init(urdf / "abb_irb2400.urdf", urdf / "abb_irb2400.srdf", locator)
    group = env.getKinematicGroup("manipulator")
    poses = np.tile(np.eye(4), (3, 1, 1))
    poses[1, 2, 2] = -1.0
    for seed in (np.zeros(group.numJoints()), np.zeros((len(poses), group.numJoints()))):
        with pytest.raises(NotRotationError, match=r"tip_link_poses\[1\].*determinant"):
            group.calcInvKin_each(poses, "base_link", "tool0", seed)
