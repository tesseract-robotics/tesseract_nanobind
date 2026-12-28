"""Replacing a link must preserve the configured active set and the actual contact (#629)."""

import numpy as np
import pytest

from tesseract_robotics.collision import (
    CollisionObjectSpec,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
)
from tesseract_robotics.common import Isometry3d, Translation3d
from tesseract_robotics.geometry import Sphere

from ..contact_manager_backends import ContactManager

RADIUS_M = 0.5
SEPARATION_M = 0.75
# Place the old a and the active control b four diameters from the new a.
CLEAR_M = 4 * (2 * RADIUS_M)
# Allow 32 single-precision epsilons over a sphere diameter for contact arithmetic.
DEPTH_TOL_M = 32 * float(np.finfo(np.float32).eps) * (2 * RADIUS_M)


def _pose(x_m: float) -> Isometry3d:
    return Isometry3d(Translation3d(x_m, 0.0, 0.0))


def _sphere(name: str, offset_m: float) -> CollisionObjectSpec:
    return CollisionObjectSpec(name, 0, [Sphere(RADIUS_M)], [_pose(offset_m)])


def _check_scene(manager: ContactManager, active: tuple[str, ...]) -> None:
    for scene in (manager, manager.clone()):
        assert [str(link) for link in scene.getCollisionObjects()] == ["b", "c", "a"]
        results = ContactResultMap()
        scene.contactTest(results, ContactRequest(ContactTestType.ALL))
        contacts = results.flattenCopyResults()
        observed = {str(link) for link in scene.getActiveCollisionObjects()}
        if "a" in active:
            assert len(contacts) == 1, f"Expected a–c penetration with active links {observed}"
            contact = contacts[0]
            assert {str(link) for link in contact.link_ids} == {"a", "c"}
            assert contact.distance == pytest.approx(
                SEPARATION_M - 2 * RADIUS_M, rel=0, abs=DEPTH_TOL_M
            )
        else:
            assert not contacts  # a and c are both static
        assert observed == set(active)


@pytest.mark.parametrize("route", ["fresh", "scalar", "one-batch", "second-batch"])
@pytest.mark.parametrize("active", [("a", "b"), ("b",)], ids=["active", "excluded"])
@pytest.mark.parametrize("local", [False, True], ids=["link-transforms", "shape-offsets"])
def test_replacement_matches_fresh_scene(
    contact_manager: ContactManager, route: str, active: tuple[str, ...], local: bool
) -> None:
    manager = contact_manager
    manager.setActiveCollisionObjects(active)
    old = _sphere("a", -CLEAR_M)
    b = _sphere("b", CLEAR_M if local else 0.0)
    c = _sphere("c", SEPARATION_M if local else 0.0)
    replacement = _sphere("a", 0.0)
    if route == "fresh":
        assert manager.addCollisionObjects([b, c, replacement])
    elif route == "scalar":
        for spec in (old, b, c, replacement):
            assert manager.addCollisionObject(spec.id, spec.mask_id, spec.shapes, spec.shape_poses)
    elif route == "one-batch":
        assert manager.addCollisionObjects([old, b, c, replacement])
    else:
        assert route == "second-batch"
        assert manager.addCollisionObjects([old, b, c])
        assert manager.addCollisionObjects([replacement])

    if not local:
        manager.setCollisionObjectsTransform("b", _pose(CLEAR_M))
        manager.setCollisionObjectsTransform("c", _pose(SEPARATION_M))
    _check_scene(manager, active)


@pytest.mark.parametrize("bulk", [False, True], ids=["scalar", "batch"])
def test_explicit_removal_forgets_the_link(contact_manager: ContactManager, bulk: bool) -> None:
    manager = contact_manager
    manager.setActiveCollisionObjects(["a", "b"])
    assert manager.addCollisionObjects(
        [_sphere("a", -CLEAR_M), _sphere("b", CLEAR_M), _sphere("c", SEPARATION_M)]
    )
    assert manager.removeCollisionObjects(["a"]) if bulk else manager.removeCollisionObject("a")
    assert manager.addCollisionObjects([_sphere("a", 0.0)])
    _check_scene(manager, ("b",))
