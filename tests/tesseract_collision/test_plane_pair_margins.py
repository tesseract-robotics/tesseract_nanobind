"""A larger plane margin for a distant object must not hide a nearby contact.

The Coal broadphase tests whether a box overlaps a thickened plane. It must keep a
box strictly inside that slab as well as a box crossing either boundary. The narrow
phase must still use each pair's own margin (tesseract_collision_coal#58).
"""

import numpy as np
import pytest

from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    ContinuousContactManager,
)
from tesseract_robotics.common import CollisionMarginData, Isometry3d
from tesseract_robotics.geometry import Plane, Sphere
from tesseract_robotics.planning.collision import Metres

from ..contact_manager_backends import ContactManager

RADIUS = Metres(0.005)
TOOL_MARGIN = Metres(0.010)
OTHER_MARGIN = Metres(0.1)
INSIDE = Metres(0.008)
OUTSIDE = Metres(2 * TOOL_MARGIN - INSIDE)
# One tenth of the inside/outside slack distinguishes both sides of the tool margin.
GAP_TOLERANCE = Metres((TOOL_MARGIN - INSIDE) / 10)


def _place(manager: ContactManager, name: str, centre_z: Metres) -> None:
    world_from_ball = np.eye(4)
    world_from_ball[2, 3] = centre_z
    pose = Isometry3d(world_from_ball)
    if isinstance(manager, ContinuousContactManager):
        manager.setCollisionObjectsTransformCast({name: pose}, {name: pose})
    else:
        manager.setCollisionObjectsTransform(name, pose)


def test_other_pair_cannot_hide_or_create_contact(contact_manager: ContactManager) -> None:
    manager = contact_manager
    identity = Isometry3d.Identity()
    assert manager.addCollisionObject("plane", 0, [Plane(0, 0, 1, 0)], [identity])
    for name in ("tool", "other"):
        assert manager.addCollisionObject(name, 0, [Sphere(RADIUS)], [identity])
    manager.setActiveCollisionObjects(["tool", "other"])
    manager.setCollisionObjectsTransform("plane", identity)
    _place(manager, "other", Metres(2 * OTHER_MARGIN))
    _place(manager, "tool", Metres(RADIUS + INSIDE))

    def gaps() -> list[float]:
        pairs = ContactResultMap()
        manager.contactTest(pairs, ContactRequest(ContactTestType.CLOSEST))
        contacts = pairs.flattenCopyResults()
        for contact in contacts:
            assert {link.name() for link in contact.link_ids} == {"plane", "tool"}
        return [contact.distance for contact in contacts]

    margins = CollisionMarginData(0.0)
    margins.setCollisionMargin("plane", "tool", TOOL_MARGIN)
    margins.setCollisionMargin("plane", "other", TOOL_MARGIN)
    manager.setCollisionMarginData(margins)
    assert gaps() == pytest.approx([INSIDE], abs=GAP_TOLERANCE)
    manager.setCollisionMarginPair("plane", "other", OTHER_MARGIN)
    assert gaps() == pytest.approx([INSIDE], abs=GAP_TOLERANCE)
    _place(manager, "tool", Metres(RADIUS + OUTSIDE))
    assert gaps() == []
