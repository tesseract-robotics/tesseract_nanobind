"""addCollisionObject takes the `LinkId` its C++ signature names; `str` converts implicitly."""

import pytest

from tesseract_robotics.common import LinkId

from .test_contact_manager_config import _box


@pytest.mark.parametrize("object_id", [LinkId("box"), "box"], ids=["LinkId", "str"])
def test_add_collision_object_takes_a_link_id(contact_manager, object_id):
    shapes, poses = _box()
    assert contact_manager.addCollisionObject(object_id, 0, shapes, poses)
    assert contact_manager.hasCollisionObject(LinkId("box"))
