"""A link added before any `setActiveCollisionObjects` call is active, on every manager.

tesseract's contract (`isLinkActive`, collision/core/include/tesseract/collision/common.h): an
empty active list makes every link active. A link the list does not name is static, and two
static links are never checked against each other. Coal kept every added link static until a
list was set, so two overlapping links added to a fresh Coal manager reported nothing; Bullet and
FCL report them.

The scene: two 1 m boxes overlapping by 0.5 m along x. Only that the pair is reported, and as a
penetration, is asserted: FCL reports four contacts for an ALL request and Bullet's depth for
these face-aligned boxes is 0.2887 m, not 0.5 m.
"""

from collections.abc import Callable

import numpy as np
import pytest

from tesseract_robotics.collision import (
    CollisionObjectSpec,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
)
from tesseract_robotics.common import Isometry3d, LinkId
from tesseract_robotics.geometry import Box

from ..contact_manager_backends import (
    BULLET_CAST_BVH,
    BULLET_CAST_SIMPLE,
    BULLET_DISCRETE_BVH,
    BULLET_DISCRETE_SIMPLE,
    COAL_CAST_BVH,
    COAL_DISCRETE_BVH,
    FCL_DISCRETE_BVH,
    ContactManager,
)

# Per manager: whether two links added AFTER an active list naming neither of them are checked.
# The contract says no (both are static). Bullet's managers check them: Bullet keeps the list but
# adds a new link as active without filtering it against the list, which it does only on a later
# setActiveCollisionObjects (measured on the 7473cee5 tesseract pin, macOS arm64). Set after the
# adds, the list makes both links static on every manager.
CHECKED_WHEN_LIST_PRECEDES_ADDS = {
    BULLET_DISCRETE_BVH: True,
    BULLET_DISCRETE_SIMPLE: True,
    FCL_DISCRETE_BVH: False,
    COAL_DISCRETE_BVH: False,
    BULLET_CAST_BVH: True,
    BULLET_CAST_SIMPLE: True,
    COAL_CAST_BVH: False,
}

# m: edge of both boxes
BOX_EDGE = 1.0
# m: box_b's centre along x; the boxes overlap by BOX_EDGE - BOX_OFFSET
BOX_OFFSET = 0.5
NAMES = ("box_a", "box_b")
# A link the scene does not hold: an active list naming only it makes every link static.
ABSENT = "no_such_link"


def _pose(x: float) -> Isometry3d:
    m = np.eye(4)
    m[0, 3] = x
    return Isometry3d(m)


def _box() -> Box:
    return Box(BOX_EDGE, BOX_EDGE, BOX_EDGE)


def _add_one_at_a_time(manager: ContactManager) -> None:
    for name in NAMES:
        assert manager.addCollisionObject(name, 0, [_box()], [_pose(0.0)])


def _add_in_one_batch(manager: ContactManager) -> None:
    specs = [CollisionObjectSpec(name, 0, [_box()], [_pose(0.0)]) for name in NAMES]
    assert manager.addCollisionObjects(specs)


ADDS = {"one at a time": _add_one_at_a_time, "batch": _add_in_one_batch}


def _overlapping_pair_reported(manager: ContactManager) -> bool:
    """Whether contactTest reports the two boxes, placed overlapping, as penetrating."""
    manager.setCollisionObjectsTransform("box_a", _pose(0.0))
    manager.setCollisionObjectsTransform("box_b", _pose(BOX_OFFSET))
    result = ContactResultMap()
    manager.contactTest(result, ContactRequest(ContactTestType.ALL))
    contacts = result.flattenCopyResults()
    if not contacts:
        return False
    assert {frozenset(str(link) for link in c.link_ids) for c in contacts} == {frozenset(NAMES)}
    assert all(c.distance < 0.0 for c in contacts), [c.distance for c in contacts]
    return True


@pytest.mark.parametrize("add", list(ADDS.values()), ids=list(ADDS))
def test_links_added_without_an_active_list_are_active(
    make_manager: Callable[[], ContactManager], add: Callable[[ContactManager], None]
) -> None:
    """No setActiveCollisionObjects call: every link is active and the pair is checked."""
    manager = make_manager()
    add(manager)
    assert list(manager.getActiveCollisionObjects()) == []
    assert _overlapping_pair_reported(manager)


@pytest.mark.parametrize(
    "active",
    [[], ["box_b"], list(NAMES)],
    ids=["empty list", "one named", "both named"],
)
def test_an_active_list_naming_a_link_or_none_checks_the_pair(
    make_manager: Callable[[], ContactManager], active: list[str]
) -> None:
    """An empty list keeps every link active; a list naming one link pairs it with the static other."""
    manager = make_manager()
    _add_one_at_a_time(manager)
    manager.setActiveCollisionObjects([LinkId(name) for name in active])
    assert _overlapping_pair_reported(manager)


def test_an_active_list_naming_neither_link_checks_nothing(
    make_manager: Callable[[], ContactManager],
) -> None:
    """Control: two static links are never checked, so the first test's pair can go unreported."""
    manager = make_manager()
    _add_one_at_a_time(manager)
    manager.setActiveCollisionObjects([LinkId(ABSENT)])
    assert not _overlapping_pair_reported(manager)


def test_an_active_list_set_before_the_adds(
    make_manager: Callable[[], ContactManager], manager_name: str
) -> None:
    """A list naming neither link, set before they are added: `CHECKED_WHEN_LIST_PRECEDES_ADDS`."""
    manager = make_manager()
    manager.setActiveCollisionObjects([LinkId(ABSENT)])
    _add_one_at_a_time(manager)
    assert [str(link) for link in manager.getActiveCollisionObjects()] == [ABSENT]
    checked = _overlapping_pair_reported(manager)
    assert checked == CHECKED_WHEN_LIST_PRECEDES_ADDS[manager_name]
