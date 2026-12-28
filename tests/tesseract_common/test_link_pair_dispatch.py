"""A two-character link name must stay a single name at a pair boundary."""

import pytest

from tesseract_robotics.common import AllowedCollisionMatrix, LinkId, LinkIdPair


def test_removing_a_link_preserves_the_pair_spelled_by_its_characters() -> None:
    allowed = AllowedCollisionMatrix()
    allowed.addAllowedCollision("AB", "C", "fixture")
    allowed.addAllowedCollision("AB", "D", "fixture")
    allowed.addAllowedCollision("A", "B", "adjacent")
    allowed.removeAllowedCollision("AB")
    assert allowed.getAllAllowedCollisions() == {LinkIdPair("A", "B"): "adjacent"}
    allowed.removeAllowedCollision(("B", "A"))
    assert allowed.getAllAllowedCollisions() == {}


def test_pair_construction_rejects_a_bare_name() -> None:
    name = "AA"
    with pytest.raises(TypeError):
        LinkIdPair(name)  # type: ignore[call-overload]  # ty: ignore[invalid-argument-type]
    assert LinkIdPair((LinkId(name), "B")) == LinkIdPair(name, "B")
