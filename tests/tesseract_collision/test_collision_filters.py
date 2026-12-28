"""Link activity, candidate pairs and contact policy in collision core (#634)."""

import pytest

from tesseract_robotics import collision
from tesseract_robotics.common import (
    ACMContactAllowedValidator,
    AllowedCollisionMatrix,
    ContactAllowedValidator,
    Isometry3d,
    LinkId,
    LinkIdPair,
    Translation3d,
)
from tesseract_robotics.geometry import Sphere

from ..contact_manager_backends import ContactManager


def _allow_bc() -> ContactAllowedValidator:
    return ACMContactAllowedValidator(AllowedCollisionMatrix({("B", "C"): "adjacent"}))


def test_link_activity() -> None:
    assert collision.isLinkActive(active=set(), id="C")
    assert collision.isLinkActive({"A", "B"}, LinkId("B"))
    assert not collision.isLinkActive({LinkId("A"), LinkId("B")}, "C")
    with pytest.raises(TypeError):
        collision.isLinkActive("AB", "A")  # type: ignore[arg-type]  # ty: ignore[invalid-argument-type]


def test_collision_object_pairs() -> None:
    assert collision.getCollisionObjectPairs([], ["C", "D"]) == []
    pairs = collision.getCollisionObjectPairs(active_links=["A", "B"], static_links=["C", "D"])
    filtered = collision.getCollisionObjectPairs(
        [LinkId("A"), LinkId("B")], [LinkId("C"), LinkId("D")], validator=_allow_bc()
    )
    bc = LinkIdPair("B", "C")
    assert pairs == [
        LinkIdPair("A", "B"),
        LinkIdPair("A", "C"),
        LinkIdPair("A", "D"),
        bc,
        LinkIdPair("B", "D"),
    ]
    assert filtered == [pair for pair in pairs if pair != bc]
    assert collision.getCollisionObjectPairs(["C", "B"], [], _allow_bc()) == []


def test_candidate_lists_cannot_be_a_single_link_name() -> None:
    class LinkName(str):
        pass

    name = LinkName("AB")
    with pytest.raises(TypeError, match="getCollisionObjectPairs"):
        collision.getCollisionObjectPairs(name, ["C"])
    with pytest.raises(TypeError, match="getCollisionObjectPairs"):
        collision.getCollisionObjectPairs(["C"], name)
    assert collision.getCollisionObjectPairs([name], ["C"]) == [LinkIdPair(name, "C")]


def test_contact_allowed_overloads() -> None:
    bc = LinkIdPair("B", "C")
    assert not collision.isContactAllowed(bc)
    assert not collision.isContactAllowed("B", "C")

    validator = _allow_bc()
    assert collision.isContactAllowed(pair=bc, validator=validator, verbose=True)
    assert collision.isContactAllowed(("C", "B"), validator)
    assert collision.isContactAllowed((LinkId("C"), "B"), validator)
    assert collision.isContactAllowed("B", "C", validator)
    assert collision.isContactAllowed(
        id1=LinkId("C"), id2=LinkId("B"), validator=validator, verbose=True
    )


def test_link_name_is_not_a_pair() -> None:
    with pytest.raises(TypeError):
        collision.isContactAllowed("AA", None)  # type: ignore[call-overload]  # ty: ignore[no-matching-overload]
    assert not collision.isContactAllowed("AA", "BB", None)
    assert collision.isContactAllowed(("A", "A"), None)


def test_candidates_preserve_native_order_and_multiplicity() -> None:
    # Deliberately overlapping input lists. Enumeration consults the validator
    # directly, while isContactAllowed also handles self-contact.
    empty = ACMContactAllowedValidator(AllowedCollisionMatrix())
    pairs = collision.getCollisionObjectPairs(["B", LinkId("A")], ["C", "B"], empty)
    assert [pair.orderedNameView() for pair in pairs] == [
        ("A", "B"),
        ("B", "C"),
        ("B", "B"),
        ("A", "C"),
        ("A", "B"),
    ]
    assert not empty(pairs[2])
    assert collision.isContactAllowed(pairs[2], empty)


def test_self_contact_needs_no_matrix_entry() -> None:
    self_pair = LinkIdPair("B", "B")
    empty = ACMContactAllowedValidator(AllowedCollisionMatrix())
    assert not empty(self_pair)
    assert collision.isContactAllowed(self_pair)
    assert collision.isContactAllowed("B", "B")
    for validator in (None, empty, _allow_bc()):
        assert collision.isContactAllowed(self_pair, validator)
        assert collision.isContactAllowed("B", LinkId("B"), validator)
        assert not collision.isContactAllowed(("B", "D"), validator)
        assert not collision.isContactAllowed("B", "D", validator)


def _contacts(manager: ContactManager) -> set[LinkIdPair]:
    results = collision.ContactResultMap()
    manager.contactTest(results, collision.ContactRequest(collision.ContactTestType.ALL))
    contacts = results.flattenCopyResults()
    pairs = set()
    for i in range(len(contacts)):
        contact = contacts[i]
        assert contact.distance < 0.0
        pairs.add(LinkIdPair(*contact.link_ids))
    return pairs


def test_candidates_and_sphere_contacts(contact_manager: ContactManager) -> None:
    manager = contact_manager
    # Neighbours overlap along world X. C and D are both static, and B and D are separated.
    radius_m, spacing_m = 0.5, 0.75
    for i, name in enumerate(("B", "C", "D")):
        assert manager.addCollisionObject(name, 0, [Sphere(radius_m)], [Isometry3d()])
        manager.setCollisionObjectsTransform(
            name, Isometry3d(Translation3d(i * spacing_m, 0.0, 0.0))
        )
    manager.setActiveCollisionObjects(["B"])
    bc, bd = LinkIdPair("B", "C"), LinkIdPair("B", "D")
    assert _contacts(manager) == {bc}

    active = manager.getActiveCollisionObjects()
    assert collision.isLinkActive(active, "B")
    assert not collision.isLinkActive(active, "C")
    static = ["C", "D"]
    assert collision.getCollisionObjectPairs(list(active), static, None) == [bc, bd]

    manager.setContactAllowedValidator(_allow_bc())
    validator = manager.getContactAllowedValidator()
    assert collision.isContactAllowed(bc, validator)
    assert collision.getCollisionObjectPairs(list(active), static, validator) == [bd]
    assert not _contacts(manager)

    # Bring D into contact with B while B still overlaps C under the same policy.
    manager.setCollisionObjectsTransform("D", Isometry3d(Translation3d(-spacing_m, 0.0, 0.0)))
    assert _contacts(manager) == {bd}
