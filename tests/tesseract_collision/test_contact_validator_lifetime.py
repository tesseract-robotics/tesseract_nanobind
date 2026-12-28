"""A fresh scalar query must release the previous validator even without a pair."""

import gc
import weakref

import pytest

from tesseract_robotics import collision as c
from tesseract_robotics.common import Isometry3d, Translation3d
from tesseract_robotics.geometry import Sphere

from ..contact_manager_backends import ContactManager

RADIUS_M = 0.1


class _Validator(c.ContactResultValidator):
    def __init__(self, manager: ContactManager) -> None:
        super().__init__()
        self.manager = manager  # A retained validator would also keep its manager alive.
        self.called = False

    def __call__(self, result: c.ContactResult) -> bool:
        self.called = True
        return True


def _query_with_validator(manager: ContactManager) -> weakref.ReferenceType[_Validator]:
    validator = _Validator(manager)
    request = c.ContactRequest()
    request.is_valid = validator
    before = c.ContactResultMap()
    manager.contactTest(before, request)
    assert validator.called and not before.empty()
    return weakref.ref(validator)


@pytest.mark.parametrize("single", [False, True], ids=["zero", "one"])
def test_query_without_pairs_releases_unused_validator(
    contact_manager: ContactManager, single: bool
) -> None:
    if single:
        assert contact_manager.addCollisionObject("tool", 0, [Sphere(RADIUS_M)], [Isometry3d()])
        contact_manager.setActiveCollisionObjects(["tool"])
    validator = _Validator(contact_manager)
    request = c.ContactRequest()
    request.is_valid = validator
    results = c.ContactResultMap()
    contact_manager.contactTest(results, request)
    assert results.empty()
    assert not validator.called
    assert request.is_valid is validator
    unused = weakref.ref(validator)
    del request, validator
    gc.collect()
    assert unused() is None


@pytest.mark.parametrize("remove_all", [False, True], ids=["two-to-one", "two-to-zero"])
def test_query_without_pairs_releases_previous_validator(
    contact_manager: ContactManager, remove_all: bool
) -> None:
    manager = contact_manager
    sphere = Sphere(RADIUS_M)
    offset = Isometry3d(Translation3d(RADIUS_M, 0.0, 0.0))
    assert manager.addCollisionObject("tool", 0, [sphere], [offset])
    assert manager.addCollisionObject("part", 0, [sphere], [Isometry3d()])
    manager.setActiveCollisionObjects(["tool"])
    previous = _query_with_validator(manager)

    assert manager.removeCollisionObject("part")
    if remove_all:
        assert manager.removeCollisionObject("tool")
    results = c.ContactResultMap()
    manager.contactTest(results, c.ContactRequest())
    assert results.empty()
    gc.collect()
    assert previous() is None

    if remove_all:
        assert manager.addCollisionObject("tool", 0, [sphere], [offset])
    assert manager.addCollisionObject("part", 0, [sphere], [Isometry3d()])
    manager.setActiveCollisionObjects(["tool"])
    manager.contactTest(results, c.ContactRequest())
    assert not results.empty()
