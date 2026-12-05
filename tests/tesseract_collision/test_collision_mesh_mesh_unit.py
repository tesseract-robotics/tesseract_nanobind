"""Upstream's collision_mesh_mesh_unit (tesseract/collision/test_suite), once per discrete manager.

Two triangle meshes of a 0.25 m sphere: one inside the other, apart, and within the contact
distance of each other along x and along y. The values and bounds are upstream's.
"""

import numpy as np
import numpy.testing as nptest

from tesseract_robotics import (
    collision as tesseract_collision,
)
from tesseract_robotics import (
    common as tesseract_common,
)
from tesseract_robotics import (
    geometry as tesseract_geometry,
)
from tesseract_robotics import (
    get_tesseract_support_path,
)

# [m] Upstream's EXPECT_NEAR bound on distances and witness points.
DISTANCE_TOL_M = 0.001
# [m] Upstream's bound on the margin a manager reports back.
MARGIN_TOL_M = 1e-5
# Upstream's isApprox precision on a shape's transform against the identity.
TRANSFORM_TOL = 1e-5
# [rad] Upstream's bound on the angle between the normal and the axis the spheres are apart on.
NORMAL_ANGLE_TOL_RAD = 0.00001
# Contacts upstream expects at least, ALL request, one sphere 0.2 m inside the other.
MIN_CONTACTS_INSIDE = 37
# [m] Contact margin of the two CLOSEST requests.
CONTACT_MARGIN_M = 0.55


def _sphere_mesh():
    (mesh,) = tesseract_geometry.createMeshFromPath(
        str(get_tesseract_support_path() / "meshes" / "sphere_p25m.ply")
    )
    assert mesh.getFaceCount() > 0
    return mesh


def _single(shape):
    shapes = tesseract_geometry.GeometriesConst()
    shapes.append(shape)
    return shapes, [tesseract_common.Isometry3d(np.eye(4))]


def addCollisionObjects(checker):
    # Add sphere to checker
    checker.addCollisionObject("sphere_link", 0, *_single(_sphere_mesh()), False)
    checker.enableCollisionObject("sphere_link")

    # Add thin box to checker which is disabled
    checker.addCollisionObject("thin_box_link", 0, *_single(tesseract_geometry.Box(0.1, 1, 1)))
    checker.disableCollisionObject("thin_box_link")

    # Add second sphere to checker
    checker.addCollisionObject("sphere1_link", 0, *_single(_sphere_mesh()))

    # Add box and remove
    checker.addCollisionObject("remove_box_link", 0, *_single(tesseract_geometry.Box(0.1, 1, 1)))
    assert len(checker.getCollisionObjects()) == 4
    assert checker.hasCollisionObject("remove_box_link")
    checker.removeCollisionObject("remove_box_link")
    assert not checker.hasCollisionObject("remove_box_link")

    # Try functions on a link that does not exist
    assert not checker.removeCollisionObject("link_does_not_exist")
    assert not checker.enableCollisionObject("link_does_not_exist")
    assert not checker.disableCollisionObject("link_does_not_exist")

    # Try to add empty Collision Object
    assert not checker.addCollisionObject("empty_link", 0, tesseract_geometry.GeometriesConst(), [])

    # Check sizes
    assert len(checker.getCollisionObjects()) == 3
    for co in checker.getCollisionObjects():
        assert len(checker.getCollisionObjectGeometries(co)) == 1
        transforms = checker.getCollisionObjectGeometriesTransforms(co)
        assert len(transforms) == 1
        nptest.assert_allclose(transforms[0].matrix, np.eye(4), atol=TRANSFORM_TOL)


def _pose(x, y, z):
    matrix = np.eye(4)
    matrix[:3, 3] = [x, y, z]
    return tesseract_common.Isometry3d(matrix)


def _contacts(checker, test_type):
    result = tesseract_collision.ContactResultMap()
    checker.contactTest(result, tesseract_collision.ContactRequest(test_type))
    return result.flattenCopyResults()


def _closest_along(checker, axis, distance, near, far):
    """The CLOSEST contact of the two spheres, apart along `axis` only, against upstream's values."""
    margin = checker.getCollisionMarginData().getMaxCollisionMargin()
    assert abs(margin - CONTACT_MARGIN_M) < MARGIN_TOL_M
    contacts = _contacts(checker, tesseract_collision.ContactTestType.CLOSEST)
    assert len(contacts) > 0
    contact = contacts[0]
    assert abs(contact.distance - distance) < DISTANCE_TOL_M

    first, second, sign = 0, 1, 1.0
    if contact.link_ids[0] != "sphere_link":
        first, second, sign = 1, 0, -1.0
    points = contact.nearest_points
    assert abs(points[first][axis] - near) < DISTANCE_TOL_M
    assert abs(points[second][axis] - far) < DISTANCE_TOL_M
    for other in {0, 1, 2} - {axis}:
        assert abs(points[0][other] - points[1][other]) < DISTANCE_TOL_M
    along = (sign * np.asarray(contact.normal))[axis]
    assert along > 0.0
    assert abs(np.arccos(min(along, 1.0))) < NORMAL_ANGLE_TOL_RAD


def run_test(checker):
    # Add collision objects
    addCollisionObjects(checker)

    # Call it again to test adding same object
    addCollisionObjects(checker)

    active = ["sphere_link", "sphere1_link"]
    checker.setActiveCollisionObjects(active)
    assert {link.name() for link in checker.getActiveCollisionObjects()} == set(active)

    assert checker.getContactAllowedValidator() is None

    checker.setDefaultCollisionMargin(0)
    assert abs(checker.getCollisionMarginData().getMaxCollisionMargin()) < MARGIN_TOL_M

    # Test when object is inside another
    checker.setCollisionObjectsTransform(
        {"sphere_link": _pose(0, 0, 0), "sphere1_link": _pose(0.2, 0, 0)}
    )
    inside = _contacts(checker, tesseract_collision.ContactTestType.ALL)
    assert len(inside) >= MIN_CONTACTS_INSIDE

    # Test object is out side the contact distance
    checker.setCollisionObjectsTransform(
        {"sphere_link": _pose(0, 0, 0), "sphere1_link": _pose(1, 0, 0)}
    )
    assert len(_contacts(checker, tesseract_collision.ContactTestType.ALL)) == 0

    # Test object inside the contact distance (Closest Feature Edge to Edge)
    checker.setCollisionMarginData(tesseract_common.CollisionMarginData(CONTACT_MARGIN_M))
    _closest_along(checker, axis=0, distance=0.52448, near=0.23776, far=0.76224)

    # Test object inside the contact distance (Closest Feature Vertex to Vertex)
    # Use different method for setting transforms
    checker.setCollisionObjectsTransform("sphere1_link", _pose(0, 1, 0))
    checker.setCollisionMarginData(tesseract_common.CollisionMarginData(CONTACT_MARGIN_M))
    _closest_along(checker, axis=1, distance=0.5, near=0.25, far=0.75)


def test_mesh_mesh(discrete_manager):
    run_test(discrete_manager)
