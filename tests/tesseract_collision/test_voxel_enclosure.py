"""A voxel's outer sphere must cover the corners, for points and stationary casts."""

from itertools import product

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    ContinuousContactManager,
)
from tesseract_robotics.common import CollisionMarginData, Isometry3d
from tesseract_robotics.geometry import OcTree, Octree, OctreeSubType, Sphere
from tesseract_robotics.planning.collision import Metres

from ..contact_manager_backends import ContactManager

# The shipped two-metre cube consists of eight one-metre occupied leaves.
LEAF = Metres(1.0)
PROBE_RADIUS = Metres(LEAF / 10)
# One percent of the probe radius resolves a missed corner or an oversized sphere.
DEPTH_TOLERANCE = Metres(PROBE_RADIUS / 100)


@pytest.mark.parametrize("kind", [OctreeSubType.SPHERE_INSIDE, OctreeSubType.SPHERE_OUTSIDE])
def test_voxel_corner_enclosure(contact_manager: ContactManager, kind: OctreeSubType) -> None:
    manager = contact_manager
    data = get_tesseract_support_path() / "meshes" / "box_2m.bt"
    identity = Isometry3d.Identity()
    assert manager.addCollisionObject("leaves", 0, [Octree(OcTree(str(data)), kind)], [identity])
    assert manager.addCollisionObject("probe", 0, [Sphere(PROBE_RADIUS)], [identity])
    manager.setActiveCollisionObjects(["probe"])
    manager.setCollisionObjectsTransform("leaves", identity)
    manager.setCollisionMarginData(CollisionMarginData(0.0))

    def distances(point: NDArray[np.float64]) -> list[float]:
        matrix = np.eye(4)
        matrix[:3, 3] = point
        pose = Isometry3d(matrix)
        if isinstance(manager, ContinuousContactManager):
            manager.setCollisionObjectsTransformCast({"probe": pose}, {"probe": pose})
        else:
            manager.setCollisionObjectsTransform("probe", pose)
        pairs = ContactResultMap()
        manager.contactTest(pairs, ContactRequest(ContactTestType.CLOSEST))
        return [c.distance for c in pairs.flattenCopyResults()]

    for signs in product((-1, 1), repeat=3):
        corner = LEAF * np.array(signs)
        if kind == OctreeSubType.SPHERE_OUTSIDE:
            # At the corner the probe centre lies on the leaf sphere itself.
            assert distances(corner) == pytest.approx([-PROBE_RADIUS], abs=DEPTH_TOLERANCE)
        else:
            assert distances(corner) == []
        # Move the probe radially so its nearest point clears that corner by one radius.
        assert distances(corner + 2 * PROBE_RADIUS * corner / np.linalg.norm(corner)) == []
