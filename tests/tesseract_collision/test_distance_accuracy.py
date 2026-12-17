"""Every discrete manager's distance to a flat surface is the true one, within its stated bound.

A cylinder stands above the inside of a wide table's top face, so the distance is the height of its
lowest point. FCL's was up to 7.8e-5 m too large in these scenes until the tesseract 3b03871a pin:
its GJK stopped at the first step that gained less than 1e-6 m, and one short step can come well
before the end.

The backends differ in how exact they are, and `DISTANCE_TOL_M` says by how much. The scenes are
those of tesseract's shared suite (collision_distance_accuracy_unit.hpp). FCL has no continuous
manager.
"""

import itertools

import numpy as np
import pytest

from tesseract_robotics.collision import ContactRequest, ContactResultMap, ContactTestType
from tesseract_robotics.common import CollisionMarginData, Isometry3d
from tesseract_robotics.geometry import Box, Cylinder, OcTree, Octree, OctreeSubType

from ..contact_manager_backends import (
    BULLET_DISCRETE_BVH,
    BULLET_DISCRETE_SIMPLE,
    COAL_DISCRETE_BVH,
    FCL_DISCRETE_BVH,
)

# [m] The table is TABLE_WIDTH square, with its top face at z = 0.
TABLE_WIDTH = 2.0
TABLE_HEIGHT = 0.2
# [m] Leaf size of the octree table.
LEAF = 0.1
RADIUS = 0.1
LENGTH = 0.3
# [m] Wider than any gap below, so every pose is reported.
MARGIN = 1.0
GAPS = (0.05, 0.2, 0.4)
# [rad] About the x axis.
TILTS = (0.0, 0.3, 0.8, 1.3)
# [m] Well inside the table's edges, and off its axes of symmetry.
XS = (-0.31, -0.17, 0.02, 0.11, 0.29)
YS = (-0.27, -0.08, 0.05, 0.23)


def _box_table():
    return Box(TABLE_WIDTH, TABLE_WIDTH, TABLE_HEIGHT)


def _octree_table():
    def centres(length):
        return [(i + 0.5) * LEAF - length / 2 for i in range(round(length / LEAF))]

    tree = OcTree(LEAF)
    for x, y, z in itertools.product(
        centres(TABLE_WIDTH), centres(TABLE_WIDTH), centres(TABLE_HEIGHT)
    ):
        tree.updateNode(x, y, z, True)
    return Octree(tree, OctreeSubType.BOX)


TABLES = {"box": _box_table, "octree": _octree_table}

# [m] Bound on the error of a reported distance, per manager and table.
DISTANCE_TOL_M = {
    BULLET_DISCRETE_BVH: {"box": 1e-7, "octree": 1e-6},
    BULLET_DISCRETE_SIMPLE: {"box": 1e-7, "octree": 1e-6},
    FCL_DISCRETE_BVH: {"box": 1e-7, "octree": 1e-7},
    COAL_DISCRETE_BVH: {"box": 1e-9, "octree": 1e-9},
}


def _pose(x, y, z, tilt=0.0):
    matrix = np.eye(4)
    matrix[1:3, 1:3] = [[np.cos(tilt), -np.sin(tilt)], [np.sin(tilt), np.cos(tilt)]]
    matrix[:3, 3] = [x, y, z]
    return Isometry3d(matrix)


def _distance(manager):
    result = ContactResultMap()
    manager.contactTest(result, ContactRequest(ContactTestType.CLOSEST))
    (contact,) = result.flattenCopyResults()
    return contact.distance


@pytest.mark.parametrize("table", list(TABLES))
def test_distance_of_a_cylinder_above_a_table(discrete_manager, discrete_manager_name, table):
    """Worst error over a grid of gaps, tilts and positions."""
    manager = discrete_manager
    origin = _pose(0, 0, 0)
    assert manager.addCollisionObject("table", 0, [TABLES[table]()], [origin])
    assert manager.addCollisionObject("shape", 0, [Cylinder(RADIUS, LENGTH)], [origin])
    manager.setActiveCollisionObjects(["shape"])
    manager.setCollisionMarginData(CollisionMarginData(MARGIN))
    manager.setCollisionObjectsTransform("table", _pose(0, 0, -TABLE_HEIGHT / 2))

    errors = {}
    for gap, tilt, x, y in itertools.product(GAPS, TILTS, XS, YS):
        lowest = RADIUS * np.sin(tilt) + LENGTH / 2 * np.cos(tilt)
        manager.setCollisionObjectsTransform("shape", _pose(x, y, gap + lowest, tilt))
        errors[gap, tilt, x, y] = abs(_distance(manager) - gap)
    worst = max(errors, key=errors.__getitem__)
    assert errors[worst] <= DISTANCE_TOL_M[discrete_manager_name][table], (
        f"{errors[worst]:.2e} m at (gap, tilt, x, y) = {worst}"
    )
