"""The thread-local narrowphase counters (narrowphase_stats.h) through the binding.

The unit is one narrowphase call on one primitive against one mesh triangle (`leaf_tests`), or on
two primitives (`primitive_tests`). Bullet wraps a mesh link as a compound of one triangle shape
per face and a single shape at an identity origin as that shape alone, so a box link against an
n-triangle mesh link is dispatched by the compound algorithm once per triangle whose child box
passes, and counts one leaf test per such triangle. Coal counts one leaf test per triangle its BVH
traversal reaches. FCL's manager is not instrumented and counts nothing.
"""

import threading

import numpy as np

from tesseract_robotics import (
    collision as tesseract_collision,
)
from tesseract_robotics import (
    common as tesseract_common,
)
from tesseract_robotics import (
    geometry as tesseract_geometry,
)

from ..contact_manager_backends import (
    BULLET_DISCRETE_BVH,
    BULLET_DISCRETE_SIMPLE,
    COAL_DISCRETE_BVH,
    FCL_DISCRETE_BVH,
)

# [m] Edge of the cube at the origin; its top face is at BOX_SIZE / 2.
BOX_SIZE = 0.2
# [m] Height of the triangle's plane: 50 mm above the cube's top face.
TRIANGLE_Z = BOX_SIZE / 2 + 0.05
# [m] Contact margin: twice the 50 mm gap, so the pair is well inside it and its box test passes.
MARGIN = 0.1
# [m] Half-extent of the triangle in x and y: it covers the cube's top face (0.1 m half-extent).
TRIANGLE_HALF = 0.5
# One face: [count, i0, i1, i2].
TRIANGLE_FACES = np.array([3, 0, 1, 2], dtype=np.int32)
# Primitives on the box link, triangles on the mesh link: the expected leaf count is their product.
BOX_PRIMITIVES = 1
MESH_TRIANGLES = 1
# Leaf tests one contact test of the cube against the triangle counts, per discrete manager.
LEAF_TESTS = {
    BULLET_DISCRETE_BVH: BOX_PRIMITIVES * MESH_TRIANGLES,
    BULLET_DISCRETE_SIMPLE: BOX_PRIMITIVES * MESH_TRIANGLES,
    COAL_DISCRETE_BVH: BOX_PRIMITIVES * MESH_TRIANGLES,
    FCL_DISCRETE_BVH: 0,
}


def _single_shape(geometry):
    shapes = tesseract_geometry.GeometriesConst()
    shapes.append(geometry)
    poses = [tesseract_common.Isometry3d(np.eye(4))]
    return shapes, poses


def _box_against_one_triangle(checker):
    """A cube (active) 50 mm below a one-triangle mesh (static), inside the margin."""
    triangle = [
        np.array([-TRIANGLE_HALF, -TRIANGLE_HALF, TRIANGLE_Z]),
        np.array([TRIANGLE_HALF, -TRIANGLE_HALF, TRIANGLE_Z]),
        np.array([0.0, TRIANGLE_HALF, TRIANGLE_Z]),
    ]
    mesh = tesseract_geometry.Mesh(triangle, TRIANGLE_FACES)
    assert mesh.getFaceCount() == MESH_TRIANGLES
    assert checker.addCollisionObject(
        "box_link", 0, *_single_shape(tesseract_geometry.Box(BOX_SIZE, BOX_SIZE, BOX_SIZE))
    )
    assert checker.addCollisionObject("mesh_link", 0, *_single_shape(mesh))
    checker.setActiveCollisionObjects(["box_link"])
    checker.setCollisionMarginData(tesseract_common.CollisionMarginData(MARGIN))
    checker.setCollisionObjectsTransform(
        {
            "box_link": tesseract_common.Isometry3d(np.eye(4)),
            "mesh_link": tesseract_common.Isometry3d(np.eye(4)),
        }
    )


def _contact_test(checker):
    result = tesseract_collision.ContactResultMap()
    checker.contactTest(
        result, tesseract_collision.ContactRequest(tesseract_collision.ContactTestType.ALL)
    )
    assert result.count() == 1, "the cube and the triangle must be one pair inside the margin"


def _assert_zero(stats):
    assert (stats.leaf_tests, stats.primitive_tests, stats.box_tests) == (0, 0, 0)


def test_reset_zeroes_every_counter(discrete_manager, discrete_manager_name):
    _box_against_one_triangle(discrete_manager)
    _contact_test(discrete_manager)
    # The totals are never reset implicitly, so this thread holds at least this query's count.
    counted = tesseract_collision.narrowphaseStats().leaf_tests
    assert counted >= LEAF_TESTS[discrete_manager_name]
    tesseract_collision.resetNarrowphaseStats()
    _assert_zero(tesseract_collision.narrowphaseStats())


def test_counters_are_read_only():
    stats = tesseract_collision.narrowphaseStats()
    for field in ("leaf_tests", "primitive_tests", "box_tests"):
        try:
            setattr(stats, field, 1)
        except AttributeError:
            continue
        raise AssertionError(f"NarrowphaseStats.{field} is writable")


def test_box_against_one_triangle_counts_the_backends_leaf_tests(
    discrete_manager, discrete_manager_name
):
    _box_against_one_triangle(discrete_manager)
    tesseract_collision.resetNarrowphaseStats()
    _contact_test(discrete_manager)
    stats = tesseract_collision.narrowphaseStats()
    assert stats.leaf_tests == LEAF_TESTS[discrete_manager_name]
    assert stats.primitive_tests == 0


def test_counters_are_per_thread(discrete_manager, discrete_manager_name):
    checker = discrete_manager
    _box_against_one_triangle(checker)
    tesseract_collision.resetNarrowphaseStats()
    _contact_test(checker)
    expected = LEAF_TESTS[discrete_manager_name]
    seen: dict[str, tesseract_collision.NarrowphaseStats] = {}
    failures: list[BaseException] = []

    def worker(manager):
        try:
            seen["fresh"] = tesseract_collision.narrowphaseStats()
            tesseract_collision.resetNarrowphaseStats()
            _contact_test(manager)
            seen["after_check"] = tesseract_collision.narrowphaseStats()
        except BaseException as error:  # re-raised on the main thread below
            failures.append(error)

    thread = threading.Thread(target=worker, args=(checker,))
    thread.start()
    thread.join()
    if failures:
        raise failures[0]
    # A new thread starts at zero; the main thread's check is not visible to it.
    _assert_zero(seen["fresh"])
    assert seen["after_check"].leaf_tests == expected
    # The worker's reset and check left the main thread's totals as they were.
    assert tesseract_collision.narrowphaseStats().leaf_tests == expected
