"""Upstream's unit scenes for the geometry types the shared tests did not use, on every manager.

#486: every geometry type the bindings expose runs on every manager of the matrix.

Ports of the tesseract collision test suite at the pinned commits (dependencies.rosinstall):
`tesseract` c2c50332 (T below: tesseract/collision/test_suite/include/tesseract/collision/
test_suite) and `tesseract_collision_coal` b8b96d21 (C below: the same path in that repository),
with their shapes, poses and bounds. Upstream runs a scene only on the managers its .cpp names;
here every scene runs on every manager of its kind, and every manager gives upstream's expected
value (since the tesseract and Coal fixes of #491-#494). What a manager does with each type in
general is the table in test_geometry_types_backends.py.
"""

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    ContinuousCollisionType,
    ContinuousContactManager,
    makeConvexMesh,
)
from tesseract_robotics.common import CollisionMarginData, Isometry3d
from tesseract_robotics.geometry import (
    Box,
    Cylinder,
    OcTree,
    Octree,
    OctreeSubType,
    Sphere,
    createDiscreteSignedDistanceField,
    createMeshFromPath,
)

MESHES = get_tesseract_support_path() / "meshes"
# [m] Upstream's EXPECT_NEAR bound on distances, witness points and normals (T/
# collision_box_cylinder_unit.hpp:160-180).
POINT_TOL_M = 0.001
# [m] Upstream's bound on the box-cylinder penetration (T/collision_box_cylinder_unit.hpp:156).
CYLINDER_DEPTH_TOL_M = 0.0001
# [rad] Upstream's bound on the angle between a convex hull's normal and x
# (T/collision_box_sphere_unit.hpp:290).
NORMAL_ANGLE_TOL_RAD = 0.00001
# [m] Upstream's bound on a sphere field's distance (tesseract/collision/test/
# collision_signed_distance_field_unit.cpp:116) and on its normal's components (:123-125).
SDF_DISTANCE_TOL_M = 0.02
SDF_NORMAL_TOL = 0.05
# Bound on the norm of a reported normal (collision_signed_distance_field_unit.cpp:122).
UNIT_NORM_TOL = 1e-3

# [m] T/collision_octomap_sphere_unit.hpp:91-137's bound on the CLOSEST distance, for the sphere
# and for the convex hull of the sphere mesh: tesseract/collision/test/
# collision_octomap_sphere_unit.cpp's for every manager, FCL's included since its per-leaf octree
# contacts (the tesseract pin of #492's FCL part; before, upstream bounded FCL at 0.16).
OCTOMAP_SPHERE_TOL_M = 0.001
OCTOMAP_HULL_TOL_M = 0.02
# Contacts of T/collision_octomap_mesh_unit.hpp:75-139 (the 2 m octree cube against the 4 m plane
# mesh through its middle, ALL), on every manager; tesseract's unit runs FCL on it again since its
# per-leaf octree contacts (FCL reported 1 contact, then 1936 with #493's fix).
OCTOMAP_MESH_CONTACTS = 2712
# [m] The nearest leaf centres are 2 * 1.1 - 1 apart. The inner sphere ends at a
# face and the outer sphere reaches a corner. An offset by one leaf in y or z
# also falls inside the fixture's 0.25 m margin.
BOX_PAIR = (OctreeSubType.BOX, OctreeSubType.BOX)
SPHERE_PAIR = (OctreeSubType.SPHERE_OUTSIDE, OctreeSubType.SPHERE_INSIDE)
OCTOMAP_OFFSET_M = 1.1
LEAF_M = 1.0
ALIGNED_M = 2 * OCTOMAP_OFFSET_M - LEAF_M
RADII_M = LEAF_M / 2 + np.linalg.norm(np.full(3, LEAF_M / 2))
ALIGNED_GAP_M = ALIGNED_M - RADII_M
STAGGERED_GAP_M = np.hypot(ALIGNED_M, LEAF_M) - RADII_M
OCTOMAP_PAIR_DISTANCE_M = {BOX_PAIR: 0.2, SPHERE_PAIR: ALIGNED_GAP_M}
# [m] The cast octree's sweep along y (C/collision_octomap_octomap_unit.hpp:139-142).
OCTOMAP_SWEEP_M = 2.0
TEST_TYPES = (ContactTestType.FIRST, ContactTestType.CLOSEST, ContactTestType.ALL)


def _pose(x=0.0, y=0.0, z=0.0):
    matrix = np.eye(4)
    matrix[:3, 3] = [x, y, z]
    return Isometry3d(matrix)


def _contacts(checker, test_type=ContactTestType.CLOSEST):
    result = ContactResultMap()
    checker.contactTest(result, ContactRequest(test_type))
    return list(result.flattenCopyResults())


def _sphere_hull():
    return makeConvexMesh(createMeshFromPath(str(MESHES / "sphere_p25m.ply"))[0])


def _octree(name, sub_type=OctreeSubType.BOX):
    return Octree(OcTree(str(MESHES / name)), sub_type)


def _add(checker, name, shape, pose=None):
    checker.addCollisionObject(name, 0, [shape], [pose or _pose()])


def _along_x(contact, first_link, near, far, *, angle_only=False):
    """The witness points on x of `first_link` and the other link, and the normal along +x."""
    first, second, sign = 0, 1, 1.0
    if contact.link_ids[0] != first_link:
        first, second, sign = 1, 0, -1.0
    points = contact.nearest_points
    for axis in (1, 2):
        assert abs(points[0][axis] - points[1][axis]) <= POINT_TOL_M
    if contact.single_contact_point:
        assert abs(points[0][0] - points[1][0]) <= POINT_TOL_M
        assert min(abs(points[0][0] - near), abs(points[0][0] - far)) <= POINT_TOL_M
    else:
        assert abs(points[first][0] - near) <= POINT_TOL_M
        assert abs(points[second][0] - far) <= POINT_TOL_M
    normal = sign * np.asarray(contact.normal)
    if angle_only:
        assert normal[0] > 0.0
        assert abs(np.arccos(min(normal[0], 1.0))) < NORMAL_ANGLE_TOL_RAD
    else:
        np.testing.assert_allclose(normal, [1.0, 0.0, 0.0], atol=POINT_TOL_M)


def _box_against(checker, link, shape):
    _add(checker, "box_link", Box(1, 1, 1))
    _add(checker, link, shape)
    checker.setActiveCollisionObjects(["box_link", link])


def test_box_cylinder(discrete_manager):
    """T/collision_box_cylinder_unit.hpp:110-221: a unit box and a 0.25 m cylinder along x."""
    checker = discrete_manager
    _box_against(checker, "cylinder_link", Cylinder(0.25, 0.25))
    checker.setCollisionMarginData(CollisionMarginData(0.1))
    checker.setCollisionObjectsTransform({"box_link": _pose(), "cylinder_link": _pose(0.2)})
    (contact,) = _contacts(checker)
    assert abs(contact.distance - -0.55) <= CYLINDER_DEPTH_TOL_M
    _along_x(contact, "box_link", 0.5, -0.05)

    checker.setCollisionObjectsTransform(["cylinder_link"], [_pose(1)])
    assert _contacts(checker) == []

    checker.setCollisionMarginData(CollisionMarginData(0.251))
    (contact,) = _contacts(checker)
    assert abs(contact.distance - 0.25) <= POINT_TOL_M
    _along_x(contact, "box_link", 0.5, 0.75)


def test_box_convex_hull(discrete_manager):
    """T/collision_box_sphere_unit.hpp:249-349: a unit box and the sphere mesh's convex hull."""
    checker = discrete_manager
    _box_against(checker, "sphere_link", _sphere_hull())
    checker.setDefaultCollisionMargin(0.1)
    checker.setCollisionObjectsTransform({"box_link": _pose(), "sphere_link": _pose(0.2)})
    (contact,) = _contacts(checker)
    assert abs(contact.distance - -0.53776) <= POINT_TOL_M
    _along_x(contact, "box_link", 0.5, -0.03776, angle_only=True)

    checker.setCollisionObjectsTransform({"box_link": _pose(), "sphere_link": _pose(1)})
    assert _contacts(checker) == []

    checker.setCollisionMarginData(CollisionMarginData(0.27))
    (contact,) = _contacts(checker)
    assert abs(contact.distance - 0.26224) <= POINT_TOL_M
    _along_x(contact, "box_link", 0.5, 0.76224, angle_only=True)


@pytest.mark.parametrize("hull", [False, True], ids=["sphere", "convex_hull"])
def test_octomap_sphere(discrete_manager, hull):
    """T/collision_octomap_sphere_unit.hpp:24-152: the monkey octree and a 0.25 m sphere at z=1."""
    checker = discrete_manager
    tol = OCTOMAP_HULL_TOL_M if hull else OCTOMAP_SPHERE_TOL_M
    _add(checker, "octomap_link", _octree("blender_monkey.bt"))
    _add(checker, "sphere_link", _sphere_hull() if hull else Sphere(0.25))
    checker.setActiveCollisionObjects(["octomap_link", "sphere_link"])
    checker.setDefaultCollisionMargin(0.1)
    checker.setCollisionObjectsTransform({"octomap_link": _pose(), "sphere_link": _pose(0, 0, 1)})
    for test_type in TEST_TYPES:
        contacts = _contacts(checker, test_type)
        assert contacts
        if test_type is ContactTestType.CLOSEST:
            assert len(contacts) == 1
            assert abs(contacts[0].distance - -0.25) <= tol
        else:
            assert len(contacts) == 1 or test_type is ContactTestType.ALL
            assert contacts[0].distance < 0.1


def test_octomap_mesh(discrete_manager):
    """T/collision_octomap_mesh_unit.hpp:24-139: the box_2m octree cut by the plane_4m mesh."""
    checker = discrete_manager
    _add(checker, "octomap_link", _octree("box_2m.bt"))
    plane = createMeshFromPath(str(MESHES / "plane_4m.stl"), [1, 1, 1], True)[0]
    _add(checker, "plane_link", plane)
    checker.setActiveCollisionObjects(["octomap_link", "plane_link"])
    checker.setCollisionMarginData(CollisionMarginData(0.5))
    checker.setCollisionMarginPair("octomap_link", "plane_link", 0.1)
    checker.setCollisionObjectsTransform({"octomap_link": _pose(), "plane_link": _pose()})
    contacts = _contacts(checker, ContactTestType.ALL)
    assert len(contacts) == OCTOMAP_MESH_CONTACTS


def _octomap_pair(checker, sub_types):
    _add(checker, "octomap1_link", _octree("box_2m.bt", sub_types[0]), _pose(OCTOMAP_OFFSET_M))
    _add(checker, "octomap2_link", _octree("box_2m.bt", sub_types[1]), _pose(-OCTOMAP_OFFSET_M))
    checker.setCollisionMarginData(CollisionMarginData(0.25))


def _check_pair(checker, sub_types):
    expected = OCTOMAP_PAIR_DISTANCE_M[sub_types]
    for test_type in TEST_TYPES:
        contacts = _contacts(checker, test_type)
        assert contacts
        if sub_types == SPHERE_PAIR and test_type == ContactTestType.ALL:
            # Four opposing pairs. The y sweep reaches the other four y combinations.
            aligned = 8 if isinstance(checker, ContinuousContactManager) else 4
            np.testing.assert_allclose(
                sorted(contact.distance for contact in contacts),
                [ALIGNED_GAP_M] * aligned + [STAGGERED_GAP_M] * 8,
                atol=POINT_TOL_M,
                rtol=0,
            )
        elif sub_types == SPHERE_PAIR and test_type == ContactTestType.FIRST:
            # Traversal order can select either kind of pair.
            (first,) = contacts
            assert (
                min(abs(first.distance - d) for d in (ALIGNED_GAP_M, STAGGERED_GAP_M))
                <= POINT_TOL_M
            )
        else:
            for contact in contacts:
                assert abs(contact.distance - expected) <= POINT_TOL_M


@pytest.mark.parametrize("sub_types", [BOX_PAIR, SPHERE_PAIR], ids=["box", "sphere"])
def test_octomap_octomap_discrete(make_discrete_manager, sub_types):
    """C/collision_octomap_octomap_unit.hpp:78-111, 174-191, and on the manager's clone."""
    checker = make_discrete_manager()
    _octomap_pair(checker, sub_types)
    checker.setActiveCollisionObjects(["octomap1_link", "octomap2_link"])
    checker.setCollisionObjectsTransform({"octomap1_link": _pose(), "octomap2_link": _pose()})
    _check_pair(checker, sub_types)
    _check_pair(checker.clone(), sub_types)


@pytest.mark.parametrize("sub_types", [BOX_PAIR, SPHERE_PAIR], ids=["box", "sphere"])
def test_octomap_octomap_cast(make_continuous_manager, sub_types):
    """C/collision_octomap_octomap_unit.hpp:113-172: octomap1 swept across octomap2 along y."""
    checker = make_continuous_manager()
    _octomap_pair(checker, sub_types)
    # Upstream sets the active links and poses again on the clone before checking it.
    for target in (checker, checker.clone()):
        target.setActiveCollisionObjects(["octomap1_link"])
        target.setCollisionObjectsTransform({"octomap2_link": _pose()})
        target.setCollisionObjectsTransformCast(
            "octomap1_link", _pose(0, -OCTOMAP_SWEEP_M), _pose(0, OCTOMAP_SWEEP_M)
        )
        _check_pair(target, sub_types)


# C/collision_octomap_cast_unit.hpp:217-493: a shape swept from outside the box_2m octree to its
# centre. (shape, start, end, sweep direction).
CAST_INTO_OCTREE = {
    "cylinder": (lambda: Cylinder(0.1, 0.5), (-2.0, 0, 0), (0, 0, 0), (1, 0, 0)),
    "sphere": (lambda: Sphere(0.25), (0, 0, 2.0), (0, 0, 0), (0, 0, -1)),
    "convex_hull": (_sphere_hull, (-2.0, 0, 0), (0, 0, 0), (1, 0, 0)),
}
# [m] Upstream's bound on the swept contact's distance (C/collision_octomap_cast_unit.hpp:335).
CAST_DISTANCE_BOUND_M = 0.11
# Upstream's bound on |normal . sweep| for a CCType_Between contact (:139) and on cc_time (:117).
BETWEEN_ALONG_SWEEP = 0.5
CC_TIME_TOL = 1e-3
# Bound on a pose against the sweep's endpoints (:146-150), and the smallest non-zero local
# witness point (:162) and along-sweep normal of a Time0/Time1 contact (:192-206).
POSE_TOL = 1e-5
MIN_LOCAL_POINT_M = 1e-6
MIN_ALONG_SWEEP = 0.001


def _check_cast_into_octree(contact, kin_link, start, end, sweep):
    """C/collision_octomap_cast_unit.hpp:78-208, checkOctomapCastResult."""
    k = 0 if contact.link_ids[0] == kin_link else 1
    assert contact.link_ids[k] == kin_link
    none = ContinuousCollisionType.CCType_None
    assert contact.cc_type[1 - k] == none
    assert abs(contact.cc_time[1 - k] - -1.0) <= CC_TIME_TOL
    cc_type = contact.cc_type[k]
    assert cc_type != none
    normal = np.asarray(contact.normal)
    along = (1.0 if k == 0 else -1.0) * float(normal @ np.asarray(sweep))
    if cc_type == ContinuousCollisionType.CCType_Time0:
        assert abs(contact.cc_time[k]) <= CC_TIME_TOL
        assert along < -MIN_ALONG_SWEEP
    elif cc_type == ContinuousCollisionType.CCType_Time1:
        assert abs(contact.cc_time[k] - 1.0) <= CC_TIME_TOL
        assert along > MIN_ALONG_SWEEP
    else:
        assert 0.0 < contact.cc_time[k] <= 1.0
        assert abs(along) < BETWEEN_ALONG_SWEEP
    np.testing.assert_allclose(contact.transform[k].matrix, _pose(*start).matrix, atol=POSE_TOL)
    np.testing.assert_allclose(contact.cc_transform[k].matrix, _pose(*end).matrix, atol=POSE_TOL)
    assert abs(np.linalg.norm(normal) - 1.0) <= UNIT_NORM_TOL
    assert contact.distance < 0.0
    assert np.linalg.norm(contact.nearest_points_local[k]) > MIN_LOCAL_POINT_M


@pytest.mark.parametrize("shape", list(CAST_INTO_OCTREE))
def test_cast_into_octree(continuous_manager, shape):
    """C/collision_octomap_cast_unit.hpp:497-554: a shape swept into a static box octree."""
    make, start, end, sweep = CAST_INTO_OCTREE[shape]
    checker = continuous_manager
    _add(checker, "octomap_link", _octree("box_2m.bt"))
    _add(checker, "kin_link", make())
    # Upstream sets the active link, margin and poses again on the clone before checking it.
    for target in (checker, checker.clone()):
        target.setActiveCollisionObjects(["kin_link"])
        target.setDefaultCollisionMargin(0.1)
        target.setCollisionObjectsTransform({"octomap_link": _pose()})
        target.setCollisionObjectsTransformCast("kin_link", _pose(*start), _pose(*end))
        for test_type in TEST_TYPES if target is checker else (ContactTestType.FIRST,):
            pair = [c for c in _contacts(target, test_type) if "octomap_link" in c.link_ids]
            assert pair, "the sweep ends inside the octree"
            assert pair[0].distance < CAST_DISTANCE_BOUND_M
            _check_cast_into_octree(pair[0], "kin_link", start, end, sweep)


# tesseract/collision/test/collision_signed_distance_field_unit.cpp:44-50: f(p) = |p| - 0.5 over
# [-1, 1]^3 at 16 samples per axis, probed by a 0.1 m sphere.
SDF_RADIUS = 0.5
SDF_HALF_EDGE = 1.0
SDF_SAMPLES = 16
SDF_PROBE_RADIUS = 0.1
# Every discrete manager reports a field's contacts: Bullet and FCL, and Coal since #496.
# (probe x [m], margin [m], expected distance [m] or None for no contact): :94-136 and :138-183.
SDF_PROBES = (
    (0.45, 0.0, -0.15),
    (0.9, 0.0, None),
    (0.63, 0.05, 0.03),
    (0.75, 0.05, None),
)


def test_signed_distance_field(discrete_manager):
    """collision_signed_distance_field_unit.cpp:78-183, runSDFTest and runSDFPositiveDistanceTest."""
    checker = discrete_manager
    field = createDiscreteSignedDistanceField(
        lambda p: float(np.linalg.norm(p)) - SDF_RADIUS,
        [-SDF_HALF_EDGE] * 3,
        [SDF_HALF_EDGE] * 3,
        [SDF_SAMPLES] * 3,
    )
    _add(checker, "sdf_link", field)
    _add(checker, "sphere_link", Sphere(SDF_PROBE_RADIUS))
    checker.setActiveCollisionObjects(["sdf_link", "sphere_link"])
    for x, margin, expected in SDF_PROBES:
        checker.setDefaultCollisionMargin(margin)
        checker.setCollisionObjectsTransform({"sdf_link": _pose(), "sphere_link": _pose(x)})
        contacts = _contacts(checker)
        if expected is None:
            assert contacts == []
            continue
        (contact,) = contacts
        assert abs(contact.distance - expected) <= SDF_DISTANCE_TOL_M
        normal = np.asarray(contact.normal)
        assert abs(np.linalg.norm(normal) - 1.0) <= UNIT_NORM_TOL
        assert abs(abs(normal[0]) - 1.0) <= SDF_NORMAL_TOL
        assert abs(normal[1]) <= SDF_NORMAL_TOL and abs(normal[2]) <= SDF_NORMAL_TOL
