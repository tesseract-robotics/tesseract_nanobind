"""Upstream's unit scenes for the geometry types the shared tests did not use, on every manager.

#486: every geometry type the bindings expose runs on every manager of the matrix.

Ports of the tesseract collision test suite at the pinned commits (dependencies.rosinstall):
`tesseract` c2c50332 (T below: tesseract/collision/test_suite/include/tesseract/collision/
test_suite) and `tesseract_collision_coal` b8b96d21 (C below: the same path in that repository),
with their shapes, poses and bounds. Upstream runs a scene only on the managers its .cpp names;
here every scene runs on every manager of its kind, and where the managers differ the expected
value is a per-manager table. What a manager does with each type in general is the table in
test_geometry_types_backends.py.
"""

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    ContinuousCollisionType,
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

from ..contact_manager_backends import (
    BULLET_CAST_BVH,
    BULLET_CAST_SIMPLE,
    BULLET_DISCRETE_BVH,
    BULLET_DISCRETE_SIMPLE,
    COAL_CAST_BVH,
    COAL_DISCRETE_BVH,
    FCL_DISCRETE_BVH,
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

# T/collision_octomap_sphere_unit.hpp:91-137 with the tolerances of tesseract/collision/test/
# collision_octomap_sphere_unit.cpp:13-46 and the Coal plugin's (C/../../test/
# collision_octomap_sphere_unit.cpp:50-59): (sphere, convex hull of the sphere mesh), in metres.
# FCL's CLOSEST returns the first contact its octree traversal finds, not the deepest; upstream
# bounds it at 0.16 ("There appears to be an issue in fcl for octomap::OcTree").
OCTOMAP_SPHERE_TOL_M = {
    BULLET_DISCRETE_BVH: (0.001, 0.02),
    BULLET_DISCRETE_SIMPLE: (0.001, 0.02),
    FCL_DISCRETE_BVH: (0.16, 0.16),
    COAL_DISCRETE_BVH: (0.001, 0.02),
}
# Contacts of T/collision_octomap_mesh_unit.hpp:75-139 (the 2 m octree cube against the 4 m plane
# mesh through its middle, ALL). Upstream expects 2712 and does not run FCL (its test is commented
# out: "There is an issue with fcl octomap collision type"); FCL reports one contact. Measured on
# macOS arm64.
OCTOMAP_MESH_CONTACTS = {
    BULLET_DISCRETE_BVH: 2712,
    BULLET_DISCRETE_SIMPLE: 2712,
    FCL_DISCRETE_BVH: 1,
    COAL_DISCRETE_BVH: 2712,
}
# C/collision_octomap_octomap_unit.hpp: two box_2m octrees 2.2 m apart. Expected distance per
# sub-shape pair (C/../../test/collision_octomap_octomap_unit.cpp:16-18): the cubes' faces are
# 0.2 m apart; Bullet's sphere nodes (radius 0.5 and sqrt(0.5)) overlap by 0.0071 m. None: the
# manager ignores sphere nodes and reports nothing (test_geometry_types_backends.SUPPORT).
BOX_PAIR = (OctreeSubType.BOX, OctreeSubType.BOX)
SPHERE_PAIR = (OctreeSubType.SPHERE_OUTSIDE, OctreeSubType.SPHERE_INSIDE)
BOX_PAIR_DISTANCE_M = 0.2
SPHERE_PAIR_DISTANCE_M = -0.0071
_BULLET_PAIRS = {BOX_PAIR: BOX_PAIR_DISTANCE_M, SPHERE_PAIR: SPHERE_PAIR_DISTANCE_M}
_BOX_ONLY_PAIRS = {BOX_PAIR: BOX_PAIR_DISTANCE_M, SPHERE_PAIR: None}
OCTOMAP_PAIR_DISTANCE_M = {
    BULLET_DISCRETE_BVH: _BULLET_PAIRS,
    BULLET_DISCRETE_SIMPLE: _BULLET_PAIRS,
    FCL_DISCRETE_BVH: _BOX_ONLY_PAIRS,
    COAL_DISCRETE_BVH: _BOX_ONLY_PAIRS,
    BULLET_CAST_BVH: _BULLET_PAIRS,
    BULLET_CAST_SIMPLE: _BULLET_PAIRS,
    COAL_CAST_BVH: _BOX_ONLY_PAIRS,
}
# [m] Where the octrees sit in their links (C/collision_octomap_octomap_unit.hpp:35, 51).
OCTOMAP_OFFSET_M = 1.1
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
def test_octomap_sphere(discrete_manager, discrete_manager_name, hull):
    """T/collision_octomap_sphere_unit.hpp:24-152: the monkey octree and a 0.25 m sphere at z=1."""
    checker = discrete_manager
    tol = OCTOMAP_SPHERE_TOL_M[discrete_manager_name][hull]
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


def test_octomap_mesh(discrete_manager, discrete_manager_name):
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
    assert len(contacts) == OCTOMAP_MESH_CONTACTS[discrete_manager_name]


def _octomap_pair(checker, sub_types):
    _add(checker, "octomap1_link", _octree("box_2m.bt", sub_types[0]), _pose(OCTOMAP_OFFSET_M))
    _add(checker, "octomap2_link", _octree("box_2m.bt", sub_types[1]), _pose(-OCTOMAP_OFFSET_M))
    checker.setCollisionMarginData(CollisionMarginData(0.25))


def _check_pair(checker, expected):
    for test_type in TEST_TYPES:
        contacts = _contacts(checker, test_type)
        if expected is None:
            assert contacts == []
            continue
        assert contacts
        for contact in contacts:
            assert abs(contact.distance - expected) <= POINT_TOL_M


@pytest.mark.parametrize("sub_types", [BOX_PAIR, SPHERE_PAIR], ids=["box", "sphere"])
def test_octomap_octomap_discrete(make_discrete_manager, discrete_manager_name, sub_types):
    """C/collision_octomap_octomap_unit.hpp:78-111, 174-191, and on the manager's clone."""
    checker = make_discrete_manager()
    expected = OCTOMAP_PAIR_DISTANCE_M[discrete_manager_name][sub_types]
    _octomap_pair(checker, sub_types)
    checker.setActiveCollisionObjects(["octomap1_link", "octomap2_link"])
    checker.setCollisionObjectsTransform({"octomap1_link": _pose(), "octomap2_link": _pose()})
    _check_pair(checker, expected)
    _check_pair(checker.clone(), expected)


@pytest.mark.parametrize("sub_types", [BOX_PAIR, SPHERE_PAIR], ids=["box", "sphere"])
def test_octomap_octomap_cast(make_continuous_manager, continuous_manager_name, sub_types):
    """C/collision_octomap_octomap_unit.hpp:113-172: octomap1 swept across octomap2 along y."""
    checker = make_continuous_manager()
    expected = OCTOMAP_PAIR_DISTANCE_M[continuous_manager_name][sub_types]
    _octomap_pair(checker, sub_types)
    # Upstream sets the active links and poses again on the clone before checking it.
    for target in (checker, checker.clone()):
        target.setActiveCollisionObjects(["octomap1_link"])
        target.setCollisionObjectsTransform({"octomap2_link": _pose()})
        target.setCollisionObjectsTransformCast(
            "octomap1_link", _pose(0, -OCTOMAP_SWEEP_M), _pose(0, OCTOMAP_SWEEP_M)
        )
        _check_pair(target, expected)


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
# Per discrete manager: whether it reports a field's contacts. Coal has no field shape; it accepts
# the object, logs that the type is not supported and reports nothing (SUPPORT in
# test_geometry_types_backends.py).
SDF_REPORTED = {
    BULLET_DISCRETE_BVH: True,
    BULLET_DISCRETE_SIMPLE: True,
    FCL_DISCRETE_BVH: True,
    COAL_DISCRETE_BVH: False,
}
# (probe x [m], margin [m], expected distance [m] or None for no contact): :94-136 and :138-183.
SDF_PROBES = (
    (0.45, 0.0, -0.15),
    (0.9, 0.0, None),
    (0.63, 0.05, 0.03),
    (0.75, 0.05, None),
)


def test_signed_distance_field(discrete_manager, discrete_manager_name):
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
    reported = SDF_REPORTED[discrete_manager_name]
    for x, margin, expected in SDF_PROBES:
        checker.setDefaultCollisionMargin(margin)
        checker.setCollisionObjectsTransform({"sdf_link": _pose(), "sphere_link": _pose(x)})
        contacts = _contacts(checker)
        if expected is None or not reported:
            assert contacts == []
            continue
        (contact,) = contacts
        assert abs(contact.distance - expected) <= SDF_DISTANCE_TOL_M
        normal = np.asarray(contact.normal)
        assert abs(np.linalg.norm(normal) - 1.0) <= UNIT_NORM_TOL
        assert abs(abs(normal[0]) - 1.0) <= SDF_NORMAL_TOL
        assert abs(normal[1]) <= SDF_NORMAL_TOL and abs(normal[2]) <= SDF_NORMAL_TOL
