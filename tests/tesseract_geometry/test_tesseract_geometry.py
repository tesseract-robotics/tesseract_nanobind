import gc
import os
import uuid

import numpy as np
import numpy.testing as nptest
import pytest

from tesseract_robotics import (
    common as tesseract_common,
)
from tesseract_robotics import (
    geometry as tesseract_geometry,
)
from tesseract_robotics import (
    get_tesseract_support_path,
)
from tesseract_robotics import (
    urdf as tesseract_urdf,
)

from ..tesseract_support_resource_locator import TesseractSupportResourceLocator


def test_geometry_instantiation():
    # Test that all basic geometry types can be instantiated
    assert tesseract_geometry.Box(1, 1, 1) is not None
    assert tesseract_geometry.Cone(1, 1) is not None
    assert tesseract_geometry.Cylinder(1, 1) is not None
    assert tesseract_geometry.Capsule(1, 1) is not None
    assert tesseract_geometry.Plane(1, 1, 1, 1) is not None
    assert tesseract_geometry.Sphere(1) is not None
    # Mesh types require vertices/faces - see test_mesh, test_convex_mesh


def test_geometry_box():
    geom = tesseract_geometry.Box(1, 1, 1)

    nptest.assert_almost_equal(geom.getX(), 1)
    nptest.assert_almost_equal(geom.getY(), 1)
    nptest.assert_almost_equal(geom.getZ(), 1)

    geom_clone = geom.clone()
    nptest.assert_almost_equal(geom_clone.getX(), 1)
    nptest.assert_almost_equal(geom_clone.getY(), 1)
    nptest.assert_almost_equal(geom_clone.getZ(), 1)


def test_geometry_cone():
    geom = tesseract_geometry.Cone(1, 1)

    nptest.assert_almost_equal(geom.getRadius(), 1)
    nptest.assert_almost_equal(geom.getLength(), 1)

    geom_clone = geom.clone()
    nptest.assert_almost_equal(geom_clone.getRadius(), 1)
    nptest.assert_almost_equal(geom_clone.getLength(), 1)


def test_geometry_cylinder():
    geom = tesseract_geometry.Cylinder(1, 1)

    nptest.assert_almost_equal(geom.getRadius(), 1)
    nptest.assert_almost_equal(geom.getLength(), 1)

    geom_clone = geom.clone()
    nptest.assert_almost_equal(geom_clone.getRadius(), 1)
    nptest.assert_almost_equal(geom_clone.getLength(), 1)


def test_geometry_capsule():
    geom = tesseract_geometry.Capsule(1, 1)

    nptest.assert_almost_equal(geom.getRadius(), 1)
    nptest.assert_almost_equal(geom.getLength(), 1)

    geom_clone = geom.clone()
    nptest.assert_almost_equal(geom_clone.getRadius(), 1)
    nptest.assert_almost_equal(geom_clone.getLength(), 1)


def test_geometry_sphere():
    geom = tesseract_geometry.Sphere(1)

    nptest.assert_almost_equal(geom.getRadius(), 1)

    geom_clone = geom.clone()
    nptest.assert_almost_equal(geom_clone.getRadius(), 1)


def test_geometry_plane():
    geom = tesseract_geometry.Plane(1, 1, 1, 1)

    nptest.assert_almost_equal(geom.getA(), 1)
    nptest.assert_almost_equal(geom.getB(), 1)
    nptest.assert_almost_equal(geom.getC(), 1)
    nptest.assert_almost_equal(geom.getD(), 1)

    geom_clone = geom.clone()
    nptest.assert_almost_equal(geom_clone.getA(), 1)
    nptest.assert_almost_equal(geom_clone.getB(), 1)
    nptest.assert_almost_equal(geom_clone.getC(), 1)
    nptest.assert_almost_equal(geom_clone.getD(), 1)


def test_geometry_load_mesh():
    TESSERACT_SUPPORT_DIR = str(get_tesseract_support_path())

    mesh_file = os.path.join(TESSERACT_SUPPORT_DIR, "meshes/sphere_p25m.stl")
    meshes = tesseract_geometry.createMeshFromPath(mesh_file)
    assert len(meshes) == 1
    assert meshes[0].getFaceCount() == 80
    assert meshes[0].getVertexCount() == 42

    mesh_file = os.path.join(TESSERACT_SUPPORT_DIR, "meshes/sphere_p25m.ply")
    meshes = tesseract_geometry.createMeshFromPath(mesh_file)
    assert len(meshes) == 1
    assert meshes[0].getFaceCount() == 80
    assert meshes[0].getVertexCount() == 42

    mesh_file = os.path.join(TESSERACT_SUPPORT_DIR, "meshes/sphere_p25m.dae")
    meshes = tesseract_geometry.createMeshFromPath(mesh_file)
    assert len(meshes) == 2
    assert meshes[0].getFaceCount() == 80
    assert meshes[0].getVertexCount() == 42
    assert meshes[1].getFaceCount() == 80
    assert meshes[1].getVertexCount() == 42

    mesh_file = os.path.join(TESSERACT_SUPPORT_DIR, "meshes/sphere_p25m.dae")
    meshes = tesseract_geometry.createMeshFromPath(
        mesh_file, np.array((1, 1, 1), dtype=np.float64), False, True
    )
    assert len(meshes) == 1
    assert meshes[0].getFaceCount() == 2 * 80
    assert meshes[0].getVertexCount() == 2 * 42

    mesh_file = os.path.join(TESSERACT_SUPPORT_DIR, "meshes/box_2m.ply")
    meshes = tesseract_geometry.createMeshFromPath(
        mesh_file, np.array((1, 1, 1), dtype=np.float64), True, True
    )
    assert len(meshes) == 1
    assert meshes[0].getFaceCount() == 12
    assert meshes[0].getVertexCount() == 8

    mesh_file = os.path.join(TESSERACT_SUPPORT_DIR, "meshes/box_2m.ply")
    meshes = tesseract_geometry.createConvexMeshFromPath(
        mesh_file, np.array((1, 1, 1), dtype=np.float64), False, False
    )
    assert len(meshes) == 1
    assert meshes[0].getFaceCount() == 6
    assert meshes[0].getVertexCount() == 8


def test_mesh():
    vertices = []
    vertices.append(np.array([1, 1, 0], dtype=np.float64))
    vertices.append(np.array([1, -1, 0], dtype=np.float64))
    vertices.append(np.array([-1, -1, 0], dtype=np.float64))
    vertices.append(np.array([1, -1, 0], dtype=np.float64))

    faces = np.array([3, 0, 1, 2, 3, 0, 2, 3], np.int32)

    geom = tesseract_geometry.Mesh(vertices, faces)
    assert len(geom.getVertices()) > 0
    assert len(geom.getFaces()) > 0
    assert geom.getVertexCount() == 4
    assert geom.getFaceCount() == 2

    geom_clone = geom.clone()
    assert len(geom_clone.getVertices()) > 0
    assert len(geom_clone.getFaces()) > 0
    assert geom_clone.getVertexCount() == 4
    assert geom_clone.getFaceCount() == 2


def test_convex_mesh():
    vertices = []
    vertices.append(np.array([1, 1, 0], dtype=np.float64))
    vertices.append(np.array([1, -1, 0], dtype=np.float64))
    vertices.append(np.array([-1, -1, 0], dtype=np.float64))
    vertices.append(np.array([1, -1, 0], dtype=np.float64))

    faces = np.array([4, 0, 1, 2, 3], np.int32)

    geom = tesseract_geometry.ConvexMesh(vertices, faces)
    assert len(geom.getVertices()) > 0
    assert len(geom.getFaces()) > 0
    assert geom.getVertexCount() == 4
    assert geom.getFaceCount() == 1

    geom_clone = geom.clone()
    assert len(geom_clone.getVertices()) > 0
    assert len(geom_clone.getFaces()) > 0
    assert geom_clone.getVertexCount() == 4
    assert geom_clone.getFaceCount() == 1


def test_octree():
    pc = tesseract_geometry.PointCloud()
    pc.addPoint(0.0, 0.0, 0.0)
    pc.addPoint(0.1, 0.0, 0.0)
    pc.addPoint(0.0, 0.1, 0.0)

    ot = tesseract_geometry.createOctree(pc, 0.05, True, True)
    nptest.assert_almost_equal(ot.getResolution(), 0.05)
    assert ot.getNumLeafNodes() == 3

    geom = tesseract_geometry.Octree(ot, tesseract_geometry.OctreeSubType.BOX, True, True)
    assert geom.getType() == tesseract_geometry.GeometryType.OCTREE
    assert geom.getSubType() == tesseract_geometry.OctreeSubType.BOX
    assert geom.getPruned() is True
    assert geom.calcNumSubShapes() == 3

    geom_clone = geom.clone()
    assert geom_clone.getType() == tesseract_geometry.GeometryType.OCTREE


def test_geometry_utils_and_conversions():
    box = tesseract_geometry.Box(1, 1, 1)
    sphere = tesseract_geometry.Sphere(1)

    assert tesseract_geometry.isIdentical(box, tesseract_geometry.Box(1, 1, 1))
    assert not tesseract_geometry.isIdentical(box, sphere)

    origin = tesseract_common.Isometry3d()
    verts = tesseract_geometry.extractVertices(box, origin)
    assert len(verts) == 8

    mesh = tesseract_geometry.toTriangleMesh(box, 0.01, origin)
    assert mesh.getVertexCount() == 8
    assert mesh.getFaceCount() == 12

    sphere_mesh = tesseract_geometry.toTriangleMesh(sphere, 0.05, origin)
    assert sphere_mesh.getVertexCount() > 0
    assert sphere_mesh.getFaceCount() > 0


def test_octree_direct_construction():
    ot = tesseract_geometry.OcTree(0.05)
    ot.updateNode(0.0, 0.0, 0.0, True)
    ot.updateNode(0.1, 0.0, 0.0, True)
    ot.updateInnerOccupancy()
    ot.toMaxLikelihood()
    assert ot.size() > 0

    geom = tesseract_geometry.Octree(ot, tesseract_geometry.OctreeSubType.SPHERE_INSIDE)
    assert geom.getSubType() == tesseract_geometry.OctreeSubType.SPHERE_INSIDE
    assert geom.getPruned() is False


# --------------------------------------------------------------------------------------------
# SignedDistanceField
# --------------------------------------------------------------------------------------------

SDF_DIMS = np.array([9, 9, 9], dtype=np.int32)
SDF_MIN = np.array([-1.0, -1.0, -1.0])
SDF_MAX = np.array([1.0, 1.0, 1.0])
SDF_RADIUS = 0.5


def _sphere(point):
    """Signed distance to a sphere at the origin, negative inside."""
    return float(np.linalg.norm(point) - SDF_RADIUS)


def _sphere_batched(points):
    """Batched form of :func:`_sphere` - one call for all (N, 3) sample points."""
    return np.linalg.norm(points, axis=1) - SDF_RADIUS


def _sphere_grid():
    """The sphere field sampled on the lattice, as a 3D array indexed [i, j, k]."""
    axes = [np.linspace(SDF_MIN[i], SDF_MAX[i], SDF_DIMS[i]) for i in range(3)]
    x, y, z = np.meshgrid(*axes, indexing="ij")
    return np.sqrt(x**2 + y**2 + z**2) - SDF_RADIUS


def test_signed_distance_field_from_grid():
    grid = _sphere_grid()
    geom = tesseract_geometry.SignedDistanceField(SDF_MIN, SDF_MAX, SDF_DIMS, grid.ravel(order="F"))

    assert geom.getType() == tesseract_geometry.GeometryType.SIGNED_DISTANCE_FIELD
    nptest.assert_allclose(geom.getDomainMin(), SDF_MIN)
    nptest.assert_allclose(geom.getDomainMax(), SDF_MAX)
    nptest.assert_array_equal(geom.getDimensions(), SDF_DIMS)
    nptest.assert_allclose(geom.getScale(), [1, 1, 1])
    assert geom.isDiscretized()

    # distances are flat and x-fastest, so they reshape back with Fortran order
    assert geom.getDistances().shape == (int(np.prod(SDF_DIMS)),)
    nptest.assert_allclose(geom.getDistances().reshape(SDF_DIMS, order="F"), grid)

    # centre of the sphere is one radius inside the surface
    nptest.assert_almost_equal(geom.getDistance(np.zeros(3)), -SDF_RADIUS)

    geom_clone = geom.clone()
    assert geom_clone.getType() == tesseract_geometry.GeometryType.SIGNED_DISTANCE_FIELD
    nptest.assert_array_equal(geom_clone.getDistances(), geom.getDistances())
    assert tesseract_geometry.isIdentical(geom, geom_clone)


def test_signed_distance_field_scale():
    grid = _sphere_grid().ravel(order="F")
    geom = tesseract_geometry.SignedDistanceField(
        SDF_MIN, SDF_MAX, SDF_DIMS, grid, np.array([2.0, 2.0, 2.0])
    )
    nptest.assert_allclose(geom.getScale(), [2, 2, 2])


def test_signed_distance_field_invalid():
    grid = _sphere_grid().ravel(order="F")

    # distances must cover the whole grid
    with pytest.raises(RuntimeError):
        tesseract_geometry.SignedDistanceField(SDF_MIN, SDF_MAX, SDF_DIMS, np.zeros(5))

    # every axis needs at least two samples
    with pytest.raises(RuntimeError):
        tesseract_geometry.SignedDistanceField(
            SDF_MIN, SDF_MAX, np.array([1, 9, 9], dtype=np.int32), np.zeros(81)
        )

    # domain max must exceed domain min
    with pytest.raises(RuntimeError):
        tesseract_geometry.SignedDistanceField(SDF_MAX, SDF_MIN, SDF_DIMS, grid)


def test_create_discrete_signed_distance_field():
    expected = _sphere_grid().ravel(order="F")

    per_point = tesseract_geometry.createDiscreteSignedDistanceField(
        _sphere, SDF_MIN, SDF_MAX, SDF_DIMS
    )
    batched = tesseract_geometry.createDiscreteSignedDistanceField(
        _sphere_batched, SDF_MIN, SDF_MAX, SDF_DIMS, batched=True
    )

    for geom in (per_point, batched):
        assert geom.getType() == tesseract_geometry.GeometryType.SIGNED_DISTANCE_FIELD
        assert geom.isDiscretized()
        nptest.assert_allclose(geom.getDistances(), expected)

    # both paths visit exactly the same lattice points
    nptest.assert_array_equal(per_point.getDistances(), batched.getDistances())
    assert tesseract_geometry.isIdentical(per_point, batched)


def test_create_discrete_signed_distance_field_drops_the_sampler():
    """The eager field must be pure data: no reference back to the Python callable.

    A retained callable would take the GIL on every collision query and, via the callable's
    __globals__, put the geometry in a reference cycle the GC cannot see through.
    """
    sentinel = []

    def sampler(point):
        sentinel.append(1)
        return _sphere(point)

    geom = tesseract_geometry.createDiscreteSignedDistanceField(sampler, SDF_MIN, SDF_MAX, SDF_DIMS)
    called_during_construction = len(sentinel)
    assert called_during_construction == int(np.prod(SDF_DIMS))

    # querying the finished field interpolates the grid instead of calling back into Python
    geom.getDistance(np.array([0.137, -0.42, 0.061]))
    geom.getDistances()
    assert len(sentinel) == called_during_construction


def test_create_signed_distance_field_lazy():
    lazy = tesseract_geometry.createSignedDistanceField(
        _sphere_batched, SDF_MIN, SDF_MAX, SDF_DIMS, batched=True
    )
    assert not lazy.isDiscretized()

    # a lazy field evaluates the sampler exactly, rather than interpolating the lattice
    off_grid = np.array([0.137, -0.42, 0.061])
    nptest.assert_almost_equal(lazy.getDistance(off_grid), _sphere(off_grid))

    grid_backed = tesseract_geometry.createDiscreteSignedDistanceField(
        _sphere_batched, SDF_MIN, SDF_MAX, SDF_DIMS, batched=True
    )
    assert abs(grid_backed.getDistance(off_grid) - _sphere(off_grid)) > 1e-6

    lazy.discretize()
    assert lazy.isDiscretized()
    nptest.assert_allclose(lazy.getDistances(), _sphere_grid().ravel(order="F"))


def test_create_signed_distance_field_discretizes_on_access():
    lazy = tesseract_geometry.createSignedDistanceField(_sphere, SDF_MIN, SDF_MAX, SDF_DIMS)
    assert not lazy.isDiscretized()
    nptest.assert_allclose(lazy.getDistances(), _sphere_grid().ravel(order="F"))
    assert lazy.isDiscretized()


def test_signed_distance_field_sampler_errors():
    # a batched sampler must return one distance per point
    with pytest.raises(RuntimeError):
        tesseract_geometry.createDiscreteSignedDistanceField(
            lambda points: np.zeros(3), SDF_MIN, SDF_MAX, SDF_DIMS, batched=True
        )

    # an exception raised inside the sampler reaches the caller unchanged
    def boom(point):
        raise ValueError("sampler exploded")

    with pytest.raises(ValueError, match="sampler exploded"):
        tesseract_geometry.createDiscreteSignedDistanceField(boom, SDF_MIN, SDF_MAX, SDF_DIMS)


@pytest.mark.parametrize(
    ("write", "read"),
    [
        (
            tesseract_geometry.writeSignedDistanceFieldVDB,
            tesseract_geometry.readSignedDistanceFieldVDB,
        ),
        (
            tesseract_geometry.writeSignedDistanceFieldNVDB,
            tesseract_geometry.readSignedDistanceFieldNVDB,
        ),
    ],
    ids=["vdb", "nvdb"],
)
def test_signed_distance_field_vdb_round_trip(write, read):
    grid = _sphere_grid().ravel(order="F")
    geom = tesseract_geometry.SignedDistanceField(SDF_MIN, SDF_MAX, SDF_DIMS, grid)

    blob = write(geom)
    assert isinstance(blob, bytes)
    assert len(blob) > 0

    restored = read(blob)
    nptest.assert_array_equal(restored.getDimensions(), SDF_DIMS)
    nptest.assert_allclose(restored.getDomainMin(), SDF_MIN, atol=1e-6)
    nptest.assert_allclose(restored.getDomainMax(), SDF_MAX, atol=1e-6)
    nptest.assert_allclose(restored.getDistances(), grid, atol=1e-5)

    # scale is not carried in the grid and is supplied on read
    scaled = read(blob, np.array([3.0, 3.0, 3.0]))
    nptest.assert_allclose(scaled.getScale(), [3, 3, 3])


@pytest.mark.parametrize(
    "method",
    [
        tesseract_geometry.SignedDistanceFieldInterpolation.TRILINEAR,
        tesseract_geometry.SignedDistanceFieldInterpolation.TRICUBIC,
    ],
    ids=["trilinear", "tricubic"],
)
def test_signed_distance_field_gradient_matches_finite_difference(method):
    grid = _sphere_grid().ravel(order="F")
    geom = tesseract_geometry.SignedDistanceField(SDF_MIN, SDF_MAX, SDF_DIMS, grid)
    assert geom.getInterpolation() == tesseract_geometry.SignedDistanceFieldInterpolation.TRILINEAR
    geom.setInterpolation(method)
    assert geom.getInterpolation() == method
    # The gradient follows the distance's method unless set apart.
    assert geom.getGradientInterpolation() == method

    # Off the lattice and away from cell faces, where both methods are differentiable.
    point = np.array([0.31, -0.22, 0.17])
    distance, gradient = geom.getDistanceAndGradient(point)
    assert distance == pytest.approx(geom.getDistance(point))
    nptest.assert_allclose(gradient, geom.getGradient(point))
    h = 1e-5
    finite = [
        (geom.getDistance(point + h * axis) - geom.getDistance(point - h * axis)) / (2 * h)
        for axis in np.eye(3)
    ]
    nptest.assert_allclose(gradient, finite, atol=1e-4)
    # And it points away from the sphere's centre, as the analytic gradient does (within ~35 degrees:
    # the lattice is coarse, 0.25 between samples).
    assert np.dot(gradient / np.linalg.norm(gradient), point / np.linalg.norm(point)) > 0.8


def test_signed_distance_field_gradient_interpolation_is_set_apart():
    geom = tesseract_geometry.SignedDistanceField(
        SDF_MIN, SDF_MAX, SDF_DIMS, _sphere_grid().ravel(order="F")
    )
    geom.setGradientInterpolation(tesseract_geometry.SignedDistanceFieldInterpolation.TRICUBIC)
    assert geom.getInterpolation() == tesseract_geometry.SignedDistanceFieldInterpolation.TRILINEAR
    assert (
        geom.getGradientInterpolation()
        == tesseract_geometry.SignedDistanceFieldInterpolation.TRICUBIC
    )
    assert not geom.isSparse()
    assert geom.getNVDB() == b""
    assert geom.getBandClamp() == 0.0
    assert geom.getLevels() == []


def _sphere_nvdb(dims):
    """The sphere sampled on an n^3 lattice over [SDF_MIN, SDF_MAX], as NanoVDB bytes."""
    axes = [np.linspace(SDF_MIN[i], SDF_MAX[i], dims) for i in range(3)]
    x, y, z = np.meshgrid(*axes, indexing="ij")
    grid = (np.sqrt(x**2 + y**2 + z**2) - SDF_RADIUS).ravel(order="F")
    field = tesseract_geometry.SignedDistanceField(
        SDF_MIN, SDF_MAX, np.array([dims] * 3, dtype=np.int32), grid
    )
    return tesseract_geometry.writeSignedDistanceFieldNVDB(field)


def test_sparse_signed_distance_field_reads_one_grid():
    fine = _sphere_nvdb(17)
    sdf = tesseract_geometry.readSparseSignedDistanceFieldNVDB(fine, 0.0, np.array([2.0, 2.0, 2.0]))

    assert sdf.isSparse()
    assert sdf.getLevels() == []
    assert sdf.getBandClamp() == 0.0
    assert len(sdf.getNVDB()) > 0
    nptest.assert_allclose(sdf.getScale(), [2, 2, 2])
    # Queries are in the field's local (grid) frame; the scale is the backends' business.
    distance, gradient = sdf.getDistanceAndGradient(np.array([0.75, 0.0, 0.0]))
    assert distance == pytest.approx(0.25, abs=0.01)
    # On a lattice node the trilinear gradient takes one cell's slope, ~0.08 off-axis here.
    nptest.assert_allclose(gradient, [1.0, 0.0, 0.0], atol=0.1)
    with pytest.raises(RuntimeError):
        sdf.getDistances()
    # Outside the grid there is no answer.
    assert sdf.getDistance(np.array([5.0, 5.0, 5.0])) == np.inf

    sdf.setInterpolation(tesseract_geometry.SignedDistanceFieldInterpolation.TRICUBIC)
    assert sdf.getInterpolation() == tesseract_geometry.SignedDistanceFieldInterpolation.TRICUBIC
    assert (
        sdf.getGradientInterpolation()
        == tesseract_geometry.SignedDistanceFieldInterpolation.TRICUBIC
    )

    # The same grid from its bytes; a two-grid file (concatenated files) needs a grid named or indexed.
    same = tesseract_geometry.SignedDistanceField(fine, 0.0, np.array([2.0, 2.0, 2.0]))
    assert tesseract_geometry.isIdentical(
        same,
        tesseract_geometry.readSparseSignedDistanceFieldNVDB(fine, 0.0, np.array([2.0, 2.0, 2.0])),
    )
    two = fine + _sphere_nvdb(9)
    assert len(tesseract_geometry.getSignedDistanceFieldNVDBGridNames(two)) == 2
    with pytest.raises(RuntimeError):
        tesseract_geometry.readSparseSignedDistanceFieldNVDB(two, 0.0)
    second = tesseract_geometry.readSparseSignedDistanceFieldNVDB(two, 0.0, np.ones(3), 1)
    assert second.getDistance(np.array([0.75, 0.0, 0.0])) == pytest.approx(0.25, abs=0.02)


def test_sparse_signed_distance_field_levels():
    fine = tesseract_geometry.SignedDistanceField(_sphere_nvdb(17), 0.0)
    coarse = tesseract_geometry.SignedDistanceField(_sphere_nvdb(9), 0.0)
    levels = tesseract_geometry.SignedDistanceField([fine, coarse])
    assert levels.isSparse()
    assert len(levels.getLevels()) == 2
    p = np.array([0.75, 0.0, 0.0])
    assert levels.getDistance(p) == pytest.approx(fine.getDistance(p))
    with pytest.raises(RuntimeError):  # coarse first
        tesseract_geometry.SignedDistanceField([coarse, fine])
    dense = tesseract_geometry.SignedDistanceField(
        SDF_MIN, SDF_MAX, SDF_DIMS, _sphere_grid().ravel(order="F")
    )
    with pytest.raises(RuntimeError):  # not a sparse field
        tesseract_geometry.SignedDistanceField([fine, dense])


def test_geometry_uuid_is_canonical_string():
    s = tesseract_geometry.Box(1, 1, 1).getUUID()
    assert isinstance(s, str)
    assert str(uuid.UUID(s)) == s


def test_geometry_equality_is_type_and_uuid():
    a = tesseract_geometry.Box(1, 1, 1)
    b = tesseract_geometry.Box(1, 1, 1)
    assert a != b
    b.setUUID(a.getUUID())
    assert a == b
    assert b.getUUID() == a.getUUID()

    clone = a.clone()
    assert a != clone
    clone.setUUID(a.getUUID())
    assert a == clone


def _triangle_mesh(z):
    vertices = [np.array([0, 0, z]), np.array([1, 0, z]), np.array([0, 1, z])]
    return tesseract_geometry.Mesh(vertices, np.array([3, 0, 1, 2], np.int32))


def test_compound_mesh_equality_compares_the_meshes():
    """#247: `==` is CompoundMesh::operator== (every mesh), not Geometry's (type and UUID)."""
    first, second, other = _triangle_mesh(0.0), _triangle_mesh(1.0), _triangle_mesh(2.0)
    a = tesseract_geometry.CompoundMesh([first, second])
    b = tesseract_geometry.CompoundMesh([first, other])
    b.setUUID(a.getUUID())
    assert a != b
    assert not a == b

    same = tesseract_geometry.CompoundMesh([first, second])
    same.setUUID(a.getUUID())
    assert a == same
    assert not a != same


def test_geometry_set_uuid_refuses_malformed_string():
    geom = tesseract_geometry.Box(1, 1, 1)
    before = geom.getUUID()
    with pytest.raises(ValueError, match="not-a-uuid"):
        geom.setUUID("not-a-uuid")
    assert geom.getUUID() == before


# Two triangles over a unit square: faces is [count, i0, i1, i2] per face.
SQUARE_VERTICES = [
    np.array([0.0, 0.0, 0.0]),
    np.array([1.0, 0.0, 0.0]),
    np.array([1.0, 1.0, 0.0]),
    np.array([0.0, 1.0, 0.0]),
]
SQUARE_FACES = np.array([3, 0, 1, 2, 3, 0, 2, 3], np.int32)
SQUARE_FACE_COUNT = 2
# The 8-byte PNG signature: MeshTexture stores its image resource without decoding it.
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"

MESH_CLASSES = [
    tesseract_geometry.Mesh,
    tesseract_geometry.PolygonMesh,
    tesseract_geometry.ConvexMesh,
]


def _mesh_texture():
    uvs = [np.array([0.0, 0.0]), np.array([1.0, 0.0]), np.array([1.0, 1.0]), np.array([0.0, 1.0])]
    return tesseract_geometry.MeshTexture(
        tesseract_common.BytesResource("tex.png", PNG_SIGNATURE), uvs
    )


def _full_mesh_kwargs():
    return dict(
        resource=tesseract_common.BytesResource("square.stl", b"solid square"),
        scale=np.array([2.0, 3.0, 4.0]),
        normals=[np.array([0.0, 0.0, 1.0])] * 4,
        vertex_colors=[np.array([1.0, 0.0, 0.0, 1.0])] * 4,
        mesh_material=tesseract_geometry.MeshMaterial(
            np.array([0.1, 0.2, 0.3, 1.0]), 0.4, 0.5, np.array([0.0, 0.0, 0.0, 1.0])
        ),
        mesh_textures=[_mesh_texture()],
    )


def _assert_full_mesh_round_trip(geom, kwargs):
    assert geom.getResource().getUrl() == "square.stl"
    nptest.assert_array_equal(geom.getScale(), kwargs["scale"])
    nptest.assert_array_equal(np.array(geom.getNormals()), np.array(kwargs["normals"]))
    nptest.assert_array_equal(np.array(geom.getVertexColors()), np.array(kwargs["vertex_colors"]))
    nptest.assert_array_equal(geom.getMaterial().getBaseColorFactor(), [0.1, 0.2, 0.3, 1.0])
    assert geom.getMaterial().getMetallicFactor() == 0.4
    (texture,) = geom.getTextures()
    assert texture.getTextureImage().getUrl() == "tex.png"
    assert len(texture.getUVs()) == 4


@pytest.mark.parametrize("cls", MESH_CLASSES, ids=lambda c: c.__name__)
def test_mesh_full_constructor_round_trips(cls):
    kwargs = _full_mesh_kwargs()
    geom = cls(SQUARE_VERTICES, SQUARE_FACES, **kwargs)
    assert geom.getFaceCount() == SQUARE_FACE_COUNT
    _assert_full_mesh_round_trip(geom, kwargs)


@pytest.mark.parametrize("cls", MESH_CLASSES, ids=lambda c: c.__name__)
def test_mesh_face_count_constructor_round_trips(cls):
    kwargs = _full_mesh_kwargs()
    geom = cls(SQUARE_VERTICES, SQUARE_FACES, SQUARE_FACE_COUNT, **kwargs)
    assert geom.getFaceCount() == cls(SQUARE_VERTICES, SQUARE_FACES).getFaceCount()
    _assert_full_mesh_round_trip(geom, kwargs)


@pytest.mark.parametrize("cls", MESH_CLASSES, ids=lambda c: c.__name__)
def test_mesh_minimal_constructor_defaults(cls):
    geom = cls(SQUARE_VERTICES, SQUARE_FACES)
    assert geom.getResource() is None
    nptest.assert_array_equal(geom.getScale(), [1.0, 1.0, 1.0])
    assert geom.getNormals() is None
    assert geom.getVertexColors() is None
    assert geom.getMaterial() is None
    assert geom.getTextures() is None


@pytest.mark.parametrize("cls", MESH_CLASSES, ids=lambda c: c.__name__)
@pytest.mark.parametrize("face_count", [SQUARE_FACE_COUNT - 1, SQUARE_FACE_COUNT + 1])
def test_mesh_wrong_face_count_raises(cls, face_count):
    with pytest.raises(tesseract_geometry.MeshFaceCountError, match=f"face_count {face_count}"):
        cls(SQUARE_VERTICES, SQUARE_FACES, face_count)
    assert issubclass(tesseract_geometry.MeshFaceCountError, ValueError)


def test_polygon_mesh_type_argument():
    G = tesseract_geometry.GeometryType
    assert tesseract_geometry.PolygonMesh(SQUARE_VERTICES, SQUARE_FACES).getType() == G.POLYGON_MESH
    geom = tesseract_geometry.PolygonMesh(SQUARE_VERTICES, SQUARE_FACES, type=G.MESH)
    assert geom.getType() == G.MESH
    geom = tesseract_geometry.PolygonMesh(
        SQUARE_VERTICES, SQUARE_FACES, SQUARE_FACE_COUNT, type=G.MESH
    )
    assert geom.getType() == G.MESH


def test_mesh_texture_constructor():
    uvs = [np.array([0.0, 0.0]), np.array([1.0, 0.5])]
    texture = tesseract_geometry.MeshTexture(
        tesseract_common.BytesResource("tex.png", PNG_SIGNATURE), uvs
    )
    assert texture.getTextureImage().getUrl() == "tex.png"
    nptest.assert_array_equal(np.array(texture.getUVs()), np.array(uvs))
    with pytest.raises(TypeError):
        tesseract_geometry.MeshTexture(None, uvs)
    with pytest.raises(TypeError):
        tesseract_geometry.MeshTexture(
            tesseract_common.BytesResource("tex.png", PNG_SIGNATURE), None
        )


def test_convex_mesh_creation_method():
    CreationMethod = tesseract_geometry.ConvexMesh.CreationMethod
    assert {m.name for m in CreationMethod} == {"DEFAULT", "MESH", "CONVERTED"}
    geom = tesseract_geometry.ConvexMesh(SQUARE_VERTICES, SQUARE_FACES)
    assert geom.getCreationMethod() == CreationMethod.DEFAULT
    geom.setCreationMethod(CreationMethod.MESH)
    assert geom.getCreationMethod() == CreationMethod.MESH
    assert not hasattr(tesseract_geometry, "CreationMethod_MESH")


def test_convex_mesh_equality_compares_creation_method():
    CreationMethod = tesseract_geometry.ConvexMesh.CreationMethod
    a = tesseract_geometry.ConvexMesh(SQUARE_VERTICES, SQUARE_FACES)
    b = tesseract_geometry.ConvexMesh(SQUARE_VERTICES, SQUARE_FACES)
    b.setUUID(a.getUUID())
    assert a == b
    b.setCreationMethod(CreationMethod.CONVERTED)
    assert a != b


def test_convex_mesh_clone_keeps_creation_method():
    """Pins upstream: ConvexMesh::clone() copies the creation method (convex_mesh.cpp:86 @ 0.36.0)."""
    CreationMethod = tesseract_geometry.ConvexMesh.CreationMethod
    geom = tesseract_geometry.ConvexMesh(SQUARE_VERTICES, SQUARE_FACES)
    geom.setCreationMethod(CreationMethod.MESH)
    assert geom.clone().getCreationMethod() == CreationMethod.MESH


def test_urdf_make_convex_reports_converted():
    urdf = """
<robot name="convex" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="true">
  <link name="world"/>
  <joint name="base_joint" type="fixed">
    <parent link="world"/>
    <child link="base"/>
  </joint>
  <link name="base">
    <collision>
      <geometry>
        <mesh filename="package://tesseract/support/meshes/sphere_p25m.stl"/>
      </geometry>
    </collision>
  </link>
</robot>
"""
    scene = tesseract_urdf.parseURDFString(urdf, TesseractSupportResourceLocator())
    (collision,) = scene.getLink("base").collision
    geom = collision.geometry
    assert geom.getType() == tesseract_geometry.GeometryType.CONVEX_MESH
    assert geom.getCreationMethod() == tesseract_geometry.ConvexMesh.CreationMethod.CONVERTED


# Whether the class's own operator== compares scale: PolygonMesh, Mesh and ConvexMesh do through
# PolygonMesh::operator== (polygon_mesh.cpp:111-120). SDFMesh was removed in 0.36.
COMPARES_SCALE = {
    tesseract_geometry.Mesh: True,
    tesseract_geometry.PolygonMesh: True,
    tesseract_geometry.ConvexMesh: True,
}


@pytest.mark.parametrize("cls", MESH_CLASSES, ids=lambda c: c.__name__)
def test_mesh_equality_is_the_class_operator(cls):
    """Each mesh class binds its own operator==, not Geometry's type-and-UUID comparison."""
    a = cls(SQUARE_VERTICES, SQUARE_FACES)
    b = cls(SQUARE_VERTICES, SQUARE_FACES)
    b.setUUID(a.getUUID())
    assert a == b
    c = cls(SQUARE_VERTICES, SQUARE_FACES, scale=np.array([2.0, 2.0, 2.0]))
    c.setUUID(a.getUUID())
    assert (a != c) is COMPARES_SCALE[cls]


SPHERE_STL = get_tesseract_support_path() / "meshes/sphere_p25m.stl"


@pytest.mark.parametrize("triangulate", [True, False])
def test_create_mesh_from_bytes_matches_path(triangulate):
    data = SPHERE_STL.read_bytes()
    from_bytes = tesseract_geometry.createMeshFromBytes(
        "sphere_p25m.stl", data, triangulate=triangulate
    )
    from_path = tesseract_geometry.createMeshFromPath(str(SPHERE_STL), triangulate=triangulate)
    assert [(m.getVertexCount(), m.getFaceCount()) for m in from_bytes] == [
        (m.getVertexCount(), m.getFaceCount()) for m in from_path
    ]


def test_create_mesh_from_bytes_defaults_match_path():
    """triangulate defaults to True like the Path / Resource siblings (plan Q5b), not the header's false."""
    data = SPHERE_STL.read_bytes()
    from_bytes = tesseract_geometry.createMeshFromBytes("sphere_p25m.stl", data)
    from_path = tesseract_geometry.createMeshFromPath(str(SPHERE_STL))
    assert [m.getFaceCount() for m in from_bytes] == [m.getFaceCount() for m in from_path]


@pytest.mark.parametrize(
    ("fn", "cls"),
    [
        ("createMeshFromBytes", tesseract_geometry.Mesh),
        ("createConvexMeshFromBytes", tesseract_geometry.ConvexMesh),
    ],
)
def test_create_mesh_from_bytes_instance_types(fn, cls):
    meshes = getattr(tesseract_geometry, fn)("sphere_p25m.stl", SPHERE_STL.read_bytes())
    assert len(meshes) == 1
    assert type(meshes[0]) is cls
    assert hasattr(tesseract_geometry, fn)


def test_create_mesh_from_bytes_outlives_the_buffer():
    data = SPHERE_STL.read_bytes()
    meshes = tesseract_geometry.createMeshFromBytes("sphere_p25m.stl", data)
    expected = np.array(meshes[0].getVertices())
    del data
    gc.collect()
    nptest.assert_array_equal(np.array(meshes[0].getVertices()), expected)


MATERIAL_DAE = get_tesseract_support_path() / "meshes/tesseract_material_mesh.dae"
# The flags the URDF parser passes for a visual mesh (urdf/src/mesh.cpp:84-85 @ 0.35.0).
URDF_VISUAL_FLAGS = dict(flatten=True, normals=True, vertex_colors=True, material_and_texture=True)


def _urdf_visual_meshes(name):
    urdf = f"""
<robot name="visual" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">
  <link name="world"/>
  <joint name="mesh_joint" type="fixed">
    <parent link="world"/>
    <child link="mesh_link"/>
  </joint>
  <link name="mesh_link">
    <visual>
      <geometry>
        <mesh filename="package://tesseract/support/meshes/{name}"/>
      </geometry>
    </visual>
  </link>
</robot>
"""
    scene = tesseract_urdf.parseURDFString(urdf, TesseractSupportResourceLocator())
    (visual,) = scene.getLink("mesh_link").visual
    return visual.geometry.getMeshes()


def _mesh_summary(meshes):
    return [
        (
            m.getFaceCount(),
            m.getVertexCount(),
            len(m.getNormals()),
            tuple(np.round(m.getMaterial().getBaseColorFactor(), 6)),
        )
        for m in meshes
    ]


def test_create_mesh_from_path_flags_match_urdf_visual():
    meshes = tesseract_geometry.createMeshFromPath(str(MATERIAL_DAE), **URDF_VISUAL_FLAGS)
    assert _mesh_summary(meshes) == _mesh_summary(_urdf_visual_meshes(MATERIAL_DAE.name))


def test_create_mesh_flags_default_false():
    for m in tesseract_geometry.createMeshFromPath(str(MATERIAL_DAE)):
        assert m.getNormals() is None
        assert m.getVertexColors() is None
        assert m.getMaterial() is None
        assert m.getTextures() is None


def test_create_mesh_from_resource_and_bytes_flags_match_path():
    expected = _mesh_summary(
        tesseract_geometry.createMeshFromPath(str(MATERIAL_DAE), **URDF_VISUAL_FLAGS)
    )
    resource = tesseract_common.BytesResource(MATERIAL_DAE.name, MATERIAL_DAE.read_bytes())
    from_resource = tesseract_geometry.createMeshFromResource(resource, **URDF_VISUAL_FLAGS)
    assert _mesh_summary(from_resource) == expected
    from_bytes = tesseract_geometry.createMeshFromBytes(
        MATERIAL_DAE.name, MATERIAL_DAE.read_bytes(), **URDF_VISUAL_FLAGS
    )
    assert _mesh_summary(from_bytes) == expected


@pytest.mark.parametrize(
    "fn",
    [
        "createConvexMeshFromPath",
        "createConvexMeshFromResource",
    ],
)
def test_create_mesh_instances_accept_flags(fn):
    source = (
        str(SPHERE_STL)
        if fn.endswith("Path")
        else tesseract_common.BytesResource(SPHERE_STL.name, SPHERE_STL.read_bytes())
    )
    meshes = getattr(tesseract_geometry, fn)(
        source, normals=True, vertex_colors=False, material_and_texture=False
    )
    assert len(meshes) == 1


def test_point_cloud_point_is_nested():
    """#209: the point type is bound where C++ declares it, PointCloud::Point (octree_utils.h:40)."""
    Point = tesseract_geometry.PointCloud.Point
    p = Point(1.0, 2.0, 3.0)
    assert (p.x, p.y, p.z) == (1.0, 2.0, 3.0)
    assert not hasattr(tesseract_geometry, "PointCloudPoint")


def test_point_cloud_points_round_trip_through_create_octree():
    Point = tesseract_geometry.PointCloud.Point
    pc = tesseract_geometry.PointCloud()
    pc.points = [Point(0.0, 0.0, 0.0), Point(0.1, 0.0, 0.0), Point(0.0, 0.1, 0.0)]
    assert [(p.x, p.y, p.z) for p in pc.points] == [
        (0.0, 0.0, 0.0),
        (0.1, 0.0, 0.0),
        (0.0, 0.1, 0.0),
    ]
    ot = tesseract_geometry.createOctree(pc, 0.05, True, True)
    assert ot.getNumLeafNodes() == 3


def test_point_cloud_add_point_makes_a_nested_point():
    pc = tesseract_geometry.PointCloud()
    pc.addPoint(1.0, 2.0, 3.0)
    assert type(pc.points[0]) is tesseract_geometry.PointCloud.Point


def test_distance_lower_bound_tells_far_from_unknown():
    dense = tesseract_geometry.SignedDistanceField(
        SDF_MIN, SDF_MAX, SDF_DIMS, _sphere_grid().ravel(order="F")
    )
    sparse = tesseract_geometry.SignedDistanceField(_sphere_nvdb(17), 0.0)
    inside, outside = np.array([0.75, 0.0, 0.0]), np.array([5.0, 5.0, 5.0])
    for field in (dense, sparse):
        bound, answered = field.getDistanceLowerBound(inside)
        assert answered is True
        assert bound == field.getDistance(inside)
        assert field.getDistanceLowerBound(outside) == (-np.inf, False)


def test_may_answer_in_a_box():
    sparse = tesseract_geometry.SignedDistanceField(_sphere_nvdb(17), 0.0)
    assert sparse.mayAnswerIn(np.full(3, -0.5), np.full(3, 0.5)) is True
    assert sparse.mayAnswerIn(box_min=np.full(3, 5.0), box_max=np.full(3, 6.0)) is False
