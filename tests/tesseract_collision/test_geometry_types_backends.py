"""Every geometry type on every contact manager, with one expected outcome per manager (#486).

`SUPPORT` holds, for each geometry type the bindings expose (an octree once per sub-shape type),
what each manager of the matrix does with it: reports the analytic contact, or what it does
instead. A continuous manager has two outcomes: the geometry as the cast (swept) link, and the
geometry as a static link that a swept probe passes. docs/user-guide/collision.md prints the table
`support_table_markdown` renders from `SUPPORT`, and a test keeps the two equal.

The scene is the same for every type: the geometry at the origin and a probe sphere of
`PROBE_RADIUS` on the vertical line through `Scene.foot`, below the geometry, `gap` metres from
its surface (negative: penetrating). A discrete manager checks the two in place; a continuous one
sweeps one of them along x across the other, which leaves the distance to the swept hull the same
as at the midpoint.

Cells marked `Outcome.CRASHES` kill the process, as does FCL's plane inside a positive margin.
`CRASHES_ON` says which call does not return; test_geometry_types_crashes.py runs each one in a
child interpreter and asserts that it dies there, so a fix upstream fails it until the cell
changes.
"""

import enum
import re
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import NamedTuple

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    makeConvexMesh,
)
from tesseract_robotics.common import CollisionMarginData, Isometry3d
from tesseract_robotics.geometry import (
    Box,
    Capsule,
    CompoundMesh,
    Cone,
    Cylinder,
    Geometry,
    GeometryType,
    OcTree,
    Octree,
    OctreeSubType,
    Plane,
    PolygonMesh,
    Sphere,
    createConvexMeshFromPath,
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
    CONTINUOUS_MANAGERS,
    FCL_DISCRETE_BVH,
    MANAGERS,
    ContactManager,
)

MESHES = get_tesseract_support_path() / "meshes"
DOCS_PAGE = Path(__file__).parents[2] / "docs" / "user-guide" / "collision.md"

# [m] Radius of the probe sphere.
PROBE_RADIUS = 0.1
# [m] Probe-to-surface gaps: 5 cm penetration, 3 cm apart (inside MARGIN), 20 cm apart (outside).
OVERLAP_GAP = -0.05
NEAR_GAP = 0.03
APART_GAP = 0.2
# [m] Contact margin of the NEAR_GAP and APART_GAP checks: NEAR_GAP < MARGIN < APART_GAP.
MARGIN = 0.05
# [m] Half-length of a sweep along x; the probe stays below the geometry throughout.
SWEEP_HALF = 0.5
# [m] Upstream's EXPECT_NEAR bound on a primitive's distance (collision_box_sphere_unit.hpp:166).
DISTANCE_TOL_M = 0.001
# [m] Upstream's bound on a 16-sample sphere field's distance
# (tesseract/collision/test/collision_signed_distance_field_unit.cpp:116). It bounds the field's
# trilinear interpolation (samples 0.133 m apart), not the solver, which iterates to a 1e-4 m step.
# Bullet and FCL answer a field pair through tesseract's implicit SDF solver
# (tesseract_convex_sdf_algorithm.cpp:127, fcl_utils.cpp processImplicitSDFPair), and so does Coal
# (#496), so one bound holds for all three.
SDF_DISTANCE_TOL_M = 0.02

# [m] The 0.25 m sphere mesh: its vertices on the z axis lie on the sphere, so the distance from a
# point on that axis below it is exact.
SPHERE_MESH_RADIUS = 0.25
# [m] Upstream's sphere field: f(p) = |p| - 0.5 sampled over [-1, 1]^3 at 16 samples per axis
# (collision_signed_distance_field_unit.cpp:44-50).
SDF_RADIUS = 0.5
SDF_HALF_EDGE = 1.0
SDF_SAMPLES = 16
# [m] box_2m.bt: a 2 m cube as eight occupied 1 m nodes centred at (+-0.5, +-0.5, +-0.5).
OCTREE_NODE = 1.0
OCTREE_CENTRE = OCTREE_NODE / 2
# [m] Radius of the sphere Bullet puts in each node: half the node edge inside it, half the face
# diagonal around it (bullet_utils.cpp, createShapePrimitive(Octree)).
OCTREE_SPHERE_INSIDE_RADIUS = OCTREE_NODE / 2
OCTREE_SPHERE_OUTSIDE_RADIUS = float(np.sqrt(2 * (OCTREE_NODE / 2) ** 2))


class Outcome(enum.Enum):
    """What a manager does with a geometry; the value is the docs table's cell."""

    # In collision when overlapping, the separation inside the margin, nothing outside it.
    CONTACT = "yes"
    # As CONTACT, but a separation is reported only up to half the margin.
    HALF_MARGIN = "half margin"
    # Separations are right; a penetration is missed at zero margin and reported with distance 0
    # at a positive margin.
    NO_DEPTH = "no depth"
    # Right at zero margin; with a positive margin, a penetration or a separation within about
    # half the margin crashes (CRASHES_ON).
    ZERO_MARGIN_ONLY = "zero margin only"
    # addCollisionObject returns True and the object is listed, but no contact is ever reported.
    IGNORED = "ignored"
    # addCollisionObject raises.
    ADD_RAISES = "add raises"
    # setActiveCollisionObjects raises, naming the link.
    ACTIVATE_RAISES = "activate raises"
    # setCollisionObjectsTransformCast, which sweeps the link, raises naming the link.
    SWEEP_RAISES = "sweep raises"
    # contactTest raises.
    CHECK_RAISES = "check raises"
    # The process dies (SIGSEGV); run in a child process (test_geometry_types_crashes.py).
    CRASHES = "crashes"


class Cast(NamedTuple):
    """A continuous manager's outcomes: the geometry swept, and the geometry static."""

    swept: Outcome
    static: Outcome


class Role(enum.Enum):
    BOTH_ACTIVE = "both active"
    SWEPT = "geometry swept"
    STATIC = "probe swept"


class Variant(enum.Enum):
    """Rows beyond one per type, where a type's members change the outcome."""

    COMPOUND_OF_MESHES = "CompoundMesh of Mesh"


@dataclass(frozen=True)
class Scene:
    """A geometry and where the probe sits relative to it.

    Attributes:
        make: Builds the geometry, its frame at the origin.
        extent: [m] Depth of the geometry's lowest point below the origin on the probe's line.
        foot: [m] (x, y) of the probe's vertical line.
        tol: [m] Bound on a reported distance against the gap.
        exact_depth: Whether a penetration depth is checked against OVERLAP_GAP; a concave mesh's
            depth depends on how the backend splits it, so it is checked only to be a contact.
    """

    make: Callable[[], Geometry]
    extent: float
    foot: tuple[float, float] = (0.0, 0.0)
    tol: float = DISTANCE_TOL_M
    exact_depth: bool = True


def _sphere_mesh():
    return createMeshFromPath(str(MESHES / "sphere_p25m.ply"))[0]


def _polygon_mesh():
    mesh = _sphere_mesh()
    return PolygonMesh(mesh.getVertices(), mesh.getFaces())


def _compound_of_convex_meshes():
    # Upstream's compound is of convex meshes (collision_compound_mesh_sphere_unit.hpp:27-30).
    (hull,) = createConvexMeshFromPath(str(MESHES / "sphere_p25m.ply"))
    return CompoundMesh([hull, makeConvexMesh(_sphere_mesh())])


def _compound_of_meshes():
    return CompoundMesh([_sphere_mesh(), _sphere_mesh()])


def _sphere_field():
    return createDiscreteSignedDistanceField(
        lambda p: float(np.linalg.norm(p)) - SDF_RADIUS,
        [-SDF_HALF_EDGE] * 3,
        [SDF_HALF_EDGE] * 3,
        [SDF_SAMPLES] * 3,
    )


def _octree(sub_type):
    return lambda: Octree(OcTree(str(MESHES / "box_2m.bt")), sub_type)


# Below a node's centre, so the nearest part of the octree is that node's box or sphere.
OCTREE_FOOT = (OCTREE_CENTRE, OCTREE_CENTRE)

type Row = GeometryType | OctreeSubType | Variant

SCENES: dict[Row, Scene] = {
    GeometryType.SPHERE: Scene(lambda: Sphere(0.25), 0.25),
    GeometryType.BOX: Scene(lambda: Box(0.5, 0.5, 0.5), 0.25),
    GeometryType.CYLINDER: Scene(lambda: Cylinder(0.25, 0.5), 0.25),
    GeometryType.CAPSULE: Scene(lambda: Capsule(0.25, 0.5), 0.5),
    GeometryType.CONE: Scene(lambda: Cone(0.25, 0.5), 0.25),
    GeometryType.PLANE: Scene(lambda: Plane(0, 0, 1, 0), 0.0),
    GeometryType.MESH: Scene(_sphere_mesh, SPHERE_MESH_RADIUS, exact_depth=False),
    GeometryType.CONVEX_MESH: Scene(lambda: makeConvexMesh(_sphere_mesh()), SPHERE_MESH_RADIUS),
    GeometryType.POLYGON_MESH: Scene(_polygon_mesh, SPHERE_MESH_RADIUS, exact_depth=False),
    GeometryType.COMPOUND_MESH: Scene(_compound_of_convex_meshes, SPHERE_MESH_RADIUS),
    Variant.COMPOUND_OF_MESHES: Scene(_compound_of_meshes, SPHERE_MESH_RADIUS, exact_depth=False),
    GeometryType.SIGNED_DISTANCE_FIELD: Scene(_sphere_field, SDF_RADIUS, tol=SDF_DISTANCE_TOL_M),
    OctreeSubType.BOX: Scene(_octree(OctreeSubType.BOX), OCTREE_NODE, OCTREE_FOOT),
    OctreeSubType.SPHERE_INSIDE: Scene(
        _octree(OctreeSubType.SPHERE_INSIDE),
        OCTREE_CENTRE + OCTREE_SPHERE_INSIDE_RADIUS,
        OCTREE_FOOT,
    ),
    OctreeSubType.SPHERE_OUTSIDE: Scene(
        _octree(OctreeSubType.SPHERE_OUTSIDE),
        OCTREE_CENTRE + OCTREE_SPHERE_OUTSIDE_RADIUS,
        OCTREE_FOOT,
    ),
}

O = Outcome  # noqa: E741
_EVERYWHERE = {
    BULLET_DISCRETE_BVH: O.CONTACT,
    BULLET_DISCRETE_SIMPLE: O.CONTACT,
    FCL_DISCRETE_BVH: O.CONTACT,
    COAL_DISCRETE_BVH: O.CONTACT,
    BULLET_CAST_BVH: Cast(O.CONTACT, O.CONTACT),
    BULLET_CAST_SIMPLE: Cast(O.CONTACT, O.CONTACT),
    COAL_CAST_BVH: Cast(O.CONTACT, O.CONTACT),
}
_BULLET_ONLY = {
    BULLET_DISCRETE_BVH: O.CONTACT,
    BULLET_DISCRETE_SIMPLE: O.CONTACT,
    FCL_DISCRETE_BVH: O.IGNORED,
    COAL_DISCRETE_BVH: O.IGNORED,
    BULLET_CAST_BVH: Cast(O.CONTACT, O.CONTACT),
    BULLET_CAST_SIMPLE: Cast(O.CONTACT, O.CONTACT),
    COAL_CAST_BVH: Cast(O.IGNORED, O.IGNORED),
}
# One row per geometry type (an octree per sub-shape type), one cell per manager. Measured on
# macOS arm64; the outcomes, not the last bits of a distance, are what every platform must match.
SUPPORT: dict[Row, dict[str, Outcome | Cast]] = {
    GeometryType.SPHERE: _EVERYWHERE,
    GeometryType.BOX: _EVERYWHERE,
    GeometryType.CYLINDER: _EVERYWHERE,
    GeometryType.CAPSULE: _EVERYWHERE,
    GeometryType.CONE: _EVERYWHERE,
    GeometryType.PLANE: {
        BULLET_DISCRETE_BVH: O.CRASHES,
        BULLET_DISCRETE_SIMPLE: O.CRASHES,
        FCL_DISCRETE_BVH: O.ZERO_MARGIN_ONLY,
        COAL_DISCRETE_BVH: O.HALF_MARGIN,
        BULLET_CAST_BVH: Cast(O.CRASHES, O.CRASHES),
        BULLET_CAST_SIMPLE: Cast(O.CRASHES, O.CRASHES),
        COAL_CAST_BVH: Cast(O.ACTIVATE_RAISES, O.CHECK_RAISES),
    },
    GeometryType.MESH: {
        **_EVERYWHERE,
        FCL_DISCRETE_BVH: O.NO_DEPTH,
        COAL_CAST_BVH: Cast(O.SWEEP_RAISES, O.CONTACT),
    },
    GeometryType.CONVEX_MESH: _EVERYWHERE,
    GeometryType.POLYGON_MESH: {
        BULLET_DISCRETE_BVH: O.CRASHES,
        BULLET_DISCRETE_SIMPLE: O.CRASHES,
        FCL_DISCRETE_BVH: O.IGNORED,
        COAL_DISCRETE_BVH: O.IGNORED,
        BULLET_CAST_BVH: Cast(O.CRASHES, O.CRASHES),
        BULLET_CAST_SIMPLE: Cast(O.CRASHES, O.CRASHES),
        COAL_CAST_BVH: Cast(O.IGNORED, O.IGNORED),
    },
    GeometryType.COMPOUND_MESH: _EVERYWHERE,
    Variant.COMPOUND_OF_MESHES: {
        **_EVERYWHERE,
        FCL_DISCRETE_BVH: O.NO_DEPTH,
        BULLET_CAST_BVH: Cast(O.IGNORED, O.CONTACT),
        BULLET_CAST_SIMPLE: Cast(O.IGNORED, O.CONTACT),
        COAL_CAST_BVH: Cast(O.SWEEP_RAISES, O.CONTACT),
    },
    GeometryType.SIGNED_DISTANCE_FIELD: {
        BULLET_DISCRETE_BVH: O.CONTACT,
        BULLET_DISCRETE_SIMPLE: O.CONTACT,
        FCL_DISCRETE_BVH: O.CONTACT,
        # Coal hands a pair with a field to tesseract's implicit SDF solver, as FCL does, and
        # refuses to sweep one (#496, tesseract_collision_coal#47).
        COAL_DISCRETE_BVH: O.CONTACT,
        BULLET_CAST_BVH: Cast(O.ADD_RAISES, O.ADD_RAISES),
        BULLET_CAST_SIMPLE: Cast(O.ADD_RAISES, O.ADD_RAISES),
        COAL_CAST_BVH: Cast(O.ACTIVATE_RAISES, O.CONTACT),
    },
    OctreeSubType.BOX: _EVERYWHERE,
    OctreeSubType.SPHERE_INSIDE: _BULLET_ONLY,
    OctreeSubType.SPHERE_OUTSIDE: _BULLET_ONLY,
}


class Crash(NamedTuple):
    """A crash: the manager call that does not return, and why."""

    call: str
    how: str


# How each crash reproduces: the cells marked CRASHES, and the crash ZERO_MARGIN_ONLY avoids.
# Keyed by row and a prefix of the manager names it applies to. test_geometry_types_crashes.py
# runs every one in a child process.
ADD = "addCollisionObject"
CHECK = "contactTest"
CRASHES_ON = {
    (GeometryType.PLANE, "Bullet"): Crash(
        ADD,
        "a link whose one shape is a Plane at the identity pose: Bullet has no plane shape, "
        "createShapePrimitive returns null and CollisionObjectWrapper dereferences it "
        "(tesseract bullet_utils.cpp:462-472, 510-512)",
    ),
    (GeometryType.POLYGON_MESH, "Bullet"): Crash(
        ADD, "the same null dereference for a PolygonMesh"
    ),
    (GeometryType.PLANE, FCL_DISCRETE_BVH): Crash(
        CHECK,
        "a margin above zero while a shape penetrates the Plane or lies within about half the "
        "margin of it",
    ),
}


def crash_for(row: Row, manager_name: str) -> Crash:
    """The one `CRASHES_ON` entry for `manager_name`'s cell in `row`."""
    (crash,) = [
        crash
        for (crash_row, prefix), crash in CRASHES_ON.items()
        if crash_row == row and manager_name.startswith(prefix)
    ]
    return crash


def _cell(row, manager_name, role):
    cell = SUPPORT[row][manager_name]
    if role is Role.BOTH_ACTIVE:
        assert isinstance(cell, Outcome)
        return cell
    assert isinstance(cell, Cast)
    return cell.swept if role is Role.SWEPT else cell.static


def _roles(manager_name):
    if manager_name in CONTINUOUS_MANAGERS:
        return (Role.SWEPT, Role.STATIC)
    return (Role.BOTH_ACTIVE,)


def _pose(x, y, z):
    matrix = np.eye(4)
    matrix[:3, 3] = [x, y, z]
    return Isometry3d(matrix)


def _probe_pose(scene, gap, dx=0.0):
    x, y = scene.foot
    return _pose(x + dx, y, -(scene.extent + PROBE_RADIUS + gap))


def _activate(manager, role):
    active = {
        Role.BOTH_ACTIVE: ["geometry", "probe"],
        Role.SWEPT: ["geometry"],
        Role.STATIC: ["probe"],
    }[role]
    manager.setActiveCollisionObjects(active)


def _place(manager, scene, role, gap):
    """Put the probe `gap` below the geometry; a continuous manager sweeps one across the other."""
    if role is Role.BOTH_ACTIVE:
        manager.setCollisionObjectsTransform("geometry", _pose(0, 0, 0))
        manager.setCollisionObjectsTransform("probe", _probe_pose(scene, gap))
    elif role is Role.SWEPT:
        manager.setCollisionObjectsTransform("probe", _probe_pose(scene, gap))
        manager.setCollisionObjectsTransformCast(
            "geometry", _pose(-SWEEP_HALF, 0, 0), _pose(SWEEP_HALF, 0, 0)
        )
    else:
        manager.setCollisionObjectsTransform("geometry", _pose(0, 0, 0))
        manager.setCollisionObjectsTransformCast(
            "probe", _probe_pose(scene, gap, -SWEEP_HALF), _probe_pose(scene, gap, SWEEP_HALF)
        )


def _distances(manager, margin):
    manager.setCollisionMarginData(CollisionMarginData(margin))
    result = ContactResultMap()
    manager.contactTest(result, ContactRequest(ContactTestType.CLOSEST))
    return sorted(contact.distance for contact in result.flattenCopyResults())


def _add(manager, name, geometry):
    return manager.addCollisionObject(name, 0, [geometry], [_pose(0, 0, 0)])


def _setup(make_manager, scene):
    manager: ContactManager = make_manager()
    assert _add(manager, "geometry", scene.make())
    assert _add(manager, "probe", Sphere(PROBE_RADIUS))
    return manager


def _overlap(manager, scene, role, margin):
    _place(manager, scene, role, OVERLAP_GAP)
    return _distances(manager, margin)


def _near(manager, scene, role, margin):
    _place(manager, scene, role, NEAR_GAP)
    return _distances(manager, margin)


def _apart(manager, scene, role):
    _place(manager, scene, role, APART_GAP)
    return _distances(manager, MARGIN)


def _check_contact(manager, scene, role):
    overlap = _overlap(manager, scene, role, 0.0)
    assert overlap, "the probe penetrates the geometry"
    if scene.exact_depth:
        assert abs(overlap[0] - OVERLAP_GAP) <= scene.tol, overlap
    else:
        assert overlap[0] <= 0.0, overlap
    near = _near(manager, scene, role, MARGIN)
    assert len(near) == 1, near
    assert abs(near[0] - NEAR_GAP) <= scene.tol, near
    assert _apart(manager, scene, role) == []


def _check_half_margin(manager, scene, role):
    overlap = _overlap(manager, scene, role, 0.0)
    assert len(overlap) == 1 and abs(overlap[0] - OVERLAP_GAP) <= scene.tol, overlap
    # NEAR_GAP lies between half the margin and the margin: missed. Doubling the margin puts it
    # inside the half, where the distance is right.
    assert NEAR_GAP > MARGIN / 2
    assert _near(manager, scene, role, MARGIN) == []
    near = _near(manager, scene, role, 2 * MARGIN)
    assert len(near) == 1 and abs(near[0] - NEAR_GAP) <= scene.tol, near
    assert _apart(manager, scene, role) == []


def _check_no_depth(manager, scene, role):
    assert _overlap(manager, scene, role, 0.0) == [], "a penetration at zero margin is missed"
    overlap = _overlap(manager, scene, role, MARGIN)
    assert len(overlap) == 1 and abs(overlap[0]) <= scene.tol, overlap
    near = _near(manager, scene, role, MARGIN)
    assert len(near) == 1 and abs(near[0] - NEAR_GAP) <= scene.tol, near
    assert _apart(manager, scene, role) == []


def _check_zero_margin_only(manager, scene, role):
    overlap = _overlap(manager, scene, role, 0.0)
    assert len(overlap) == 1 and abs(overlap[0] - OVERLAP_GAP) <= scene.tol, overlap
    _place(manager, scene, role, APART_GAP)
    assert _distances(manager, 0.0) == []


def _check_ignored(manager, scene, role):
    assert manager.hasCollisionObject("geometry")
    assert _overlap(manager, scene, role, MARGIN) == []
    # Control: a box as deep as the geometry, in its place, is reported at the same pose.
    manager.removeCollisionObject("geometry")
    edge = 2 * max(scene.extent, PROBE_RADIUS)
    assert _add(manager, "geometry", Box(edge, edge, edge))
    _activate(manager, role)
    assert _overlap(manager, scene, role, MARGIN), "the probe reaches a box in the geometry's place"


_CHECKS = {
    Outcome.CONTACT: _check_contact,
    Outcome.HALF_MARGIN: _check_half_margin,
    Outcome.NO_DEPTH: _check_no_depth,
    Outcome.ZERO_MARGIN_ONLY: _check_zero_margin_only,
    Outcome.IGNORED: _check_ignored,
}


def _run_cell(make_manager, scene, role, outcome):
    if outcome is Outcome.ADD_RAISES:
        with pytest.raises(RuntimeError, match="convex shapes"):
            _add(make_manager(), "geometry", scene.make())
        return
    manager = _setup(make_manager, scene)
    if outcome is Outcome.ACTIVATE_RAISES:
        with pytest.raises(RuntimeError, match="Link 'geometry'"):
            _activate(manager, role)
        return
    _activate(manager, role)
    if outcome is Outcome.SWEEP_RAISES:
        with pytest.raises(RuntimeError, match="Link 'geometry'"):
            _place(manager, scene, role, OVERLAP_GAP)
        return
    if outcome is Outcome.CHECK_RAISES:
        _place(manager, scene, role, OVERLAP_GAP)
        with pytest.raises(RuntimeError, match="Unsupported geometric shape"):
            _distances(manager, 0.0)
        return
    _CHECKS[outcome](manager, scene, role)


def _row_id(row):
    return f"{type(row).__name__}.{row.name}"


@pytest.mark.parametrize("row", list(SUPPORT), ids=_row_id)
def test_geometry_type_on_every_manager(make_manager, manager_name, row):
    """The geometry's outcome on this manager is the one `SUPPORT` holds, in every role."""
    for role in _roles(manager_name):
        outcome = _cell(row, manager_name, role)
        if outcome is not Outcome.CRASHES:  # test_geometry_types_crashes.py runs those
            _run_cell(make_manager, SCENES[row], role, outcome)


def test_every_geometry_type_has_a_row():
    """A geometry type or octree sub-shape type the bindings gain fails here until it has a row."""
    types = {row for row in SUPPORT if isinstance(row, GeometryType)}
    sub_types = {row for row in SUPPORT if isinstance(row, OctreeSubType)}
    assert types == set(GeometryType) - {GeometryType.UNINITIALIZED, GeometryType.OCTREE}
    assert sub_types == set(OctreeSubType)
    assert {row for row in SUPPORT if isinstance(row, Variant)} == set(Variant)
    assert set(SCENES) == set(SUPPORT)
    for row in SUPPORT.values():
        assert set(row) == set(MANAGERS)
        for name, cell in row.items():
            assert isinstance(cell, Cast) == (name in CONTINUOUS_MANAGERS)


def test_every_crash_is_described():
    """Each crashing cell has exactly one `CRASHES_ON` entry, and each entry a crashing cell."""
    used = set()
    for row, cells in SUPPORT.items():
        for name, cell in cells.items():
            outcomes = cell if isinstance(cell, Cast) else (cell,)
            if {Outcome.CRASHES, Outcome.ZERO_MARGIN_ONLY} & set(outcomes):
                used.add(crash_for(row, name))
    assert used == set(CRASHES_ON.values())


def test_scene_geometry_has_its_rows_type():
    """Each scene builds the type its row names, so a row cannot test another type."""
    for row, scene in SCENES.items():
        geometry = scene.make()
        if isinstance(row, OctreeSubType):
            assert geometry.getType() == GeometryType.OCTREE
            assert geometry.getSubType() == row
        elif isinstance(row, Variant):
            assert geometry.getType() == GeometryType.COMPOUND_MESH
        else:
            assert geometry.getType() == row


_LABELS = {
    GeometryType.CONVEX_MESH: "ConvexMesh",
    GeometryType.POLYGON_MESH: "PolygonMesh",
    GeometryType.COMPOUND_MESH: "CompoundMesh of ConvexMesh",
    GeometryType.SIGNED_DISTANCE_FIELD: "SignedDistanceField",
}


def _label(row):
    if isinstance(row, OctreeSubType):
        return f"Octree, {row.name}"
    if isinstance(row, Variant):
        return row.value
    return _LABELS.get(row, row.name.capitalize())


def _text(cell):
    if isinstance(cell, Cast):
        return f"{cell.swept.value} / {cell.static.value}"
    return cell.value


def support_table_markdown() -> str:
    """`SUPPORT` as the markdown table docs/user-guide/collision.md prints."""
    lines = [
        "| Geometry | " + " | ".join(f"`{name}`" for name in MANAGERS) + " |",
        "|---|" + "---|" * len(MANAGERS),
    ]
    for row, cells in SUPPORT.items():
        lines.append(f"| {_label(row)} | " + " | ".join(_text(cells[n]) for n in MANAGERS) + " |")
    return "\n".join(lines)


def test_docs_table_is_the_support_table():
    """The user guide's table is rendered from `SUPPORT`, cell for cell."""
    page = DOCS_PAGE.read_text(encoding="utf-8")
    table = support_table_markdown()
    assert table in page, f"docs/user-guide/collision.md must hold:\n{table}"
    assert len(re.findall(r"^\| Geometry \|", page, flags=re.MULTILINE)) == 1
