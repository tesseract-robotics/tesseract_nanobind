"""visual_to_trimesh: tesseract geometry in the visual frame."""

import io
import json
import struct
from pathlib import Path

import numpy as np
import pytest
from PIL import Image
from trimesh.proximity import closest_point_naive
from trimesh.visual.texture import TextureVisuals

from tesseract_robotics import geometry as tg
from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import ContactRequest, ContactResultMap, makeConvexMesh
from tesseract_robotics.common import BytesResource, GeneralResourceLocator
from tesseract_robotics.environment import Environment
from tesseract_robotics.examples.pointcloud_octree_collision_example import build_octree_obstacle
from tesseract_robotics.planning import Pose, convex_mesh_from_file, mesh_from_file
from tesseract_robotics.scene_graph import Material, Visual
from tesseract_robotics.viewer.errors import UnsupportedGeometryError
from tesseract_robotics.viewer.geometry import RGBA_BYTE_MAX, visual_to_trimesh

MESH_URDF = """
<robot name="mesh_viewer" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">
  <link name="world"/>
  <link name="dae_link">
    <visual><geometry>
      <mesh filename="package://tesseract/support/meshes/tesseract_material_mesh.dae"/>
    </geometry></visual>
  </link>
  <link name="stl_link">
    <visual><geometry>
      <mesh filename="package://tesseract/support/meshes/sphere_p25m.stl" scale="{scale}"/>
    </geometry></visual>
  </link>
  <joint name="j_dae" type="fixed"><parent link="world"/><child link="dae_link"/></joint>
  <joint name="j_stl" type="fixed"><parent link="world"/><child link="stl_link"/></joint>
</robot>
"""


# Unit-normal agreement [-]: float32 storage in tesseract (~6e-8) with headroom.
NORMAL_ATOL = 1e-6


def _visual(geometry, material=None):
    visual = Visual()
    visual.geometry = geometry
    if material is not None:
        visual.material = material
    return visual


def _mesh_env(scale=(1.0, 1.0, 1.0)):
    env = Environment()
    urdf = MESH_URDF.format(scale=" ".join(str(s) for s in scale))
    assert env.init(urdf, GeneralResourceLocator(paths=[get_tesseract_resource_path()]))
    return env


def _base_color(mesh):
    return np.asarray(mesh.visual.material.baseColorFactor)


def test_box_bounds():
    (mesh,) = visual_to_trimesh(_visual(tg.Box(1.0, 2.0, 3.0)), "l")
    np.testing.assert_allclose(mesh.bounds, [[-0.5, -1.0, -1.5], [0.5, 1.0, 1.5]])


def test_cylinder_z_aligned_and_centred():
    (mesh,) = visual_to_trimesh(_visual(tg.Cylinder(0.1, 2.0)), "l")
    np.testing.assert_allclose(mesh.bounds[:, 2], [-1.0, 1.0])


def test_cone_centred_on_origin():
    (mesh,) = visual_to_trimesh(_visual(tg.Cone(0.1, 2.0)), "l")
    np.testing.assert_allclose(mesh.bounds[:, 2], [-1.0, 1.0])


def test_capsule_length_is_cylinder_part():
    (mesh,) = visual_to_trimesh(_visual(tg.Capsule(0.1, 1.0)), "l")
    np.testing.assert_allclose(mesh.bounds[:, 2], [-0.6, 0.6])


def test_sphere_radius():
    (mesh,) = visual_to_trimesh(_visual(tg.Sphere(0.25)), "l")
    np.testing.assert_allclose(np.linalg.norm(mesh.vertices, axis=1), 0.25)


def test_mesh_scale_applied():
    def extents(scale):
        (visual,) = _mesh_env(scale).getLink("stl_link").visual
        (mesh,) = visual_to_trimesh(visual, "stl_link")
        return mesh.extents

    np.testing.assert_allclose(extents((2.0, 2.0, 2.0)), 2.0 * extents((1.0, 1.0, 1.0)))


def _stl_mesh(scale):
    (visual,) = _mesh_env(scale).getLink("stl_link").visual
    (mesh,) = visual_to_trimesh(visual, "stl_link")
    return visual.geometry, mesh


def test_mesh_keeps_tesseract_normals():
    """Authored normals, not face-averaged ones: on IRB2400 link_6 they differ by ~0.07."""
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    urdf = locator.locateResource("package://tesseract/support/urdf/abb_irb2400.urdf")
    env = Environment()
    assert env.init(Path(urdf.getFilePath()), locator)
    (visual,) = env.getLink("link_6").visual
    (mesh,) = visual_to_trimesh(visual, "link_6")
    np.testing.assert_allclose(
        mesh.vertex_normals,
        np.asarray(visual.geometry.getNormals()).reshape(-1, 3),
        atol=NORMAL_ATOL,
    )


# Two triangles; the second is degenerate (zero area), so its lone vertex has no normal.
TWO_TRIANGLES = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [2.0, 0.0, 0.0]]
TWO_TRIANGLE_FACES = np.array([3, 0, 1, 2, 3, 1, 3, 1], dtype=np.int32)


SCALED_DAE_URDF = """
<robot name="scaled_dae" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">
  <link name="world"/>
  <link name="dae_link">
    <visual><geometry>
      <mesh filename="package://tesseract/support/meshes/tesseract_material_mesh.dae" scale="{scale}"/>
    </geometry></visual>
  </link>
  <joint name="j_dae" type="fixed"><parent link="world"/><child link="dae_link"/></joint>
</robot>
"""


def _raw_dae_normals(scale):
    env = Environment()
    assert env.init(
        SCALED_DAE_URDF.format(scale=scale),
        GeneralResourceLocator(paths=[get_tesseract_resource_path()]),
    )
    (visual,) = env.getLink("dae_link").visual
    return np.vstack(
        [np.asarray(m.getNormals()).reshape(-1, 3) for m in visual.geometry.getMeshes()]
    )


def test_parser_stores_normals_of_the_scaled_surface():
    """What the viewer relies on: tesseract maps a normal by the inverse scale and normalizes it."""
    expected = _raw_dae_normals("1 1 1") / np.array([1.0, 2.0, 3.0])
    expected /= np.linalg.norm(expected, axis=1, keepdims=True)
    np.testing.assert_allclose(_raw_dae_normals("1 2 3"), expected, atol=NORMAL_ATOL)


def test_mesh_normals_are_not_scaled_again():
    """A mesh's normals are those of its scaled surface; `getScale()` only records the scale."""
    # Authored smooth normals: one per vertex, not per face, so they are kept.
    n = np.array([[1.0, 1.0, 1.0], [1.0, -1.0, 2.0], [-1.0, 2.0, 1.0], [2.0, 1.0, -1.0]])
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    mesh = tg.Mesh(TWO_TRIANGLES, TWO_TRIANGLE_FACES, scale=[1.0, 2.0, 3.0], normals=list(n))
    (result,) = visual_to_trimesh(_visual(mesh), "l")
    np.testing.assert_allclose(result.vertex_normals, n, atol=NORMAL_ATOL)


def _glb_attributes(mesh):
    glb = mesh.export(file_type="glb")
    header_len = struct.unpack_from("<I", glb, 12)[0]
    return json.loads(glb[20 : 20 + header_len])["meshes"][0]["primitives"][0]["attributes"]


def test_all_zero_normals_mean_no_normals():
    """A file without normals (car_seat end_effector_simple.stl) comes back all zero; it is
    auto-smoothed like a faceted file."""
    mesh = tg.Mesh(TWO_TRIANGLES, TWO_TRIANGLE_FACES, normals=[[0.0, 0.0, 0.0]] * 4)
    (result,) = visual_to_trimesh(_visual(mesh), "l")
    assert "NORMAL" in _glb_attributes(result)
    assert np.isfinite(result.vertex_normals).all()


def test_zero_normal_on_degenerate_face_stays_finite():
    """NaN normals cost the browser its WebGL context; a zero normal must not become one."""
    normals = [[0.0, 0.0, 1.0]] * 3 + [[0.0, 0.0, 0.0]]
    mesh = tg.Mesh(TWO_TRIANGLES, TWO_TRIANGLE_FACES, normals=normals)
    (result,) = visual_to_trimesh(_visual(mesh), "l")
    assert np.isfinite(result.vertex_normals).all()
    np.testing.assert_allclose(result.vertex_normals[:3], [[0.0, 0.0, 1.0]] * 3)


def test_mesh_normals_reach_the_glb():
    _, mesh = _stl_mesh((1.0, 1.0, 1.0))
    glb = mesh.export(file_type="glb")
    header_len = struct.unpack_from("<I", glb, 12)[0]
    gltf = json.loads(glb[20 : 20 + header_len])
    assert "NORMAL" in gltf["meshes"][0]["primitives"][0]["attributes"]


def test_compound_mesh_one_per_submesh():
    (visual,) = _mesh_env().getLink("dae_link").visual
    meshes = visual_to_trimesh(visual, "dae_link")
    assert len(meshes) == len(visual.geometry.getMeshes())


def test_mesh_keeps_own_material_over_default():
    (visual,) = _mesh_env().getLink("dae_link").visual
    sub = visual.geometry.getMeshes()[1]
    expected = np.round(sub.getMaterial().getBaseColorFactor() * RGBA_BYTE_MAX)
    np.testing.assert_array_equal(_base_color(visual_to_trimesh(visual, "dae_link")[1]), expected)


def test_visual_color_overrides_mesh_material():
    (visual,) = _mesh_env().getLink("dae_link").visual
    visual.material = Material("tint")
    visual.material.color = np.array([1.0, 0.0, 0.0, 1.0])
    for mesh in visual_to_trimesh(visual, "dae_link"):
        np.testing.assert_array_equal(_base_color(mesh), [255, 0, 0, 255])


def _tinted_box(alpha):
    material = Material("tint")
    material.color = np.array([0.8, 0.0, 0.0, alpha])
    return visual_to_trimesh(_visual(tg.Box(1.0, 1.0, 1.0), material), "l")[0]


def _glb_material(mesh):
    glb = mesh.export(file_type="glb")
    json_length = struct.unpack_from("<I", glb, 12)[0]
    return json.loads(glb[20 : 20 + json_length])["materials"][0]


def test_a_translucent_color_reaches_the_glb_as_blended():
    # glTF ignores alpha unless alphaMode says otherwise: a 5 % estop zone hid the robot in it.
    assert _glb_material(_tinted_box(0.05))["alphaMode"] == "BLEND"


def test_an_opaque_color_stays_opaque():
    assert _glb_material(_tinted_box(1.0)).get("alphaMode", "OPAQUE") == "OPAQUE"


def test_textured_mesh_keeps_uv():
    (visual,) = _mesh_env().getLink("dae_link").visual
    textured = [
        m
        for m, sub in zip(visual_to_trimesh(visual, "dae_link"), visual.geometry.getMeshes())
        if sub.getTextures()
    ]
    assert textured
    assert isinstance(textured[0].visual, TextureVisuals)
    assert textured[0].visual.uv.shape == (len(textured[0].vertices), 2)
    assert textured[0].visual.material.baseColorTexture is not None


def _texture(color, texture_type):
    png = io.BytesIO()
    Image.new("RGB", (1, 1), color).save(png, format="PNG")
    uvs = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]]
    return tg.MeshTexture(BytesResource("texture.png", png.getvalue()), uvs, texture_type)


def _textured_mesh(*textures):
    return tg.Mesh(
        TWO_TRIANGLES,
        TWO_TRIANGLE_FACES,
        mesh_material=tg.MeshMaterial(),
        mesh_textures=list(textures),
    )


def test_the_base_color_texture_is_the_color():
    """A glTF mesh lists a texture per material slot; only one of them is its colour."""
    normal_map = _texture((128, 128, 255), tg.MeshTextureType.NORMAL)
    red = _texture((255, 0, 0), tg.MeshTextureType.BASE_COLOR)
    (result,) = visual_to_trimesh(_visual(_textured_mesh(normal_map, red)), "l")
    assert result.visual.material.baseColorTexture.getpixel((0, 0)) == (255, 0, 0)


def test_a_mesh_with_only_a_normal_map_has_no_color_texture():
    normal_map = _texture((128, 128, 255), tg.MeshTextureType.NORMAL)
    (result,) = visual_to_trimesh(_visual(_textured_mesh(normal_map)), "l")
    assert result.visual.material.baseColorTexture is None


def test_a_texture_is_a_base_color_texture_by_default():
    texture = tg.MeshTexture(BytesResource("t.png", b""), [[0.0, 0.0]])
    assert texture.getType() == tg.MeshTextureType.BASE_COLOR


def test_octree_voxel_count():
    points = np.array([[0.0, 0.0, 0.0], [0.5, 0.5, 0.5]])
    octree = build_octree_obstacle(points, resolution=0.1)
    (mesh,) = visual_to_trimesh(_visual(octree), "pcd_octree")
    assert len(mesh.faces) == 12 * octree.calcNumSubShapes()


def test_unsupported_raises():
    with pytest.raises(UnsupportedGeometryError, match="Plane.*'floor'"):
        visual_to_trimesh(_visual(tg.Plane(0.0, 0.0, 1.0, 0.0)), "floor")


def _folded_strip(fold_deg):
    """Two triangles hinged on the x axis, unshared vertices, facet normals (an STL)."""
    t = np.radians(fold_deg)
    a = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 1.0, 0.0]])
    b = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.5, -np.cos(t), np.sin(t)]])
    vertices = np.vstack([a, b])
    normals = []
    for tri in (a, b):
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0])
        normals += [n / np.linalg.norm(n)] * 3
    faces = np.array([3, 0, 1, 2, 3, 3, 4, 5], dtype=np.int32)
    return tg.Mesh(list(vertices), faces, normals=normals), np.array(normals[::3])


def _normals_at_hinge(result):
    on_hinge = np.isclose(result.vertices[:, 1], 0.0) & np.isclose(result.vertices[:, 2], 0.0)
    return result.vertex_normals[on_hinge]


def test_faceted_mesh_is_smooth_shaded_below_the_crease_angle():
    mesh, (n_a, n_b) = _folded_strip(fold_deg=10.0)
    (result,) = visual_to_trimesh(_visual(mesh), "l")
    hinge = _normals_at_hinge(result)
    expected = (n_a + n_b) / np.linalg.norm(n_a + n_b)
    np.testing.assert_allclose(hinge, np.tile(expected, (len(hinge), 1)), atol=NORMAL_ATOL)


def test_faceted_mesh_keeps_creases():
    mesh, (n_a, n_b) = _folded_strip(fold_deg=90.0)
    (result,) = visual_to_trimesh(_visual(mesh), "l")
    hinge = _normals_at_hinge(result)
    for n in hinge:
        assert np.isclose(abs(n @ n_a), 1.0) or np.isclose(abs(n @ n_b), 1.0)


def test_materials_are_double_sided():
    """Sheet-metal meshes (car_seat car.stl) mix windings; one-sided materials punch holes."""
    mesh, _ = _folded_strip(fold_deg=10.0)
    (result,) = visual_to_trimesh(_visual(mesh), "l")
    assert result.visual.material.doubleSided


# Angle-weighted normals vs the true radial on a level-3 icosphere [-]: 4.6e-3 measured
# (0.26 deg), the facet averaging itself.
SPHERE_NORMAL_ATOL = 5e-3


def test_sphere_has_smooth_radial_normals():
    (mesh,) = visual_to_trimesh(_visual(tg.Sphere(0.25)), "l")
    assert "NORMAL" in _glb_attributes(mesh)
    np.testing.assert_allclose(mesh.vertex_normals, mesh.vertices / 0.25, atol=SPHERE_NORMAL_ATOL)


def test_cylinder_side_is_smooth_and_cap_edges_stay_creased():
    (mesh,) = visual_to_trimesh(_visual(tg.Cylinder(0.1, 2.0)), "l")
    assert "NORMAL" in _glb_attributes(mesh)
    z_axis_component = np.abs(mesh.vertex_normals[:, 2])
    # Every vertex belongs to a side patch (radial) or a cap patch (+-z), nothing between.
    is_side = np.isclose(z_axis_component, 0.0, atol=NORMAL_ATOL)
    is_cap = np.isclose(z_axis_component, 1.0, atol=NORMAL_ATOL)
    assert (is_side | is_cap).all()
    radial = mesh.vertices[is_side, :2] / 0.1
    np.testing.assert_allclose(mesh.vertex_normals[is_side, :2], radial, atol=NORMAL_ATOL)


@pytest.mark.parametrize(
    "geometry", [tg.Capsule(0.1, 1.0), tg.Cone(0.1, 2.0)], ids=["capsule", "cone"]
)
def test_curved_primitives_carry_normals(geometry):
    (mesh,) = visual_to_trimesh(_visual(geometry), "l")
    assert "NORMAL" in _glb_attributes(mesh)
    assert np.isfinite(mesh.vertex_normals).all()


def test_box_stays_flat_shaded():
    """No normals on the wire: the browser's flat shading is exactly a box's creases."""
    (mesh,) = visual_to_trimesh(_visual(tg.Box(1.0, 2.0, 3.0)), "l")
    assert "NORMAL" not in _glb_attributes(mesh)


def test_convex_file_viewer_and_collision_agree(tmp_path, make_discrete_manager):
    # Dent the face x+y+z=4 of a tetrahedron inward to (1,1,1).
    path = tmp_path / "dent.obj"
    path.write_text(
        "v 0 0 0\nv 4 0 0\nv 0 4 0\nv 0 0 4\nv 1 1 1\n"
        "f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 5\nf 3 4 5\nf 4 2 5\n"
    )
    raw = mesh_from_file(path)
    hull = makeConvexMesh(raw)
    # The probe straddles the hull face, clear of all three dent triangles.
    center, radius = (2, 1, 1), 0.125
    for shape, touches in ((raw, False), (hull, True), (convex_mesh_from_file(path), True)):
        manager = make_discrete_manager()
        origin = Pose()
        assert manager.addCollisionObject("part", 0, [shape], [origin])
        assert manager.addCollisionObject("probe", 0, [tg.Sphere(radius)], [origin])
        manager.setActiveCollisionObjects(["probe"])
        manager.setCollisionObjectsTransform("part", origin)
        manager.setCollisionObjectsTransform("probe", Pose.from_xyz(center))
        contacts = ContactResultMap()
        manager.contactTest(contacts, ContactRequest())
        assert (not contacts.empty()) == touches

        (surface,) = visual_to_trimesh(_visual(shape), "part")
        _, distances, _ = closest_point_naive(surface, [center])
        assert (distances[0] < radius) == touches
        assert len(surface.faces) == (4 if touches else 6)
