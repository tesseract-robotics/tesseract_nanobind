"""Tube, removable material, chuck and optics for the Viser laser-cutting example."""

from __future__ import annotations

import math
from typing import NewType

import numpy as np
import trimesh
import trimesh.visual
import viser
from numpy.typing import NDArray
from viser.transforms import SE3, SO3

from tesseract_robotics.viewer.errors import UnsupportedGeometryError

Metres = NewType("Metres", float)
TUBE_RADIUS = Metres(0.100)
WALL = Metres(0.008)
HOLE_RADIUS = Metres(0.038)
PITCH = Metres(0.140)
FOCAL_LENGTH = Metres(0.245)
CENTRES = tuple(Metres(i * PITCH) for i in range(-2, 3))
HALF_LENGTH = Metres(CENTRES[-1] + 0.10)
STANDOFF = Metres(0.052)
STEEL = (92, 113, 134)
IRON = (40, 54, 72)
COPPER = (211, 119, 62)
CERAMIC = (220, 227, 233)
CYAN = (20, 225, 219)
FACETS = 96
ALONG_Y = SE3.from_rotation(SO3.from_x_radians(-math.pi / 2)).as_matrix()


def _sheet(
    scene: viser.SceneApi, name: str, grid: NDArray[np.float64], rgb: tuple[int, int, int]
) -> viser.MeshHandle:
    """Triangulate each quad of a rectangular grid of 3D points."""
    rows, cols, _ = grid.shape
    index = np.arange(rows * cols).reshape(rows, cols)[:-1, :-1].ravel()
    faces = np.column_stack(
        (index, index + 1, index + cols, index + 1, index + cols + 1, index + cols)
    )
    return scene.add_mesh_simple(
        "/links/pipe/" + name, grid.reshape(-1, 3), faces.reshape(-1, 3), color=rgb, side="double"
    )


def _surface(y: NDArray[np.float64], angles: NDArray[np.float64]) -> NDArray[np.float64]:
    """Roll axial rows around the tube's Y axis."""
    return np.stack(
        (
            TUBE_RADIUS * np.sin(angles),
            np.broadcast_to(y[:, None], angles.shape),
            TUBE_RADIUS * np.cos(angles),
        ),
        axis=-1,
    )


def tube(scene: viser.SceneApi) -> list[viser.MeshHandle]:
    """Build hollow stock with real openings. Each aperture initially has a removable cap."""
    phase = np.linspace(0, math.pi, FACETS // 2 + 1)
    axial = -HOLE_RADIUS * np.cos(phase)
    half_angle = np.arcsin(HOLE_RADIUS * np.sin(phase) / TUBE_RADIUS)
    y = np.concatenate(([-HALF_LENGTH], *(c + axial for c in CENTRES), [HALF_LENGTH]))
    gap = np.pad(np.tile(half_angle, len(CENTRES)), 1)
    outer = _surface(y, np.linspace(gap, math.tau - gap, FACETS + 1, axis=1))
    inner_scale = (TUBE_RADIUS - WALL) / TUBE_RADIUS
    inner = outer * [inner_scale, 1, inner_scale]
    _sheet(scene, "stock", outer, STEEL)
    _sheet(scene, "bore", inner, (32, 44, 58))
    for edge in (0, -1):
        _sheet(scene, f"end{edge}", np.stack([outer[edge], inner[edge]]), CERAMIC)
        _sheet(scene, f"wall{edge}", np.stack([outer[:, edge], inner[:, edge]]), (132, 145, 151))

    cap_angles = np.linspace(-half_angle, half_angle, FACETS // 6 + 1, axis=1)
    return [
        _sheet(scene, f"slug{i}", _surface(c + axial, cap_angles), STEEL)
        for i, c in enumerate(CENTRES)
    ]


def hardware(scene: viser.SceneApi, centre: NDArray[np.float64]) -> viser.FrameHandle:
    """Attach the chuck to the pipe, the stand to the cell and the beam to the focus."""

    def part(name: str, mesh: trimesh.Trimesh, rgb: tuple[int, int, int]) -> None:
        if not isinstance(mesh.visual, trimesh.visual.ColorVisuals):
            raise UnsupportedGeometryError(f"Expected a solid colour on {name}")
        mesh.visual.face_colors = (*rgb, 255)
        scene.add_mesh_trimesh("/links/" + name, mesh)

    hub = trimesh.creation.cylinder(0.148, 0.08, sections=FACETS).apply_transform(ALONG_Y)
    part("pipe/hub", hub.apply_translation([0, HALF_LENGTH + 0.04, 0]), IRON)
    face = trimesh.creation.annulus(0.101, 0.14, 0.011, sections=FACETS).apply_transform(ALONG_Y)
    part("pipe/face", face.apply_translation([0, HALF_LENGTH - 0.005, 0]), STEEL)
    for index in range(3):
        jaw = trimesh.creation.box([0.037, 0.051, 0.043])
        jaw.apply_translation([0, HALF_LENGTH - 0.026, TUBE_RADIUS + 0.043 / 2])
        jaw.apply_transform(SE3.from_rotation(SO3.from_y_radians(math.tau * index / 3)).as_matrix())
        part(f"pipe/jaw_{index}", jaw, IRON)
    height = centre[2] + 0.18
    stand = trimesh.creation.box([0.36, 0.23, height])
    axis = HALF_LENGTH + 0.205
    part("base_link/stand", stand.apply_translation([centre[0], axis, height / 2]), IRON)
    foot = trimesh.creation.box([0.52, 0.44, 0.04])
    part("base_link/foot", foot.apply_translation([centre[0], axis, 0.02]), STEEL)
    # A witness stripe makes the motion of the chuck visible on the bare stock.
    stripe = trimesh.creation.box([0.005, 2 * HALF_LENGTH, 0.001])
    stripe.apply_translation([0, 0, TUBE_RADIUS])
    stripe.apply_transform(SE3.from_rotation(SO3.from_y_radians(math.pi / 4)).as_matrix())
    part("pipe/stripe", stripe, CYAN)

    # Axial stations from the focal point to the wrist. Local +Z points down.
    for name, start, end, outer, material in (
        ("tip", STANDOFF, 0.068, 0.008, COPPER),
        ("cup", 0.068, 0.091, 0.015, COPPER),
        ("insulator", 0.091, 0.117, 0.017, CERAMIC),
        ("body", 0.117, 0.207, 0.029, IRON),
        ("band", 0.193, 0.199, 0.030, COPPER),
        ("adapter", 0.207, FOCAL_LENGTH, 0.043, STEEL),
    ):
        section = trimesh.creation.cylinder(outer, end - start, sections=FACETS)
        part("focus/" + name, section.apply_translation([0, 0, -(start + end) / 2]), material)

    # Optical cue only. The core, translucent halo and contact light switch together.
    name = "/links/focus/beam"
    laser = scene.add_frame(name, show_axes=False)
    for width, opacity in ((0.0045, 0.06), (0.0025, 0.18), (0.001, 0.90)):
        beam = trimesh.creation.cylinder(width, STANDOFF)
        scene.add_mesh_simple(
            f"{name}/{width}",
            beam.vertices,
            beam.faces,
            color=(38, 206, 255),
            opacity=opacity,
            position=(0, 0, -STANDOFF / 2),
            cast_shadow=False,
        )
    scene.add_line_segments(
        name + "/core",
        np.array([[[0, 0, -STANDOFF], [0, 0, 0]]]),
        colors=(125, 246, 255),
        thickness=2.2,
        thickness_units="screen",
    )
    scene.add_icosphere(name + "/spot", radius=0.003, color=(196, 245, 255))
    scene.add_light_point(
        name + "/light",
        position=(0, 0, -0.009),
        intensity=0.21,
        distance=0.082,
        color=(42, 189, 255),
    )
    return laser
