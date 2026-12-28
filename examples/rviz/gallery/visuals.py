"""Static RViz markers, updated through TF while their geometry stays local."""

from pathlib import Path

from geometry_msgs.msg import Point, Vector3
from scenes import Scene
from std_msgs.msg import ColorRGBA, Header
from tesseract_robotics.environment import Environment
from tesseract_robotics.viewer import Trajectory
from tesseract_robotics.viewer.errors import UnsupportedGeometryError
from tesseract_robotics.viewer.geometry import visual_to_trimesh
from tesseract_robotics.viewer.tcp_path import tcp_path
from trimesh.visual.texture import TextureVisuals
from visualization_msgs.msg import Marker, MarkerArray

from .wire import WORLD, frame, visual_pose

# A 6 mm path stays legible at workcell scale without hiding the tool.
PATH_WIDTH_M = 0.006
PICK_RGB = (0.03, 0.82, 0.97)
PLACE_RGB = (1.0, 0.42, 0.16)
PART_RGB = (1.0, 0.69, 0.08)
BYTE_MAX = 255


def geometry(env: Environment, directory: Path) -> MarkerArray:
    """Export Tesseract's resolved, scaled submeshes in each visual's local frame."""
    graph = env.getSceneGraph()
    markers: list[Marker] = []
    for link_id in env.getLinkIds():
        name = link_id.name()
        for visual in graph.getLink(link_id).visual:
            for mesh in visual_to_trimesh(visual, name):
                index = len(markers)
                file = directory / f"part-{index}.stl"
                if not isinstance(mesh.visual, TextureVisuals):
                    raise UnsupportedGeometryError(f"{name} has no visual material")
                mesh.export(file)
                r, g, b, a = (
                    float(channel) / BYTE_MAX for channel in mesh.visual.material.main_color
                )
                if name == "box":
                    r, g, b = PART_RGB
                markers.append(
                    Marker(
                        header=Header(frame_id=frame(name)),
                        ns=name,
                        id=index,
                        type=Marker.MESH_RESOURCE,
                        pose=visual_pose(visual.origin),
                        scale=Vector3(x=1.0, y=1.0, z=1.0),
                        color=ColorRGBA(r=r, g=g, b=b, a=a),
                        mesh_resource=file.resolve().as_uri(),
                        frame_locked=True,
                    )
                )
    return MarkerArray(markers=markers)


def paths(scene: Scene) -> MarkerArray:
    """Colour the approach and the carry separately, using the original movement types."""
    markers = []
    for index, program in enumerate(scene.plots):
        path = tcp_path(scene.env, Trajectory.from_composite(program), program.getManipulatorInfo())
        r, g, b = PLACE_RGB if index else PICK_RGB
        markers.append(
            Marker(
                header=Header(frame_id=WORLD),
                ns="tcp",
                id=index,
                type=Marker.LINE_LIST,
                scale=Vector3(x=PATH_WIDTH_M),
                color=ColorRGBA(r=r, g=g, b=b, a=1.0),
                points=[
                    Point(x=float(x), y=float(y), z=float(z))
                    for x, y, z in path.segments.reshape(-1, 3)
                ],
            )
        )
    return MarkerArray(markers=markers)
