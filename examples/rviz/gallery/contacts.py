"""Display the closest discrete contact under the active environment's own margins."""

from geometry_msgs.msg import Point, Pose, Vector3
from std_msgs.msg import ColorRGBA, Header
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning.collision import DiscreteContactQuery, Metres, WorldPoint
from tesseract_robotics.state_solver import SceneState
from visualization_msgs.msg import Marker, MarkerArray

from .wire import WORLD

CONTACTS = "/tesseract/contacts"
MM_PER_M = 1000
# Size the segment and its endpoints for the 50 mm probe in the SDF example.
LINE = Metres(0.005)
DOT = Metres(0.018)
LETTER = Metres(0.032)
# Clear the 250 mm sphere, 50 mm probe and the two-line label with one line to spare.
LABEL_LIFT = Metres(0.30 + 3 * LETTER)
# RViz uses scale.x for spaces. One third of an em keeps the pair legible.
SPACE = Metres(LETTER / 3)


def _point(xyz: WorldPoint) -> Point:
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


def contact_markers(
    query: DiscreteContactQuery, env: Environment, state: SceneState
) -> MarkerArray:
    """Replace the entire overlay, including when a pair leaves the margin."""
    header = Header(frame_id=WORLD)
    clear = Marker(header=header, action=Marker.DELETEALL)
    pairs = query.contacts(env, state.joints)
    if not pairs:
        return MarkerArray(markers=[clear])
    pair = min(pairs, key=lambda p: p.distance)
    points = [_point(pair.point_a), _point(pair.point_b)]
    colour = ColorRGBA(r=1.0, g=0.15 if pair.distance < 0 else 0.8, b=0.12, a=1.0)
    segment = Marker(
        header=header,
        ns="gap",
        type=Marker.LINE_LIST,
        points=points,
        scale=Vector3(x=LINE),
        color=colour,
    )
    dots = Marker(
        header=header,
        ns="surfaces",
        type=Marker.SPHERE_LIST,
        points=points,
        scale=Vector3(x=DOT, y=DOT, z=DOT),
        color=colour,
    )
    label = _point(WorldPoint((pair.point_a + pair.point_b) / 2))
    label.z += LABEL_LIFT
    text = Marker(
        header=header,
        ns="pair",
        type=Marker.TEXT_VIEW_FACING,
        pose=Pose(position=label),
        scale=Vector3(x=SPACE, z=LETTER),
        color=colour,
        text=f"{pair.link_a} / {pair.link_b}\n{pair.distance * MM_PER_M:+.1f} mm",
    )
    return MarkerArray(markers=[clear, segment, dots, text])
