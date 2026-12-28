"""Check contact changes in the real probe sweep."""

from pathlib import Path

import numpy as np
import yaml
from rclpy.serialization import deserialize_message, serialize_message
from tesseract_robotics.planning import Robot
from tesseract_robotics.planning.collision import DiscreteContactQuery
from visualization_msgs.msg import Marker, MarkerArray

from gallery.contacts import contact_markers
from gallery.playback import Seconds, Timeline
from gallery.scene import EXAMPLES, load_scene
from gallery.view import config


def test_sweep_reports_the_deepest_contact_then_clears(tmp_path: Path) -> None:
    name = "sdf_collision"
    demo = Timeline.build(load_scene(name))
    at = Seconds(demo.duration / 2)
    query = DiscreteContactQuery()
    env, state = demo.sample(at)
    expected = min(Robot.build(env).contacts(state.joints), key=lambda c: c.distance)
    assert expected.distance < 0
    markers = contact_markers(query, env, state)
    received = deserialize_message(serialize_message(markers), MarkerArray)
    by_type = {m.type: m for m in received.markers if m.action == Marker.ADD}
    line = by_type[Marker.LINE_LIST]
    assert line.header.frame_id == "world"
    np.testing.assert_allclose(
        [[p.x, p.y, p.z] for p in line.points], [expected.point_a, expected.point_b]
    )
    label = by_type[Marker.TEXT_VIEW_FACING].text
    assert "bored_ball" in label and "probe" in label and "mm" in label
    cleared = contact_markers(query, *demo.sample(demo.duration))
    assert [m.action for m in cleared.markers] == [Marker.DELETEALL]
    view = yaml.safe_load(config(EXAMPLES[name], tmp_path, contacts=True).read_text())
    topics = [
        d["Topic"]["Value"] for d in view["Visualization Manager"]["Displays"] if "Topic" in d
    ]
    assert "/tesseract/contacts" in topics
