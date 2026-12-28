"""Check the ROS consumer's view of an actual two-phase TrajOpt run."""

from pathlib import Path
from urllib.parse import unquote, urlsplit

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from rclpy.serialization import deserialize_message, serialize_message
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from gallery.playback import Seconds, Timeline
from gallery.scene import load_scene
from gallery.visuals import geometry, paths
from gallery.wire import frame, transforms


@pytest.fixture(scope="module")
def demo() -> Timeline:
    return Timeline.build(load_scene("pick_and_place"))


def received(demo: Timeline, at: Seconds) -> dict[str, np.ndarray]:
    """ROS stores xyzw. Reconstruct the consumer's world matrices independently."""
    stamp = Time(sec=42)
    msg = transforms(demo.state_at(at), stamp)
    wire = deserialize_message(serialize_message(msg), TFMessage)
    matrices = {}
    for entry in wire.transforms:
        assert entry.header.frame_id == "world"
        assert entry.header.stamp == stamp
        t, q = entry.transform.translation, entry.transform.rotation
        pose = np.eye(4)
        pose[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        pose[:3, 3] = [t.x, t.y, t.z]
        assert entry.child_frame_id not in matrices
        matrices[entry.child_frame_id] = pose
    return matrices


def test_part_rests_then_follows_tool_even_when_seeking_backwards(demo: Timeline) -> None:
    grasp = demo.phases[1].start
    box, tool = frame("box"), frame("iiwa_tool0")
    carry = received(demo, Seconds((grasp + demo.duration) / 2))
    start = received(demo, Seconds(0))
    approach = received(demo, Seconds(grasp / 2))
    end = received(demo, demo.duration)
    np.testing.assert_array_equal(start[box], approach[box])
    assert not np.allclose(start[tool], approach[tool])
    assert not np.allclose(start[box], carry[box])
    # Round-off from converting the measured isometries to ROS quaternions and back.
    np.testing.assert_array_almost_equal(
        np.linalg.solve(carry[tool], carry[box]), np.linalg.solve(end[tool], end[box]), decimal=12
    )
    native = demo.scene.phases[-1].env.getState(
        list(demo.phases[-1].path.joint_names), demo.phases[-1].path.positions[-1]
    )
    np.testing.assert_allclose(end[box], native.link_transforms["box"].matrix)


def test_each_visual_has_a_local_asset_and_a_live_frame(demo: Timeline, tmp_path: Path) -> None:
    markers = geometry(demo.scene.env, tmp_path)
    wire = deserialize_message(serialize_message(markers), MarkerArray)
    tf = received(demo, Seconds(0))
    keys = {(marker.ns, marker.id) for marker in wire.markers}
    assert len(keys) == len(wire.markers)
    assert frame("box") in {marker.header.frame_id for marker in wire.markers}
    for marker in wire.markers:
        assert marker.header.frame_id in tf and marker.frame_locked
        assert marker.color.a > 0
        assert marker.type == Marker.MESH_RESOURCE
        uri = urlsplit(marker.mesh_resource)
        assert uri.scheme == "file"
        assert Path(unquote(uri.path)).stat().st_size > 0
    lines = paths(demo.scene)
    assert len(lines.markers) == len(demo.phases) == 2
    assert all(line.header.frame_id == "world" and line.points for line in lines.markers)
