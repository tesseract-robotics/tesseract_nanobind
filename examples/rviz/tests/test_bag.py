"""Check a relocated recording through ament and the native MCAP reader."""

from pathlib import Path
from urllib.parse import urlsplit

import numpy as np
import pytest
import rosbag2_py as bag
from ament_index_python.packages import get_package_share_directory
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from gallery.bag import export
from gallery.playback import Timeline
from gallery.scene import EXAMPLES, load_scene


def test_relocated_recording(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    name = "abb_irb2400"
    demo = Timeline.build(load_scene(name))
    source = tmp_path / "source"
    export(demo, EXAMPLES[name], source)
    with pytest.raises(FileExistsError):
        export(demo, EXAMPLES[name], source)
    root = source.rename(tmp_path / "different name")
    assert (root / "gallery.rviz").is_file()
    # Keep the installed storage plugin on the search path alongside the meshes.
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(root), prepend=":")
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(root), storage_id="mcap"), bag.ConverterOptions())
    try:
        info = bag.Info().read_metadata(str(root), "mcap")
        topics = {t.topic_metadata.name: t.topic_metadata for t in info.topics_with_message_count}
        assert topics["/tesseract/scene"].offered_qos_profiles
        stamps: list[int] = []
        joints = JointState()
        entries: set[str] = set()
        while reader.has_next():
            topic, data, recorded_at = reader.read_next()
            entries.add(topic)
            if topic == "/tesseract/scene":
                scene = deserialize_message(data, MarkerArray)
                assert scene.markers
                for m in scene.markers:
                    uri = urlsplit(m.mesh_resource)
                    assert uri.scheme == "package"
                    package = Path(get_package_share_directory(uri.netloc))
                    assert (package / uri.path.lstrip("/")).stat().st_size > 0
            elif topic == "/tf":
                tf = deserialize_message(data, TFMessage)
                assert tf.transforms
                stamps.append(recorded_at)
            elif topic == "/tesseract/joint_states":
                joints = deserialize_message(data, JointState)
        assert entries == {"/tf", "/tesseract/scene", "/tesseract/path", "/tesseract/joint_states"}
        assert len(stamps) > 2 and np.all(np.diff(stamps) > 0)
        final = demo.state_at(demo.duration)
        np.testing.assert_array_equal(joints.position, [final.joints[n] for n in joints.name])
    finally:
        reader.close()
