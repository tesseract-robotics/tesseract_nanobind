"""Write a movable ROS 2 bag with its RViz view and ament mesh resources."""

from collections.abc import Iterator
from math import ceil
from pathlib import Path
from tempfile import TemporaryDirectory
from time import time_ns
from typing import NewType

import rosbag2_py as bag
from builtin_interfaces.msg import Time
from manifest import Entry
from rclpy.serialization import serialize_message
from rosbag2_py._storage import QoS
from sensor_msgs.msg import JointState
from tesseract_robotics.planning.collision import DiscreteContactQuery
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from .contacts import CONTACTS, contact_markers
from .live import END_HOLD_S, FRAME_PERIOD_S
from .playback import Seconds, Timeline
from .view import config
from .visuals import geometry, paths
from .wire import JOINTS, PATH, SCENE, TF, joints, transforms

StampNs = NewType("StampNs", int)
NS_PER_SECOND = 1_000_000_000
PACKAGE = "tesseract_gallery"
MARKER_TYPE = "visualization_msgs/msg/MarkerArray"


def _samples(duration: Seconds) -> Iterator[tuple[Seconds, Seconds]]:
    """Bag time and trajectory time. Include the exact endpoint and a final hold."""
    for i in range(ceil(duration / FRAME_PERIOD_S)):
        at = Seconds(i * FRAME_PERIOD_S)
        yield at, at
    yield duration, duration
    yield Seconds(duration + END_HOLD_S), duration


def _assets(timeline: Timeline, root: Path) -> MarkerArray:
    index = root / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / PACKAGE).touch()
    meshes = root / "share" / PACKAGE
    meshes.mkdir()
    scene = geometry(timeline.scene.env, meshes)
    for marker in scene.markers:
        filename = marker.mesh_resource.rsplit("/", 1)[1]
        marker.mesh_resource = f"package://{PACKAGE}/{filename}"
    return scene


def _write(
    writer: bag.SequentialWriter,
    topic: str,
    message: MarkerArray | JointState | TFMessage,
    stamp: StampNs,
) -> None:
    # Jazzy's stub says str for the C++ std::string. CDR contains binary data.
    writer.write(topic, serialize_message(message), stamp)  # type: ignore[call-overload]


def export(timeline: Timeline, entry: Entry, destination: Path, *, contacts: bool = False) -> None:
    """Write all assets and close the MCAP before making the folder available."""
    if destination.exists():
        raise FileExistsError(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=destination.parent) as temp:
        root = Path(temp) / destination.name
        writer = bag.SequentialWriter()
        writer.open(bag.StorageOptions(uri=str(root), storage_id="mcap"), bag.ConverterOptions())
        try:
            topics = {
                SCENE: MARKER_TYPE,
                PATH: MARKER_TYPE,
                TF: "tf2_msgs/msg/TFMessage",
                JOINTS: "sensor_msgs/msg/JointState",
            }
            if contacts:
                topics[CONTACTS] = MARKER_TYPE
                query = DiscreteContactQuery()
            for index, (topic, message_type) in enumerate(topics.items(), start=1):
                qos = QoS(1).reliable()
                if topic in (SCENE, PATH):
                    qos = qos.transient_local()
                writer.create_topic(bag.TopicMetadata(index, topic, message_type, "cdr", [qos]))
            start = StampNs(time_ns())
            _write(writer, SCENE, _assets(timeline, root), start)
            _write(writer, PATH, paths(timeline.scene), start)
            for elapsed, at in _samples(timeline.duration):
                stamp = StampNs(start + round(elapsed * NS_PER_SECOND))
                sec, nsec = divmod(stamp, NS_PER_SECOND)
                clock = Time(sec=sec, nanosec=nsec)
                env, state = timeline.sample(at)
                _write(writer, TF, transforms(state, clock), stamp)
                _write(writer, JOINTS, joints(state, clock), stamp)
                if contacts:
                    _write(writer, CONTACTS, contact_markers(query, env, state), stamp)
        finally:
            writer.close()
        config(entry, root, contacts=contacts)
        root.rename(destination)
