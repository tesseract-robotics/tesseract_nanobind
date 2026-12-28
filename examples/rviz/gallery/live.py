"""Playback node. The display is a reader and owns no planning state."""

from collections.abc import Iterator
from pathlib import Path
from subprocess import Popen
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import ok
from sensor_msgs.msg import JointState
from tesseract_robotics.planning.collision import DiscreteContactQuery
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from .contacts import CONTACTS, contact_markers
from .playback import Seconds, Timeline
from .visuals import geometry, paths
from .wire import JOINTS, PATH, SCENE, TF, joints, transforms

# Match the configured RViz redraw rate. No queue of past poses is needed.
FRAME_PERIOD_S = 1 / 30
# Give a cold Qt launch and DDS discovery a bounded wait on a new installation.
DISCOVERY_TIMEOUT_S = 45
# Keep the last waypoint visible before looping.
END_HOLD_S = 1.0


class DisplayUnavailable(Exception):
    """RViz exited or failed to subscribe to the scene and transforms."""


class Display:
    def __init__(
        self, node: Node, timeline: Timeline, directory: Path, *, contacts: bool = False
    ) -> None:
        self.node = node
        self.timeline = timeline
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scene = node.create_publisher(MarkerArray, SCENE, retained)
        self.path = node.create_publisher(MarkerArray, PATH, retained)
        self.tf = node.create_publisher(TFMessage, TF, 1)
        self.state = node.create_publisher(JointState, JOINTS, 1)
        self.contacts = (
            (node.create_publisher(MarkerArray, CONTACTS, 1), DiscreteContactQuery())
            if contacts
            else None
        )
        self.workcell = geometry(timeline.scene.env, directory)
        self.scene.publish(self.workcell)
        self.path.publish(paths(timeline.scene))

    def publish(self, at: Seconds) -> None:
        env, state = self.timeline.sample(at)
        stamp = self.node.get_clock().now().to_msg()
        self.tf.publish(transforms(state, stamp))
        self.state.publish(joints(state, stamp))
        if self.contacts is not None:
            publisher, query = self.contacts
            publisher.publish(contact_markers(query, env, state))

    def frames(self, rviz: Popen[bytes]) -> Iterator[Seconds]:
        deadline = monotonic() + DISCOVERY_TIMEOUT_S
        start = None
        duration = self.timeline.duration
        while ok() and rviz.poll() is None:
            now = monotonic()
            if start is None:
                if self.scene.get_subscription_count() and self.tf.get_subscription_count():
                    start = now
                    print(
                        f"RViz connected. Motion length {duration:.3f} s. Close the window to quit.",
                        flush=True,
                    )
                elif now >= deadline:
                    raise DisplayUnavailable("RViz did not subscribe to /tf and /tesseract/scene")
            yield Seconds(0 if start is None else now - start)
            rclpy.spin_once(self.node, timeout_sec=FRAME_PERIOD_S)
        if rviz.returncode:
            raise DisplayUnavailable(f"RViz exited with status {rviz.returncode}")

    def run(self, rviz: Popen[bytes], at: Seconds | None, speed: float) -> None:
        duration = self.timeline.duration
        for elapsed in self.frames(rviz):
            cursor = Seconds(min((elapsed * speed) % (duration + END_HOLD_S), duration))
            self.publish(cursor if at is None else at)
