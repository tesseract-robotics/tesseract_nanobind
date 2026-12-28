"""One simulated ABB cell. Only the executor publishes or replaces a preview."""

from collections.abc import Iterator
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import contextmanager
from logging import getLogger
from math import sqrt
from time import monotonic

from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from preview_contract import PreviewError, named_target
from scenes import Scene
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, Header
from tesseract_robotics.planning.errors import IKNoSolutionError
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import (
    InteractiveMarker,
    InteractiveMarkerControl,
    InteractiveMarkerFeedback,
    Marker,
    MarkerArray,
)

from .live import Display
from .planning import TOOL, limits, plan, with_obstacles, world_pose
from .playback import Seconds, Timeline
from .visuals import paths
from .wire import TARGET, WORLD, visual_pose

REPORT = getLogger(__name__)

# A little longer than the wrist, short enough to move along a single world axis.
HANDLE_M = 0.30
# Controls move along their local X. Quarter turns align it with world Y and Z.
HALF_TURN_COMPONENT = sqrt(0.5)


def handle(pose: Pose) -> InteractiveMarker:
    c = HALF_TURN_COMPONENT
    directions = {
        "x": Quaternion(w=1.0),
        "y": Quaternion(z=c, w=c),
        "z": Quaternion(y=-c, w=c),
    }
    return InteractiveMarker(
        header=Header(frame_id=WORLD),
        name=TOOL,
        pose=pose,
        scale=HANDLE_M,
        controls=[
            InteractiveMarkerControl(
                name=name,
                orientation=orientation,
                orientation_mode=InteractiveMarkerControl.FIXED,
                interaction_mode=InteractiveMarkerControl.MOVE_AXIS,
                always_visible=True,
            )
            for name, orientation in directions.items()
        ],
    )


def clear() -> Marker:
    return Marker(header=Header(frame_id=WORLD), action=Marker.DELETEALL)


class Preview:
    """Inputs replace the simulated scene. Only a current plan may reach the viewer."""

    def __init__(self, display: Display, worker: ThreadPoolExecutor) -> None:
        self.display = display
        self.worker = worker
        self.pending: Future[tuple[Timeline, JointTrajectory]] | None = None
        self.base = display.timeline.scene.env.clone()
        self.base.setState(display.timeline.state_at(Seconds(0)).joints)
        self.env = self.base.clone()
        self.bounds = limits(self.env)
        node = display.node
        self.output = node.create_publisher(JointTrajectory, "/tesseract/preview", 1)
        self.server = InteractiveMarkerServer(node, TARGET)
        self.server.insert(handle(self.origin()), feedback_callback=self.feedback)
        self.server.applyChanges()
        self.invalidate()
        node.create_subscription(PoseStamped, "/tesseract/goal", self.request, 1)
        node.create_subscription(JointState, "/tesseract/start", self.set_start, 1)
        node.create_subscription(MarkerArray, "/tesseract/obstacles", self.set_obstacles, 1)

    def origin(self) -> Pose:
        return visual_pose(self.env.getState().link_transforms[TOOL])

    def invalidate(self) -> None:
        if self.pending is not None:
            # Queued requests can be cancelled. A running solve owns a private clone,
            # and dropping the future prevents it from ever publishing its result.
            self.pending.cancel()
            self.pending = None
        self.display.timeline = Timeline.build(Scene(self.env, []))
        self.display.path.publish(MarkerArray(markers=[clear()]))
        self.started = monotonic()

    def move_handle(self, pose: Pose) -> None:
        self.server.setPose(TOOL, pose)
        self.server.applyChanges()

    def set_start(self, state: JointState) -> None:
        """Set a simulated start pose by name, independently of array order."""
        try:
            q = named_target(state.name, state.position, self.bounds)
        except PreviewError as exc:
            REPORT.error("%s", exc)
            return
        self.env.setState(list(self.bounds), q)
        self.invalidate()
        self.move_handle(self.origin())

    def set_obstacles(self, boxes: MarkerArray) -> None:
        try:
            env = with_obstacles(self.base, boxes)
        except PreviewError as exc:
            REPORT.error("%s", exc)
            return
        env.setState(self.env.getState().joints)
        self.env = env
        self.invalidate()
        self.move_handle(self.origin())
        # Only the validated geometry enters RViz. Never forward a client mesh URI.
        fixtures = [
            Marker(
                header=Header(frame_id=WORLD),
                ns="fixtures",
                id=i,
                type=Marker.CUBE,
                pose=box.pose,
                scale=box.scale,
                color=ColorRGBA(r=1.0, g=0.46, b=0.1, a=0.85),
            )
            for i, box in enumerate(boxes.markers)
        ]
        self.display.scene.publish(
            MarkerArray(markers=[clear(), *self.display.workcell.markers, *fixtures])
        )

    def feedback(self, event: InteractiveMarkerFeedback) -> None:
        if event.event_type == InteractiveMarkerFeedback.MOUSE_UP:
            self.request(PoseStamped(header=event.header, pose=event.pose))

    def request(self, goal: PoseStamped) -> None:
        self.invalidate()
        try:
            target = world_pose(goal)
        except PreviewError as exc:
            REPORT.error("%s", exc)
            self.move_handle(self.origin())
            return
        self.move_handle(goal.pose)
        self.pending = self.worker.submit(plan, self.env.clone(), target)

    def step(self) -> Seconds:
        if self.pending is not None and self.pending.done():
            finished, self.pending = self.pending, None
            try:
                timeline, output = finished.result()
            except (PreviewError, IKNoSolutionError) as exc:
                REPORT.error("%s", exc)
                self.move_handle(self.origin())
                return Seconds(0)
            self.display.timeline = timeline
            self.display.path.publish(paths(timeline.scene))
            output.header.stamp = self.display.node.get_clock().now().to_msg()
            self.output.publish(output)
            self.started = monotonic()
        return Seconds(min(self.display.timeline.duration, monotonic() - self.started))


@contextmanager
def interactive(display: Display) -> Iterator[Preview]:
    """Limit planning to one worker and shut down the handle before its node."""
    with ThreadPoolExecutor(max_workers=1) as worker:
        preview = Preview(display, worker)
        try:
            yield preview
        finally:
            preview.server.shutdown()
