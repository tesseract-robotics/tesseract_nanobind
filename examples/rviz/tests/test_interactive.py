"""Exercise the ABB target over a real DDS connection, including invalidation."""

from collections.abc import Callable
from math import pi
from pathlib import Path
from time import monotonic

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3
from preview_contract import AnglesRad
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tesseract_robotics.planning import Pose, Robot
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import InteractiveMarkerFeedback, Marker, MarkerArray

from gallery.interactive import interactive
from gallery.live import Display
from gallery.planning import (
    InvalidScene,
    InvalidTarget,
    abb_cell,
    limits,
    nearest_goal,
    with_obstacles,
    world_pose,
)
from gallery.playback import Seconds, Timeline
from gallery.scene import load_scene
from gallery.wire import visual_pose

# A separate local DDS domain keeps this test independent of an open gallery.
TEST_DOMAIN = 92
DISCOVERY_S = 15.0


def test_equivalent_wrist_turn_avoids_a_base_limit() -> None:
    env = abb_cell().env
    bounds = limits(env)
    state = env.getState()
    # Same tool pose with the wrist flipped and the sixth axis wound backwards.
    q = [state.joints[n] for n in bounds]
    q[3] -= pi
    q[4] = -q[4]
    q[5] -= pi
    target = Pose.from_xyz_quat([0.8, 0.0, 1.455], [0.0, 1.0, 0.0, 1.0])
    goal = nearest_goal(Robot.build(env), target, AnglesRad(tuple(q)), bounds)
    assert abs(goal[0] - q[0]) < pi / 2
    assert abs(goal[5] - q[5]) < pi
    tip = env.getState(list(bounds), goal).link_transforms["tool0"]
    np.testing.assert_array_almost_equal(tip.matrix, target.matrix, decimal=8)


def test_rejects_bad_frames_and_dimensions() -> None:
    with pytest.raises(InvalidTarget):
        world_pose(PoseStamped(header=Header(frame_id="camera")))
    bad = Marker(header=Header(frame_id="world"), type=Marker.CUBE)
    with pytest.raises(InvalidScene):
        with_obstacles(load_scene("abb_irb2400").env, MarkerArray(markers=[bad]))


def test_drag_replans_and_scene_changes_discard_the_old_result(tmp_path: Path) -> None:
    demo = Timeline.build(load_scene("abb_irb2400"))
    initial = demo.state_at(Seconds(0))
    requested = visual_pose(initial.link_transforms["tool0"])
    requested.position.y += 0.30
    rclpy.init(args=[], domain_id=TEST_DOMAIN)
    server = rclpy.create_node("gallery_test")
    peer = rclpy.create_node("preview_reader")
    try:
        display = Display(server, demo, tmp_path)
        feedback = peer.create_publisher(InteractiveMarkerFeedback, "/tesseract/target/feedback", 1)
        received: list[JointTrajectory] = []
        output = peer.create_subscription(JointTrajectory, "/tesseract/preview", received.append, 1)
        with interactive(display) as ui:

            def until(done: Callable[[], bool]) -> None:
                end = monotonic() + DISCOVERY_S
                while not done():
                    assert monotonic() < end, "Preview peer timed out"
                    rclpy.spin_once(server, timeout_sec=0.01)
                    display.publish(ui.step())
                    rclpy.spin_once(peer, timeout_sec=0.01)

            until(
                lambda: feedback.get_subscription_count() > 0 and output.get_publisher_count() > 0
            )
            target = InteractiveMarkerFeedback(
                header=Header(frame_id="world"),
                marker_name="tool0",
                event_type=InteractiveMarkerFeedback.MOUSE_UP,
                pose=requested,
            )
            feedback.publish(target)
            until(lambda: bool(received))
            plan = received[0]
            assert len(plan.points) > 1
            q = plan.points[-1].positions
            tip = demo.scene.env.getState(plan.joint_names, list(q)).link_transforms["tool0"]
            np.testing.assert_array_almost_equal(tip.translation, [0.8, 0.0, 1.455], decimal=5)
            assert display.timeline.duration > 0

            # Complete a second plan but update the scene before it can reach the publisher.
            ui.request(PoseStamped(header=target.header, pose=target.pose))
            assert ui.pending is not None
            ui.pending.result(timeout=DISCOVERY_S)
            box = Marker(header=target.header, type=Marker.CUBE, scale=Vector3(x=0.1, y=0.2, z=0.3))
            box.pose.position.x = 1.5
            ui.set_obstacles(MarkerArray(markers=[box]))
            assert ui.pending is None
            assert ui.step() == 0
            assert display.timeline.duration == 0
            assert "fixture_0" in display.timeline.scene.env.getState().link_transforms
            ui.set_obstacles(MarkerArray())
            assert "fixture_0" not in display.timeline.scene.env.getState().link_transforms
            ui.set_start(JointState(name=plan.joint_names[::-1], position=list(q)[::-1]))
            state = display.timeline.state_at(Seconds(0))
            np.testing.assert_array_equal([state.joints[n] for n in plan.joint_names], q)
            rclpy.spin_once(peer, timeout_sec=0.1)
            assert len(received) == 1
    finally:
        peer.destroy_node()
        server.destroy_node()
        rclpy.shutdown()
