"""Verify an ABB preview action against a separate native plan on a local ROS graph."""

from __future__ import annotations

import argparse
import signal
import subprocess
import sys
from collections.abc import Callable, Mapping
from pathlib import Path
from time import monotonic
from typing import NewType
from uuid import uuid4

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from builtin_interfaces.msg import Time as Stamp
from rclpy.action import ActionClient
from rclpy.constants import S_TO_NS
from rclpy.node import Node
from rclpy.qos import qos_profile_default, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import JointState
from tesseract_preview_msgs.action import PreviewJointMotion
from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import toJointTrajectory
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.common import JointState as NativeState
from tesseract_robotics.planning import JointTarget, MotionProgram, Robot, TaskComposer
from trajectory_msgs.msg import JointTrajectory
from unique_identifier_msgs.msg import UUID

ABBRadians = NewType("ABBRadians", tuple[float, ...])
NAMES = [f"joint_{i}" for i in range(1, 7)]
START = ABBRadians((0.0, 0.10, 0.0, 0.0, 0.0, 0.0))
GOALS = (
    ABBRadians((0.30, 0.10, 0.15, 0.05, -0.10, 0.22)),
    ABBRadians((-0.30, 0.10, 0.15, 0.05, -0.10, 0.22)),
)
STATE_PERIOD_S = 0.05  # Simulated 20 Hz encoder.
PREROLL_SAMPLES = 4  # Give the best-effort stream several deliveries before the first goal.
STARTUP_S = 30  # Child startup and DDS discovery.
SOLVE_S = 10
TRANSPORT_S = 5  # Extra time for action replies and the visualization topic.
SHUTDOWN_S = 5


class PreviewMismatch(RuntimeError):
    """The preview differs from the submitted action or native ABB motion."""


def reference(goal: ABBRadians) -> list[NativeState]:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    robot.set_joints(dict(zip(NAMES, START, strict=True)))
    program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
    program.add_target(JointTarget(START)).move_to(JointTarget(goal))
    result = TaskComposer.from_config(num_threads=2).plan(robot, program)
    if not result.successful or result.raw_results is None:
        raise PreviewMismatch(f"Native reference solve failed: {result.message}")
    return toJointTrajectory(result.raw_results).states


def check_path(message: JointTrajectory, goal: ABBRadians, expected: list[NativeState]) -> None:
    if (
        sorted(message.joint_names) != NAMES
        or len(message.points) != len(expected)
        or len(expected) < 3
    ):
        raise PreviewMismatch("Expected all six ABB joints and the complete trajectory")
    order = [message.joint_names.index(name) for name in NAMES]
    previous_ns = -1
    for i, (point, native) in enumerate(zip(message.points, expected, strict=True)):
        if [joint.name() for joint in native.joint_ids] != NAMES:
            raise PreviewMismatch(f"Unexpected native joint order at point {i}")
        stamp = point.time_from_start
        expected_ns = round(native.time * S_TO_NS)
        sec, nanosec = divmod(expected_ns, S_TO_NS)
        if expected_ns <= previous_ns or (stamp.sec, stamp.nanosec) != (sec, nanosec):
            raise PreviewMismatch(
                f"Wrong time at point {i}: {stamp.sec} s {stamp.nanosec} ns, "
                f"expected {sec} s {nanosec} ns"
            )
        previous_ns = expected_ns
        for field, values in (
            ("positions", native.position),
            ("velocities", native.velocity),
            ("accelerations", native.acceleration),
        ):
            actual = np.asarray(getattr(point, field))
            if actual.size != len(NAMES) or not np.array_equal(actual[order], values):
                raise PreviewMismatch(f"Wrong {field} at point {i}")
    for point, target in ((message.points[0], START), (message.points[-1], goal)):
        if not np.array_equal(np.asarray(point.positions)[order], target):
            raise PreviewMismatch(f"Endpoint differs from {target}")


def check_confirmation(
    samples: Mapping[int, JointState], result: PreviewJointMotion.Result, accepted: Stamp
) -> None:
    """Compare the server's acceptance and both encoder stamps in ROS time."""
    start = Time.from_msg(result.start.header.stamp)
    confirmed = Time.from_msg(result.trajectory.header.stamp)
    acceptance = Time.from_msg(accepted)
    if acceptance.nanoseconds <= 0 or confirmed <= acceptance:
        raise PreviewMismatch("Expected confirmation after goal acceptance")
    sample = samples.get(confirmed.nanoseconds)
    if (
        start.nanoseconds <= 0
        or samples.get(start.nanoseconds) != result.start
        or confirmed <= start
        or sample is None
        or sample.header.stamp != result.trajectory.header.stamp
    ):
        raise PreviewMismatch("Expected dated start and later confirmation from the encoders")


def observe(node: Node, child: subprocess.Popen[bytes], trials: int) -> None:
    # Solve once per distinct request outside the timed section.
    plans = {goal: reference(goal) for goal in GOALS}
    encoders = node.create_publisher(JointState, "encoders", qos_profile_sensor_data)
    samples: dict[int, JointState] = {}
    mirrors: list[JointTrajectory] = []
    output = node.create_subscription(
        JointTrajectory, "preview/trajectory", mirrors.append, qos_profile_default
    )
    client = ActionClient(node, PreviewJointMotion, "preview/plan")

    def publish() -> None:
        # Cyclic sensor order and reversed goal order exercise named axes independently.
        msg = JointState(name=NAMES[1:] + NAMES[:1], position=list(START[1:] + START[:1]))
        now = node.get_clock().now()
        msg.header.stamp = now.to_msg()
        samples[now.nanoseconds] = msg
        encoders.publish(msg)

    def wait(ready: Callable[[], bool], deadline: float, phase: str) -> None:
        while not ready():
            if child.poll() is not None:
                raise subprocess.CalledProcessError(child.returncode, child.args)
            if monotonic() >= deadline:
                raise TimeoutError(f"Timed out waiting for {phase}")
            rclpy.spin_once(node, timeout_sec=STATE_PERIOD_S)

    def trial(goal: ABBRadians) -> float:
        request = PreviewJointMotion.Goal(
            joint_names=NAMES[::-1],
            positions_rad=list(reversed(goal)),
            timeout=Duration(sec=SOLVE_S),
        )
        uid = UUID(uuid=list(uuid4().bytes))
        feedback: list[tuple[UUID, JointState]] = []
        began = monotonic()
        deadline = began + SOLVE_S + TRANSPORT_S
        pending = client.send_goal_async(
            request,
            feedback_callback=lambda event: feedback.append((event.goal_id, event.feedback.start)),
            goal_uuid=uid,
        )
        wait(pending.done, deadline, "goal acknowledgement")
        handle = pending.result()
        if not handle.accepted or handle.goal_id != uid:
            raise PreviewMismatch("Goal rejected or acknowledged under another ID")
        # Jazzy removes the feedback callback on result receipt. Allow time for
        # feedback, but always request a terminal result even if no state was available.
        wait(
            lambda: (
                bool(feedback)
                or handle.status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
                or monotonic() >= began + TRANSPORT_S
            ),
            deadline,
            "start feedback or terminal status",
        )
        future = handle.get_result_async()
        wait(future.done, deadline, "action result")
        elapsed = monotonic() - began
        response = future.result()
        result = response.result
        if response.status != GoalStatus.STATUS_SUCCEEDED or result.failure:
            raise PreviewMismatch(f"Status {response.status}, {result.failure} {result.message}")
        # The mirror has no goal ID. Serialize requests and alternate endpoints.
        wait(lambda: bool(mirrors), deadline, "trajectory mirror")
        if mirrors != [result.trajectory]:
            raise PreviewMismatch("Expected one exact trajectory mirror")
        mirrors.clear()
        if feedback != [(uid, result.start)]:
            raise PreviewMismatch("Feedback and result disagree on the initial state or goal ID")
        check_confirmation(samples, result, handle.stamp)
        check_path(result.trajectory, goal, plans[goal])
        return elapsed

    try:
        deadline = monotonic() + STARTUP_S
        wait(
            lambda: bool(
                encoders.get_subscription_count()
                and output.get_publisher_count()
                and client.server_is_ready()
            ),
            deadline,
            "the encoder, action and mirror endpoints",
        )
        node.create_timer(STATE_PERIOD_S, publish)
        wait(lambda: len(samples) >= PREROLL_SAMPLES, deadline, "encoder preroll")
        trial(GOALS[-1])  # One checked warmup, excluded from latency measurements.
        seconds = []
        failures = 0
        for i in range(trials):
            try:
                seconds.append(trial(GOALS[i % len(GOALS)]))
            except PreviewMismatch as error:
                failures += 1
                print(f"Trial {i + 1} failed: {error}", file=sys.stderr)
        print(f"{len(seconds)}/{trials} verified action results, {failures} failures")
        if seconds:
            p50, p95, p99, worst = np.percentile(np.asarray(seconds) * 1000, [50, 95, 99, 100])
            print(
                f"Round trip (ms)  p50 {p50:.2f}  p95 {p95:.2f}  p99 {p99:.2f}  worst {worst:.2f}"
            )
        if failures:
            raise PreviewMismatch(f"{failures} unsuccessful trials")
    finally:
        client.destroy()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=1, help="Timed requests after one warmup")
    args = parser.parse_args()
    if args.trials < 1:
        parser.error("--trials must be positive")
    namespace = f"/demo_{uuid4().hex}"
    command = [
        sys.executable,
        "-m",
        "preview",
        "--ros-args",
        "-r",
        f"__ns:={namespace}",
        "-r",
        "joint_states:=encoders",
    ]
    rclpy.init(args=[])
    node = rclpy.create_node("observer", namespace=namespace)
    try:
        child = subprocess.Popen(command, cwd=Path(__file__).parent, start_new_session=True)
        try:
            observe(node, child, args.trials)
        finally:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=SHUTDOWN_S)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
                raise
        if child.returncode:
            raise subprocess.CalledProcessError(child.returncode, command)
    finally:
        node.destroy_node()  # type: ignore[no-untyped-call]  # Unannotated in Jazzy.
        try_shutdown()


if __name__ == "__main__":
    main()
