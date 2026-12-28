"""Exercise the isolated C++ capture against a scripted Jazzy action peer."""

import subprocess
from pathlib import Path
from time import monotonic
from typing import Never
from uuid import UUID, uuid4

import pytest
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from builtin_interfaces.msg import Duration
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.task import Future
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import JointState
from tesseract_preview_msgs.action import PreviewJointMotion as Motion
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from unique_identifier_msgs.msg import UUID as RosUUID

SendGoal = Motion.Impl.SendGoalService
GetResult = Motion.Impl.GetResultService
CancelGoal = Motion.Impl.CancelGoalService
Feedback = Motion.Impl.FeedbackMessage

# Five opportunities to process service requests per 20 Hz encoder tick.
POLL_S = 0.01


@pytest.mark.parametrize(
    ("feedback_count", "failure"),
    [(1, None), (0, "Missing feedback"), (2, "Duplicate feedback")],
    ids=["matching", "missing", "duplicate"],
)
def test_capture_feedback(
    tmp_path: Path, pytestconfig: pytest.Config, feedback_count: int, failure: str | None
) -> None:
    capture = Path(pytestconfig.getoption("--capture-client")).resolve(strict=True)
    results = tmp_path / "results"
    namespace = f"/capture_{uuid4().hex}"
    foreign = RosUUID(uuid=list(uuid4().bytes))
    samples: list[JointState] = []
    starts: dict[str, JointState] = {}
    goals: dict[str, Motion.Goal] = {}
    replies: dict[str, Motion.Result] = {}
    accept: tuple[int, Future] | None = None

    rclpy.init()
    node = rclpy.create_node("peer", namespace=namespace)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        feedback = node.create_publisher(Feedback, "query/_action/feedback", 10)
        node.create_publisher(
            GoalStatusArray, "query/_action/status", qos_profile_action_status_default
        )
        node.create_publisher(JointTrajectory, "display", 1)

        def on_encoder(sample: JointState) -> None:
            nonlocal accept
            samples.append(sample)
            if len(samples) == 1:
                assert feedback.get_subscription_count() > 0
                feedback.publish(Feedback(goal_id=foreign))
            if accept is not None and len(samples) == accept[0]:
                accept[1].set_result(None)
                accept = None

        async def send_goal(
            request: SendGoal.Request, response: SendGoal.Response
        ) -> SendGoal.Response:
            nonlocal accept
            assert len(samples) >= 4 and accept is None
            goal_id = str(UUID(bytes=bytes(request.goal_id.uuid)))
            assert goal_id not in starts and request.goal_id != foreign
            goals[goal_id] = request.goal
            start = starts[goal_id] = samples[-1]
            response.stamp = node.get_clock().now().to_msg()
            # A duplicate for a different client must not poison this goal.
            feedback.publish(Feedback(goal_id=foreign))
            feedback.publish(Feedback(goal_id=foreign))
            for _ in range(feedback_count):
                feedback.publish(
                    Feedback(goal_id=request.goal_id, feedback=Motion.Feedback(start=start))
                )
            # Keep the acknowledgment off the wire while capture spins through four encoder ticks.
            ready = Future()
            accept = (len(samples) + 4, ready)
            await ready
            response.accepted = True
            return response

        def get_result(
            request: GetResult.Request, response: GetResult.Response
        ) -> GetResult.Response:
            goal_id = str(UUID(bytes=bytes(request.goal_id.uuid)))
            assert accept is None and goal_id not in replies
            start = starts[goal_id]
            end = samples[-1].header.stamp
            assert end != start.header.stamp
            goal = goals[goal_id]
            target = dict(zip(goal.joint_names, goal.positions_rad, strict=True))
            path = JointTrajectory(joint_names=start.name)
            path.header.stamp = end
            path.points = [
                JointTrajectoryPoint(positions=start.position),
                JointTrajectoryPoint(
                    positions=[target[name] for name in start.name], time_from_start=Duration(sec=1)
                ),
            ]
            response.status = GoalStatus.STATUS_SUCCEEDED
            response.result = replies[goal_id] = Motion.Result(start=start, trajectory=path)
            return response

        def cancel(_: object, _response: object) -> Never:
            pytest.fail("Unexpected cancel request")

        node.create_subscription(JointState, "encoders", on_encoder, qos_profile_sensor_data)
        # Jazzy's executor awaits async service callbacks, though the signature omits them.
        node.create_service(  # type: ignore[misc]
            SendGoal,
            "query/_action/send_goal",
            send_goal,
            callback_group=ReentrantCallbackGroup(),
        )
        node.create_service(GetResult, "query/_action/get_result", get_result)
        node.create_service(CancelGoal, "query/_action/cancel_goal", cancel)
        with subprocess.Popen(
            [
                str(capture),
                "--ros-args",
                "-r",
                f"__ns:={namespace}",
                "-r",
                "joint_states:=encoders",
                "-r",
                "preview/plan:=query",
                "-r",
                "preview/trajectory:=display",
                "-p",
                f"output:={results}",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        ) as child:
            try:
                deadline = monotonic() + 50  # Capture's 30 s discovery and 15 s first-goal bounds.
                while child.poll() is None and monotonic() < deadline:
                    executor.spin_once(timeout_sec=POLL_S)
                assert child.poll() is not None, "Capture timed out"
            finally:
                if child.poll() is None:
                    child.kill()
                output, _ = child.communicate(timeout=5)

        assert starts, output  # A failure during preroll must fail every case.
        log = (results / "results.tsv").read_text().splitlines()
        if failure is not None:
            assert child.returncode == 1 and f"Capture failed: {failure}\n" in output, output
            assert not log and not list(results.glob("*.cdr"))
            if feedback_count == 0:
                assert len(replies) == 1  # A successful reply still needs its own feedback.
            else:
                assert not replies  # Reject early duplicates before requesting a result.
            return

        assert child.returncode == 0, output
        assert len(log) == len(replies) == 2
        for row, (goal_id, reply) in zip(log, replies.items(), strict=True):
            recorded_id, elapsed = row.split("\t")
            assert recorded_id == goal_id and int(elapsed) > 0
            assert (
                deserialize_message((results / f"{goal_id}.cdr").read_bytes(), Motion.Result)
                == reply
            )
    finally:
        executor.shutdown()
        node.destroy_node()  # type: ignore[no-untyped-call]  # Jazzy omits the return type.
        try_shutdown()
