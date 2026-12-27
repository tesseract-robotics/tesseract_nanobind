"""Race cancellation and state changes against a blocked real ROS action."""

from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from time import monotonic
from typing import cast
from uuid import uuid4

import numpy as np
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import JointState
from tesseract_preview_msgs.action import PreviewJointMotion as Motion
from tesseract_robotics.planning import PlanningResult, TrajectoryPoint
from trajectory_msgs.msg import JointTrajectory

from preview import Preview
from preview_contract import NS_PER_SECOND, AnglesRad

LIMITS = {"waist": (-1.0, 1.0), "wrist": (-2.0, 2.0)}
# A local test bound for graph discovery, server callbacks and teardown.
TIMEOUT_S = 10.0
POLL_S = 0.01
# Expire inside the freshness budget while the test holds the solver.
SHORT_BUDGET_NS = NS_PER_SECOND // 10


class Cell:
    """The solver blocks until the client has exercised a specific race."""

    def __init__(
        self, executor: SingleThreadedExecutor, node: Node, driver: Node, worker: ThreadPoolExecutor
    ) -> None:
        self.executor = executor
        self.node = node
        self.driver = driver
        self.entered, self.release = Event(), Event()
        self.requests: list[AnglesRad] = []
        self.previews: list[JointTrajectory] = []
        self.preview = Preview(node, LIMITS, self.solve, worker)
        self.client = ActionClient(driver, Motion, "preview/plan")
        self.encoders = driver.create_publisher(JointState, "joint_states", qos_profile_sensor_data)
        self.until(
            lambda: (
                self.client.server_is_ready()
                and self.encoders.get_subscription_count() > 0
                and len(node.get_publishers_info_by_topic("joint_states")) == 1
            )
        )

    def watch(self) -> None:
        output = self.driver.create_subscription(
            JointTrajectory, "preview/trajectory", self.previews.append, 1
        )
        self.until(lambda: output.get_publisher_count() > 0)

    def solve(self, start: AnglesRad, goal: AnglesRad) -> PlanningResult:
        self.requests.append(goal)
        self.entered.set()
        if not self.release.wait(TIMEOUT_S):
            raise TimeoutError("Test did not release solve")
        return PlanningResult(
            True,
            trajectory=[
                TrajectoryPoint(list(LIMITS), np.array(start), time=0.0),
                TrajectoryPoint(list(LIMITS), np.array(goal), time=1.0),
            ],
        )

    def until(self, done: Callable[[], bool]) -> None:
        deadline = monotonic() + TIMEOUT_S
        while not done():
            if monotonic() >= deadline:
                raise TimeoutError(f"{self.requests=} {self.previews=}")
            self.executor.spin_once(timeout_sec=POLL_S)

    def wait(self, future: Future) -> None:
        self.until(future.done)
        assert future.exception() is None

    def state(self, waist: float = 0.1) -> JointState:
        msg = JointState(name=["wrist", "waist"], position=[0.0, waist])
        msg.header.stamp = self.driver.get_clock().now().to_msg()
        self.encoders.publish(msg)
        stamp = msg.header.stamp.sec * NS_PER_SECOND + msg.header.stamp.nanosec
        self.until(
            lambda: (
                self.preview.states.latest is not None and self.preview.states.latest[0] == stamp
            )
        )
        return msg

    def request(
        self, names: list[str] | None = None, timeout_ns: int = 2 * NS_PER_SECOND
    ) -> ClientGoalHandle:
        sec, nsec = divmod(timeout_ns, NS_PER_SECOND)
        goal = Motion.Goal(
            joint_names=["wrist", "waist"] if names is None else names,
            positions_rad=[0.0, 0.3],
            timeout=Duration(sec=sec, nanosec=nsec),
        )
        reply = self.client.send_goal_async(goal)
        self.wait(reply)
        return cast(ClientGoalHandle, reply.result())

    def failure(
        self, handle: ClientGoalHandle, name: str, status: int = GoalStatus.STATUS_ABORTED
    ) -> None:
        assert handle.accepted
        reply = handle.get_result_async()
        self.wait(reply)
        response = reply.result()
        assert response.status == status
        assert response.result.failure == name
        assert response.result.message
        assert not response.result.trajectory.points
        assert not self.previews

    def cancel(self, handle: ClientGoalHandle) -> None:
        cancel = handle.cancel_goal_async()
        self.wait(cancel)
        assert [goal.goal_id for goal in cancel.result().goals_canceling] == [handle.goal_id]
        self.failure(handle, "Cancelled", GoalStatus.STATUS_CANCELED)

    def recover(self) -> None:
        """A fresh pose can start the next request, with no late result from its predecessor."""
        self.release.set()
        self.until(lambda: not self.preview.busy)
        start = self.state(waist=-0.2)
        assert not self.previews
        goal = self.request()
        assert goal.accepted
        result = goal.get_result_async()
        self.until(lambda: self.preview.awaiting_confirmation)
        confirmation = self.state(waist=-0.2)
        self.wait(result)
        reply = result.result()
        assert reply.status == GoalStatus.STATUS_SUCCEEDED
        assert not reply.result.failure and reply.result.start == start
        assert reply.result.trajectory.header.stamp == confirmation.header.stamp
        self.until(lambda: bool(self.previews))
        assert self.previews == [reply.result.trajectory]
        assert list(self.previews[0].points[0].positions) == [-0.2, 0.0]


@pytest.fixture
def cell() -> Iterator[Cell]:
    namespace = f"/test_{uuid4().hex}"
    rclpy.init()
    executor = SingleThreadedExecutor()
    node = rclpy.create_node("preview", namespace=namespace)
    driver = rclpy.create_node("driver", namespace=namespace)
    executor.add_node(node)
    executor.add_node(driver)
    try:
        with ThreadPoolExecutor(max_workers=1) as worker:
            context = Cell(executor, node, driver, worker)
            try:
                yield context
            finally:
                context.release.set()
                context.client.destroy()
                context.preview.server.destroy()
    finally:
        executor.shutdown()
        driver.destroy_node()  # type: ignore[no-untyped-call]  # No Jazzy return annotation.
        node.destroy_node()  # type: ignore[no-untyped-call]
        try_shutdown()


def test_no_motion_before_input_validation(cell: Cell) -> None:
    cell.watch()
    cell.failure(cell.request(), "NoState")
    cell.state()
    cell.failure(cell.request(["waist", "waist"]), "AxisError")
    cell.failure(cell.request(timeout_ns=0), "InvalidBudget")
    assert not cell.requests
    cell.recover()


def test_cancellation_and_busy_drain(cell: Cell) -> None:
    cell.watch()
    cell.state()
    request = cell.request()
    cell.until(cell.entered.is_set)
    assert not cell.request().accepted
    cell.cancel(request)
    assert not cell.request().accepted  # Underlying C++ work is still running.
    cell.release.set()
    cell.until(lambda: not cell.preview.busy)
    cell.state()
    assert len(cell.requests) == 1
    assert not cell.previews
    cell.recover()


def test_cancel_after_computation_still_prevents_publication(cell: Cell) -> None:
    cell.watch()
    cell.state()
    cell.release.set()
    request = cell.request()
    cell.until(lambda: cell.preview.awaiting_confirmation)
    cell.cancel(request)
    cell.state()
    assert not cell.previews
    cell.recover()


def test_timeout_never_returns_late_trajectory(cell: Cell) -> None:
    cell.watch()
    cell.state()
    request = cell.request(timeout_ns=SHORT_BUDGET_NS)
    cell.until(cell.entered.is_set)
    cell.failure(request, "DeadlineExceeded")
    cell.release.set()
    cell.until(lambda: not cell.preview.busy)
    cell.state()
    assert not cell.previews
    cell.recover()


def test_observed_motion_invalidates_result(cell: Cell) -> None:
    cell.watch()
    cell.state()
    request = cell.request()
    cell.until(cell.entered.is_set)
    cell.state(0.2)
    cell.state()
    cell.release.set()
    cell.failure(request, "MotionChanged")
    cell.recover()


def test_lost_confirmation_aborts(cell: Cell) -> None:
    cell.watch()
    cell.state()
    cell.release.set()
    request = cell.request()
    cell.until(lambda: cell.preview.awaiting_confirmation)
    cell.failure(request, "ClockError")
    cell.recover()


def test_stale_encoder_aborts_while_solver_owns_the_model(cell: Cell) -> None:
    cell.watch()
    cell.state()
    request = cell.request()
    cell.until(cell.entered.is_set)
    cell.failure(request, "ClockError")
    assert not cell.request().accepted
    cell.recover()


def test_clock_change_during_solve_requires_a_new_measurement(cell: Cell) -> None:
    def use_sim_time(enabled: bool) -> None:
        # Jazzy's Parameter constructor has no annotations. Keep its input typed here.
        setting = Parameter("use_sim_time", value=enabled)  # type: ignore[no-untyped-call]
        assert cell.node.set_parameters([setting])[0].successful

    cell.watch()
    cell.state()
    request = cell.request()
    cell.until(cell.entered.is_set)
    # A switched clock starts at zero while waiting for the first /clock sample.
    # The steady timer still has to wake the action and reject the previous epoch.
    use_sim_time(True)
    cell.failure(request, "MotionChanged")
    use_sim_time(False)
    cell.recover()


def test_result_needs_fresh_confirmation_and_no_viewer(cell: Cell) -> None:
    start = cell.state()
    cell.release.set()
    request = cell.request()
    reply = request.get_result_async()
    cell.until(lambda: cell.preview.awaiting_confirmation)
    assert not reply.done()
    confirmation = cell.state()
    cell.wait(reply)
    response = reply.result()
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.failure == ""
    assert response.result.start == start
    assert response.result.trajectory.header.stamp == confirmation.header.stamp
    assert list(response.result.trajectory.points[-1].positions) == [0.3, 0.0]


def test_shutdown_suppresses_late_work(cell: Cell) -> None:
    cell.watch()
    cell.state()
    request = cell.request()
    cell.until(cell.entered.is_set)
    cell.preview.stop()
    cell.failure(request, "Stopping")
    cell.release.set()
    assert not cell.request().accepted
    assert not cell.previews


def test_display_failure_cannot_erase_a_successful_reply(cell: Cell) -> None:
    start = cell.state()
    cell.release.set()
    request = cell.request()
    reply = request.get_result_async()
    cell.until(lambda: cell.preview.awaiting_confirmation)
    assert cell.node.destroy_publisher(cell.preview.output)
    cell.state()
    cell.wait(reply)
    response = reply.result()
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.failure == ""
    assert response.result.start == start
    assert list(response.result.trajectory.points[-1].positions) == [0.3, 0.0]
    assert "display" in response.result.message.lower()


def test_stop_sends_already_requested_result_before_executor_stops(cell: Cell) -> None:
    cell.state()
    handle = cell.request()
    reply = handle.get_result_async()
    cell.until(cell.entered.is_set)
    cell.state()
    # A client in another process cannot advance the server after teardown.
    cell.executor.remove_node(cell.driver)
    client_only = SingleThreadedExecutor()
    client_only.add_node(cell.driver)
    try:
        cell.preview.settle(cell.executor)
        client_only.spin_until_future_complete(reply, timeout_sec=1.0)
        assert reply.done(), "Server stopped before the result reached its client"
        response = reply.result()
        assert response.status == GoalStatus.STATUS_ABORTED
        assert response.result.failure == "Stopping"
        assert not response.result.trajectory.points
    finally:
        client_only.shutdown()


def test_ambiguous_source_blocks_admission_to_solver(cell: Cell) -> None:
    cell.state()
    cell.release.set()
    cell.driver.create_publisher(JointState, "joint_states", qos_profile_sensor_data)
    cell.until(lambda: len(cell.node.get_publishers_info_by_topic("joint_states")) == 2)
    cell.failure(cell.request(), "StateSourceError")
    assert not cell.requests


def test_replacement_source_cannot_confirm_the_previous_pose(cell: Cell) -> None:
    cell.watch()
    cell.state()
    cell.release.set()
    handle = cell.request()
    cell.until(lambda: cell.preview.awaiting_confirmation)
    original = cell.node.get_publishers_info_by_topic("joint_states")[0].endpoint_gid
    assert cell.driver.destroy_publisher(cell.encoders)
    cell.encoders = cell.driver.create_publisher(
        JointState, "joint_states", qos_profile_sensor_data
    )

    def replacement_visible() -> bool:
        sources = cell.node.get_publishers_info_by_topic("joint_states")
        return (
            cell.encoders.get_subscription_count() > 0
            and len(sources) == 1
            and sources[0].endpoint_gid != original
        )

    cell.until(replacement_visible)
    cell.state()
    cell.failure(handle, "MotionChanged")
    cell.recover()
