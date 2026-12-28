"""An asynchronous, preview-only ROS 2 action for one fixed revolute group."""

import logging
import signal
from concurrent.futures import Executor, Future, ThreadPoolExecutor
from threading import Event
from time import monotonic_ns
from types import FrameType

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.clock import Clock, JumpThreshold, TimeJump
from rclpy.clock_type import ClockType
from rclpy.duration import Duration
from rclpy.event_handler import QoSSubscriptionMatchedInfo, SubscriptionEventCallbacks
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future as Wake
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import JointState
from tesseract_preview_msgs.action import PreviewJointMotion as Motion
from trajectory_msgs.msg import JointTrajectory

from abb import Solve, abb_planner
from preview_contract import (
    MAX_AGE_NS,
    NS_PER_SECOND,
    AnglesRad,
    Instant,
    LimitsRad,
    MotionChanged,
    PreviewError,
    RosNs,
    StateWindow,
    SteadyNs,
    named_target,
    trajectory,
)

# Bound the idle wait for a worker or deadline to one fifth of a 20 Hz sample.
POLL_S = 0.01
# Wake for a process shutdown signal even if the ROS graph is quiet.
SHUTDOWN_POLL_S = 0.1
LOG = logging.getLogger("preview")


class InvalidBudget(PreviewError):
    """The client must state a positive time budget."""


class DeadlineExceeded(PreviewError):
    """The server's steady clock reached the accepted budget."""


class Cancelled(PreviewError):
    """The ROS server accepted cancellation before the result was committed."""


class Stopping(PreviewError):
    """The node is shutting down."""


class StateSourceError(PreviewError):
    """Discovery must report one stable encoder endpoint."""


def _deadline(request: Motion.Goal, accepted: SteadyNs) -> SteadyNs:
    timeout = request.timeout
    budget = timeout.sec * NS_PER_SECOND + timeout.nanosec
    if budget <= 0 or timeout.sec < 0 or not 0 <= timeout.nanosec < NS_PER_SECOND:
        raise InvalidBudget("Supply a finite, positive duration")
    return SteadyNs(accepted + budget)


class Preview:
    """One action in a single-threaded executor. Only the worker touches the planner."""

    def __init__(self, node: Node, limits: LimitsRad, solve: Solve, worker: Executor) -> None:
        self.states = StateWindow(limits)
        self.solve = solve
        self.worker = worker
        self._work: Future[JointTrajectory] | None = None
        self._sample = JointState()
        self._source: tuple[int, ...] | None = None
        self._wake: Wake | None = None
        self._stopping = False
        self.accepted: tuple[SteadyNs, int] | None = None
        self.awaiting_confirmation = False
        self.clock = node.get_clock()
        self.output = node.create_publisher(JointTrajectory, "~/trajectory", 1)
        self._publishers = node.get_publishers_info_by_topic
        self._subscription = node.create_subscription(
            JointState,
            "joint_states",
            self.on_state,
            qos_profile_sensor_data,
            event_callbacks=SubscriptionEventCallbacks(matched=self.on_match),
        )
        self.timer = node.create_timer(
            POLL_S, self.notify, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.timer.cancel()
        self.jumps = self.clock.create_jump_callback(
            JumpThreshold(
                min_forward=Duration(nanoseconds=MAX_AGE_NS + 1),
                min_backward=Duration(nanoseconds=-1),
                on_clock_change=True,
            ),
            post_callback=self.on_jump,
        )
        self.server = ActionServer(
            node,
            Motion,
            "~/plan",
            execute_callback=self.execute,
            goal_callback=self.admit,
            handle_accepted_callback=self.activate,
            cancel_callback=self.cancel,
        )

    @property
    def busy(self) -> bool:
        """A cancelled or expired native call still owns the model until it returns."""
        return self.accepted is not None or (self._work is not None and not self._work.done())

    def admit(self, _: Motion.Goal) -> GoalResponse:
        """Reject overlap before promising a terminal result."""
        return GoalResponse.REJECT if self._stopping or self.busy else GoalResponse.ACCEPT

    def activate(self, handle: ServerGoalHandle) -> None:
        """Reserve the worker synchronously, before scheduling the coroutine."""
        now = self.now()
        self.states.track_clock(now)
        self.accepted = now.steady, self.states.epoch
        handle.execute()

    def cancel(self, _: ServerGoalHandle) -> CancelResponse:
        """Wake the executor. Jazzy transitions the goal to cancelling on return."""
        self.notify()
        return CancelResponse.ACCEPT

    def stop(self) -> None:
        """Reject further admissions and settle the current request without publication."""
        self._stopping = True
        self.notify()

    def settle(self, executor: SingleThreadedExecutor) -> None:
        """Close admission and give outstanding result services one idle interval to send."""
        self.stop()
        while self.accepted is not None:
            executor.spin_once(timeout_sec=SHUTDOWN_POLL_S)
        # Jazzy schedules the result service's send callback after execute() returns.
        # Keep spinning with a steady deadline even when simulated time is paused.
        end_ns = monotonic_ns() + round(SHUTDOWN_POLL_S * NS_PER_SECOND)
        while (remaining_ns := end_ns - monotonic_ns()) > 0:
            executor.spin_once(timeout_sec=remaining_ns / NS_PER_SECOND)

    def now(self) -> Instant:
        """Sample both clocks without interchanging their epochs."""
        return Instant(RosNs(self.clock.now().nanoseconds), SteadyNs(monotonic_ns()))

    def notify(self) -> None:
        """Wake a waiting action on the executor thread."""
        if self._wake is not None and not self._wake.done():
            self._wake.set_result(None)

    async def _wait(self) -> None:
        self._wake = Wake()
        await self._wake
        self._wake = None

    def on_jump(self, _: TimeJump) -> None:
        """Discard the snapshot and any result in transit across a clock discontinuity."""
        self.states.reset()
        self.notify()

    def on_match(self, event: QoSSubscriptionMatchedInfo) -> None:
        """A transient second writer may disappear before the next graph query."""
        # total_count includes matches that have already disconnected. The first
        # writer establishes the stream. Any later change breaks tracking.
        if event.current_count != 1 or event.total_count > 1:
            self.states.invalidate()
            self.notify()

    def _publisher(self) -> tuple[int, ...]:
        # Jazzy exposes endpoint IDs through graph discovery, not the sample callback.
        # This checks the observed graph. It cannot authenticate an individual packet.
        publishers = self._publishers(self._subscription.topic_name)
        if len(publishers) != 1:
            raise StateSourceError(f"Expected one joint state publisher, found {len(publishers)}")
        endpoint = tuple(publishers[0].endpoint_gid)
        if not any(endpoint):
            raise StateSourceError("Joint state publisher has no observable endpoint ID")
        return endpoint

    def on_state(self, msg: JointState) -> None:
        """Keep a single complete sample. Invalid measurements break tracking."""
        try:
            source = self._publisher()
            if self._source != source:
                self.states.invalidate()
            self.states.observe(msg, self.now())
            self._sample = msg
            self._source = source
        except PreviewError as exc:
            self.states.invalidate()
            LOG.warning("Rejected state. %s", exc)
        self.notify()

    def _plan(self, start: AnglesRad, target: AnglesRad) -> JointTrajectory:
        result = self.solve(start, target)
        return trajectory(result, self.states.limits, start, target)

    def _check(self, handle: ServerGoalHandle, deadline: SteadyNs) -> Instant:
        if handle.is_cancel_requested:
            raise Cancelled("Cancelled before publication")
        if self._stopping:
            raise Stopping("The server is stopping")
        now = self.now()
        if now.steady >= deadline:
            raise DeadlineExceeded("The preview exceeded its time budget")
        return now

    async def _confirmed(
        self, handle: ServerGoalHandle, deadline: SteadyNs, work: Future[JointTrajectory]
    ) -> JointTrajectory:
        while not work.done():
            self.states.confirm(self._check(handle, deadline))
            await self._wait()
        completed = self._check(handle, deadline)
        self.states.confirm(completed)
        message = work.result()
        self.awaiting_confirmation = True
        while True:
            self.states.confirm(self._check(handle, deadline))
            if self.states.latest is not None and self.states.latest[0] > completed.ros:
                if self._publisher() != self._source:
                    raise StateSourceError("Joint state publisher changed before publication")
                message.header.stamp = self._sample.header.stamp
                return message
            await self._wait()

    async def execute(self, handle: ServerGoalHandle) -> Motion.Result:
        """Return the authoritative action result and mirror only confirmed successes."""
        reply = Motion.Result()
        self.timer.reset()
        try:
            assert self.accepted is not None
            if handle.is_cancel_requested:
                raise Cancelled("Cancelled before request validation")
            request: Motion.Goal = handle.request
            accepted, epoch = self.accepted
            deadline = _deadline(request, accepted)
            if self.states.epoch != epoch:
                raise MotionChanged("ROS clock changed after goal acceptance")
            target = named_target(request.joint_names, request.positions_rad, self.states.limits)
            source = self._publisher()
            start = self.states.begin(self._check(handle, deadline))
            if source != self._source:
                raise StateSourceError("Joint state publisher changed before planning")
            reply.start = self._sample
            handle.publish_feedback(Motion.Feedback(start=reply.start))
            self._work = self.worker.submit(self._plan, start, target)
            path = await self._confirmed(handle, deadline, self._work)
            # No await between the last check and commit. A cancel callback cannot interleave.
            self.states.confirm(self._check(handle, deadline))
        except Cancelled as exc:
            handle.canceled()
            reply.failure, reply.message = type(exc).__name__, str(exc)
        except PreviewError as exc:
            handle.abort()
            reply.failure, reply.message = type(exc).__name__, str(exc)
        except Exception as exc:
            LOG.exception("Planner failed")
            handle.abort()
            reply.failure, reply.message = "PlannerError", str(exc)
        else:
            reply.trajectory = path
            handle.succeed()
            # The action owns the result. Jazzy substitutes an empty result if any
            # exception escapes this callback, even after the goal has succeeded.
            try:
                self.output.publish(path)
            except Exception as exc:
                reply.message = f"Display publication failed. {exc}"
                LOG.exception("Display publication failed for the completed preview")
        finally:
            self.timer.cancel()
            self.awaiting_confirmation = False
            self.accepted = None
        return reply


def main() -> None:
    """Stop admitting work before shutting down ROS. Never send a controller command."""
    stopping = Event()

    def request_stop(_: int, frame: FrameType | None) -> None:
        stopping.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    limits, solve = abb_planner()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("preview")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        with ThreadPoolExecutor(max_workers=1) as worker:
            preview = Preview(node, limits, solve, worker)
            while not stopping.is_set():
                executor.spin_once(timeout_sec=SHUTDOWN_POLL_S)
            preview.settle(executor)
            preview.server.destroy()
    finally:
        executor.shutdown()
        node.destroy_node()  # type: ignore[no-untyped-call]  # Jazzy omits the return type.
        try_shutdown()


if __name__ == "__main__":
    main()
