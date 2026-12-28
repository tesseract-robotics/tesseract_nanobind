"""Clock discontinuities invalidate old work but allow the next measured pose."""

import pytest
import test_action
from builtin_interfaces.msg import Time as Stamp
from rclpy.action.server import ServerGoalHandle
from rclpy.clock import ROSClock
from rclpy.clock_type import ClockType
from rclpy.parameter import Parameter
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tesseract_preview_msgs.action import PreviewJointMotion as Motion

from demo import check_confirmation
from preview_contract import (
    NS_PER_SECOND,
    ClockError,
    Instant,
    MotionChanged,
    NoState,
    RosNs,
    StateWindow,
    SteadyNs,
)

cell = test_action.cell


def _sample(ns: int) -> JointState:
    message = JointState(name=["waist"], position=[0.1])
    sec, nanosec = divmod(ns, NS_PER_SECOND)
    message.header.stamp = Stamp(sec=sec, nanosec=nanosec)
    return message


def test_system_clock_step_accepts_the_first_new_sample() -> None:
    # No simulated-time callback. The local ROS reading falls by ten seconds.
    window = StateWindow({"waist": (-1, 1)})
    old = Instant(RosNs(11 * NS_PER_SECOND), SteadyNs(1))
    window.observe(_sample(old.ros), old)
    window.begin(old)
    new = Instant(RosNs(NS_PER_SECOND), SteadyNs(2))
    window.observe(_sample(new.ros), new)
    with pytest.raises(MotionChanged):
        window.confirm(new)
    assert window.begin(new) == (0.1,)


def test_backward_clock_step_invalidates_a_still_fresh_sample() -> None:
    # Both local times are later than the packet. Its age alone cannot detect the step.
    window = StateWindow({"waist": (-1, 1)})
    before = Instant(RosNs(NS_PER_SECOND + 2), SteadyNs(1))
    window.observe(_sample(NS_PER_SECOND), before)
    window.begin(before)
    after = Instant(RosNs(NS_PER_SECOND + 1), SteadyNs(2))
    with pytest.raises(MotionChanged):
        window.confirm(after)
    with pytest.raises(NoState):
        window.begin(after)


def test_rewind_before_a_request_requires_a_new_measurement() -> None:
    window = StateWindow({"waist": (-1, 1)})
    before = Instant(RosNs(NS_PER_SECOND + 1), SteadyNs(1))
    window.observe(_sample(NS_PER_SECOND), before)
    with pytest.raises(NoState):
        window.begin(Instant(RosNs(NS_PER_SECOND), SteadyNs(2)))


def test_packet_reordering_does_not_reset_the_clock() -> None:
    window = StateWindow({"waist": (-1, 1)})
    now = Instant(RosNs(NS_PER_SECOND), SteadyNs(1))
    window.observe(_sample(now.ros), now)
    later = Instant(RosNs(now.ros + 1), SteadyNs(2))
    for stamp in (now.ros - 1, now.ros):
        with pytest.raises(ClockError, match="newer"):
            window.observe(_sample(stamp), later)
    window.observe(_sample(later.ros), later)
    assert window.begin(later) == (0.1,)


def test_goal_and_measurement_share_simulated_time_after_rewind(cell: test_action.Cell) -> None:
    # Drive both ROS clocks directly to avoid publishing a process-wide /clock.
    setting = Parameter("use_sim_time", value=True)  # type: ignore[no-untyped-call]  # Jazzy.
    clocks = []
    for node in (cell.driver, cell.node):
        assert node.set_parameters([setting])[0].successful
        clock = node.get_clock()
        assert isinstance(clock, ROSClock)
        clocks.append(clock)

    def advance(stamp_ns: int) -> None:
        for clock in clocks:
            clock.set_ros_time_override(Time(nanoseconds=stamp_ns, clock_type=ClockType.ROS_TIME))

    advance(11 * NS_PER_SECOND)
    cell.state()
    stale = cell.request()
    cell.until(cell.entered.is_set)
    advance(NS_PER_SECOND)
    cell.failure(stale, "MotionChanged")
    cell.release.set()
    cell.until(lambda: not cell.preview.busy)

    start = cell.state()
    goal = cell.request()
    assert goal.accepted and goal.stamp == start.header.stamp == Stamp(sec=1)
    pending = goal.get_result_async()
    cell.until(lambda: cell.preview.awaiting_confirmation)
    assert not pending.done()
    advance(NS_PER_SECOND + 1)
    confirmation = cell.state()
    cell.wait(pending)
    result = pending.result().result
    assert not result.failure and result.start == start
    assert result.trajectory.header.stamp == confirmation.header.stamp == Stamp(sec=1, nanosec=1)
    check_confirmation({NS_PER_SECOND: start, NS_PER_SECOND + 1: confirmation}, result, goal.stamp)


@pytest.mark.parametrize("callback", [True, False], ids=["jump", "local-step"])
def test_rewind_before_queued_execution_aborts_before_planning(
    cell: test_action.Cell, callback: bool
) -> None:
    ready = Future()

    async def queued(handle: ServerGoalHandle) -> Motion.Result:
        await ready
        return await cell.preview.execute(handle)

    cell.preview.server.register_execute_callback(queued)
    cell.watch()
    cell.release.set()
    setting = Parameter("use_sim_time", value=True)  # type: ignore[no-untyped-call]
    for node in (cell.driver, cell.node):
        assert node.set_parameters([setting])[0].successful

    def advance(ns: int) -> None:
        for node in (cell.driver, cell.node):
            clock = node.get_clock()
            assert isinstance(clock, ROSClock)
            clock.set_ros_time_override(Time(nanoseconds=ns, clock_type=ClockType.ROS_TIME))

    advance(11 * NS_PER_SECOND)
    if callback:
        cell.state()
    else:
        # Without a jump callback the acceptance reading is the only pre-step sample.
        cell.preview.jumps.unregister()
    goal = cell.request()
    assert goal.accepted and goal.stamp == Stamp(sec=11)
    advance(NS_PER_SECOND)
    cell.state()
    ready.set_result(None)
    cell.until(lambda: cell.preview.awaiting_confirmation or not cell.preview.busy)
    advance(NS_PER_SECOND + 1)
    cell.state()
    cell.failure(goal, "MotionChanged")
    assert not cell.requests
