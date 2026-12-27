"""The wire result must agree with the motion even when display delivery failed."""

import pytest
from builtin_interfaces.msg import Time as Stamp
from rclpy.constants import S_TO_NS
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState
from tesseract_preview_msgs.action import PreviewJointMotion as Motion
from tesseract_robotics.common import JointState as NativeState

import demo
from abb import abb_planner
from demo import GOALS, NAMES, START, PreviewMismatch, reference
from preview_contract import AnglesRad, trajectory
from verify_cpp import verify_result


@pytest.fixture(scope="module")
def expected() -> list[NativeState]:
    return reference(GOALS[0])


@pytest.fixture
def reply() -> Motion.Result:
    limits, solve = abb_planner()
    start, goal = AnglesRad(START), AnglesRad(GOALS[0])
    path = trajectory(solve(start, goal), limits, start, goal)
    state = JointState(name=NAMES, position=list(START))
    state.header.stamp = Stamp(sec=1)
    path.header.stamp = Stamp(sec=2)
    return Motion.Result(start=state, trajectory=path)


def test_warning_keeps_the_complete_numeric_check(
    reply: Motion.Result, expected: list[NativeState], caplog: pytest.LogCaptureFixture
) -> None:
    reply.message = "Display publication failed. Disconnected"
    verify_result(serialize_message(reply), GOALS[0], expected)
    assert reply.message in caplog.text
    reply.trajectory.points[1].positions[0] += 1
    with pytest.raises(PreviewMismatch, match="positions"):
        verify_result(serialize_message(reply), GOALS[0], expected)
    reply.failure = "MotionChanged"
    with pytest.raises(PreviewMismatch, match="MotionChanged"):
        verify_result(serialize_message(reply), GOALS[0], expected)


def test_wrong_duration_pair_is_visible_after_cdr_round_trip(
    reply: Motion.Result, expected: list[NativeState]
) -> None:
    elapsed = reply.trajectory.points[-1].time_from_start
    assert elapsed.sec == 1
    # The same total nanoseconds can be represented by a malformed ROS Duration.
    elapsed.sec -= 1
    elapsed.nanosec += S_TO_NS
    with pytest.raises(PreviewMismatch, match=rf"Wrong time at point .*{elapsed.nanosec} ns"):
        verify_result(serialize_message(reply), GOALS[0], expected)


@pytest.mark.parametrize("accepted_s", [0, 2, 3], ids=["unstamped", "simultaneous", "preroll"])
def test_confirmation_must_postdate_goal_acceptance(reply: Motion.Result, accepted_s: int) -> None:
    confirmation = JointState(name=NAMES, position=list(START))
    confirmation.header.stamp = reply.trajectory.header.stamp
    samples = {S_TO_NS: reply.start, 2 * S_TO_NS: confirmation}
    demo.check_confirmation(samples, reply, Stamp(sec=1))
    with pytest.raises(PreviewMismatch, match="acceptance"):
        demo.check_confirmation(samples, reply, Stamp(sec=accepted_s))
