"""An observed transient writer breaks a pending encoder confirmation."""

from copy import deepcopy
from time import monotonic_ns, sleep

import test_action
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from preview_contract import MAX_AGE_NS

cell = test_action.cell


def test_transient_match_with_queued_confirmation(cell: test_action.Cell) -> None:
    cell.watch()
    start = cell.state()
    cell.release.set()
    handle = cell.request()
    cell.until(lambda: cell.preview.awaiting_confirmation)
    original = cell.node.get_publishers_info_by_topic("joint_states")[0].endpoint_gid

    # Pause the executor until a second publisher has queued a fresh sample and
    # disappeared. Poll the DDS graph directly, inside the original freshness window.
    deadline = monotonic_ns() + MAX_AGE_NS
    other = cell.driver.create_publisher(JointState, "joint_states", qos_profile_sensor_data)
    while (
        not other.get_subscription_count()
        or len(cell.node.get_publishers_info_by_topic("joint_states")) != 2
    ):
        assert monotonic_ns() < deadline, "Second writer never matched"
        sleep(test_action.POLL_S)
    confirmation = deepcopy(start)
    confirmation.header.stamp = cell.driver.get_clock().now().to_msg()
    other.publish(confirmation)
    assert cell.driver.destroy_publisher(other)
    while len(cell.node.get_publishers_info_by_topic("joint_states")) != 1:
        assert monotonic_ns() < deadline, "Second writer remained visible"
        sleep(test_action.POLL_S)
    assert cell.node.get_publishers_info_by_topic("joint_states")[0].endpoint_gid == original
    cell.failure(handle, "MotionChanged")
    cell.recover()
