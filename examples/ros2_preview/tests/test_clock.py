"""Exercise a backward jump through Jazzy's real simulated-time subscription."""

from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from time import monotonic
from uuid import uuid4

import pytest
import rclpy
from builtin_interfaces.msg import Time
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import try_shutdown
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tesseract_robotics.planning import PlanningResult

from preview import Preview
from preview_contract import NS_PER_SECOND, AnglesRad

DISCOVERY_TIMEOUT_S = 10.0
POLL_S = 0.01


@pytest.mark.parametrize("next_sec", [1, 11], ids=["rewind", "forward_gap"])
def test_jump_clears_the_snapshot_and_invalidates_the_solve(next_sec: int) -> None:
    namespace = f"/clock_test_{uuid4().hex}"
    rclpy.init()
    driver = rclpy.create_node("source", namespace=namespace)
    node = rclpy.create_node(
        "preview",
        namespace=namespace,
        cli_args=["--ros-args", "-p", "use_sim_time:=true", "-r", f"/clock:={namespace}/time"],
    )
    executor = SingleThreadedExecutor()
    executor.add_node(driver)
    executor.add_node(node)

    def never_solve(start: AnglesRad, goal: AnglesRad) -> PlanningResult:
        raise AssertionError((start, goal))

    def until(done: Callable[[], bool]) -> None:
        deadline = monotonic() + DISCOVERY_TIMEOUT_S
        while not done():
            if monotonic() > deadline:
                raise TimeoutError("Simulated clock or joint state did not reach preview")
            executor.spin_once(timeout_sec=POLL_S)

    try:
        with ThreadPoolExecutor(max_workers=1) as worker:
            preview = Preview(node, {"elbow": (-1.0, 1.0)}, never_solve, worker)
            ticks = driver.create_publisher(Clock, "time", 1)
            positions = driver.create_publisher(JointState, "joint_states", qos_profile_sensor_data)
            until(
                lambda: (
                    ticks.get_subscription_count() > 0
                    and positions.get_subscription_count() > 0
                    # The first sample can outrun the endpoint discovery used by the server.
                    and len(node.get_publishers_info_by_topic("joint_states")) == 1
                )
            )
            ticks.publish(Clock(clock=Time(sec=10)))
            until(lambda: preview.now().ros == 10 * NS_PER_SECOND)
            state = JointState(name=["elbow"], position=[0.1])
            state.header.stamp = Time(sec=10)
            positions.publish(state)
            until(lambda: preview.states.latest is not None)
            assert preview.states.begin(preview.now()) == (0.1,)
            ticks.publish(Clock(clock=Time(sec=next_sec)))
            until(lambda: preview.now().ros == next_sec * NS_PER_SECOND)
            assert preview.states.latest is None
            assert preview.states.origin is None
            preview.server.destroy()
    finally:
        executor.shutdown()
        node.destroy_node()  # type: ignore[no-untyped-call]  # Jazzy lacks a return annotation.
        driver.destroy_node()  # type: ignore[no-untyped-call]
        try_shutdown()
