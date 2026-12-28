"""An accepted cancellation wins the race against an invalid goal."""

import pytest
import test_action
from action_msgs.msg import GoalStatus
from rclpy.action.server import ServerGoalHandle
from rclpy.task import Future
from tesseract_preview_msgs.action import PreviewJointMotion as Motion

from preview_contract import NS_PER_SECOND

cell = test_action.cell


@pytest.mark.parametrize(
    ("names", "timeout_ns"),
    [(None, 0), (["waist", "waist"], 2 * NS_PER_SECOND)],
    ids=["zero-budget", "duplicate-axis"],
)
def test_cancel_before_execute_takes_precedence_over_validation(
    cell: test_action.Cell, names: list[str] | None, timeout_ns: int
) -> None:
    cell.watch()
    ready = Future()

    # Hold the queued execute callback until Jazzy acknowledges the cancel request.
    async def execute_after_cancel(handle: ServerGoalHandle) -> Motion.Result:
        await ready
        return await cell.preview.execute(handle)

    cell.preview.server.register_execute_callback(execute_after_cancel)
    handle = cell.request(names, timeout_ns)
    assert handle.accepted
    cancel = handle.cancel_goal_async()
    cell.wait(cancel)
    assert [goal.goal_id for goal in cancel.result().goals_canceling] == [handle.goal_id]
    ready.set_result(None)
    cell.failure(handle, "Cancelled", GoalStatus.STATUS_CANCELED)
    assert not cell.requests
    assert not cell.preview.busy
    cell.recover()
