"""ROS clients must share a generated action, including its type support."""

from builtin_interfaces.msg import Duration
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState
from tesseract_preview_msgs.action import PreviewJointMotion
from trajectory_msgs.msg import JointTrajectory


def test_preview_only_wire_contract() -> None:
    goal = PreviewJointMotion.Goal(
        joint_names=["waist"], positions_rad=[0.1], timeout=Duration(sec=1)
    )
    restored = deserialize_message(serialize_message(goal), PreviewJointMotion.Goal)
    assert restored == goal
    start = JointState(name=["waist"], position=[0.0])
    feedback = PreviewJointMotion.Feedback(start=start)
    assert deserialize_message(serialize_message(feedback), PreviewJointMotion.Feedback) == feedback
    failure = PreviewJointMotion.Result(failure="NoState", message="Waiting for joint states")
    result = deserialize_message(serialize_message(failure), PreviewJointMotion.Result)
    assert result == failure
    assert result.trajectory == JointTrajectory()
