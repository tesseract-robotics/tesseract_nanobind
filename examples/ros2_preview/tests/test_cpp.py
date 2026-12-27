"""A valid CDR result must fail verification after any interior edit."""

from pathlib import Path
from uuid import uuid4

import pytest
from rclpy.constants import S_TO_NS
from rclpy.serialization import serialize_message
from tesseract_preview_msgs.action import PreviewJointMotion as Motion
from trajectory_msgs.msg import JointTrajectoryPoint

from demo import GOALS, NAMES, START, PreviewMismatch, reference
from verify_cpp import captures, verify_result


def test_capture_requires_one_timed_result_per_goal(tmp_path: Path) -> None:
    first, second = uuid4().hex, uuid4().hex
    log = tmp_path / "results.tsv"
    first_file = tmp_path / f"{first}.cdr"
    second_file = tmp_path / f"{second}.cdr"
    first_file.touch()
    second_file.touch()
    log.write_text(f"{first}\t11\n{second}\t12\n")
    assert captures(tmp_path, 2) == [(first_file, 11), (second_file, 12)]
    with pytest.raises(PreviewMismatch):
        captures(tmp_path, 3)
    for row in (f"{first}\t11", f"{second}\t0", f"{uuid4().hex}\t11", "../other\t11"):
        log.write_text(f"{first}\t11\n{row}\n")
        with pytest.raises(PreviewMismatch):
            captures(tmp_path, 2)


def test_cpp_capture() -> None:
    goal = GOALS[0]
    native = reference(goal)
    result = Motion.Result()
    result.start.name = NAMES.copy()
    result.start.position = list(START)
    result.start.header.stamp.sec = 1
    path = result.trajectory
    path.header.stamp.sec = 2
    path.joint_names = NAMES.copy()
    for state in native:
        point = JointTrajectoryPoint(
            positions=state.position.tolist(),
            velocities=state.velocity.tolist(),
            accelerations=state.acceleration.tolist(),
        )
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(
            round(state.time * S_TO_NS), S_TO_NS
        )
        path.points.append(point)

    def check() -> None:
        verify_result(serialize_message(result), goal, native)

    check()
    result.start.position.pop()
    with pytest.raises(PreviewMismatch, match="encoder pose"):
        check()
    result.start.position = list(START)
    path.header.stamp.sec = result.start.header.stamp.sec
    with pytest.raises(PreviewMismatch, match="confirmation"):
        check()
    path.header.stamp.sec = 2
    middle = path.points[len(path.points) // 2]
    for values in (middle.positions, middle.velocities, middle.accelerations):
        original = values[2]
        values[2] += 1
        with pytest.raises(PreviewMismatch):
            check()
        values[2] = original
    middle.time_from_start.nanosec ^= 1
    with pytest.raises(PreviewMismatch):
        check()
    middle.time_from_start.nanosec ^= 1
    path.joint_names[0] = path.joint_names[1]
    with pytest.raises(PreviewMismatch):
        check()
