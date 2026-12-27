"""A matched move UUID and joint state cannot substitute for the requested TCP frames."""

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import CompositeInstruction
from tesseract_robotics.common import GeneralResourceLocator, JointState, ManipulatorInfo
from tesseract_robotics.planning import (
    CartesianTarget,
    GoalValidationError,
    MotionProgram,
    Pose,
    Robot,
    StateTarget,
    TaskComposer,
)

# The 120 mm tool extension makes an offset change visible in independent scene FK.
EXTENSION_M = 0.12
SHIFT_M = 0.05


@pytest.mark.parametrize(
    "change", ["offset", "working", "tcp", "unresolved", "same_named", "same_override"]
)
def test_cartesian_goal_uses_returned_frames(change: str) -> None:
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    names = robot.get_joint_names("manipulator")
    q = np.array([0.35, 0.2, 0, 0, 0, 0])
    offset = Pose.from_xyz(0, 0, EXTENSION_M)
    links = robot.env.getState(names, q).link_transforms
    goal = links["link_1"].inverse() * links["tool0"] * offset
    program = MotionProgram("manipulator", "tool0", "link_1", tcp_offset=offset)
    program.add_targets([StateTarget(q), CartesianTarget(Pose(goal)), StateTarget(q)])
    flat = program.to_composite_instruction(names)
    cart = flat[1].asMoveInstruction().getWaypoint().asCartesianWaypoint()
    cart.setSeed(JointState(names, q))
    child = CompositeInstruction()
    child.push_back(flat[1])
    request = CompositeInstruction()
    request.setManipulatorInfo(flat.getManipulatorInfo())
    request.push_back(flat[0])
    request.push_back(child)
    request.push_back(flat[2])
    if change == "same_named":
        robot.env.addFindTCPOffsetCallback(lambda _: offset)
    result = TaskComposer.from_config(num_threads=2).plan(robot, request, auto_seed=False)
    assert result.successful and result.raw_results is not None, result.message
    robot.check_goals(request, result)
    raw = result.raw_results
    previous = result.to_numpy()
    ids = [move.getUUID() for move in raw.flatten()]
    index = ids.index(flat[1].getUUID())
    move = raw.flatten()[index].asMoveInstruction()
    parent = raw[1].asCompositeInstruction()
    root = raw.getManipulatorInfo()
    if change == "offset":
        root.tcp_offset = Pose.from_xyz(0, 0, EXTENSION_M + SHIFT_M)
        raw.setManipulatorInfo(root)
    elif change == "working":
        info = ManipulatorInfo()
        info.working_frame = "base_link"
        parent.setManipulatorInfo(info)
    elif change == "tcp":
        info = ManipulatorInfo()
        info.tcp_frame = "link_4"
        move.setManipulatorInfo(info)
    elif change in ("unresolved", "same_named"):
        root.tcp_offset = "fixture_tip"
        raw.setManipulatorInfo(root)
    else:
        move.setManipulatorInfo(root)
    np.testing.assert_array_equal(result.to_numpy(), previous)
    assert [item.getUUID() for item in raw.flatten()] == ids
    if change.startswith("same"):
        robot.check_goals(request, result)
        return
    if change != "unresolved":
        used = root.getCombined(parent.getManipulatorInfo()).getCombined(move.getManipulatorInfo())
        solved = robot.env.getState(names, result[index].positions).link_transforms
        tcp = solved[used.tcp_frame.name()] * robot.env.findTCPOffset(used)
        reached = solved[used.working_frame.name()].inverse() * tcp
        assert np.linalg.norm(reached.translation - goal.translation) > SHIFT_M / 2
    with pytest.raises(GoalValidationError, match=r"move 2.*returned (frames|TCP offset)") as exc:
        robot.check_goals(request, result)
    if change == "offset":
        assert f"{SHIFT_M} m" in str(exc.value)
