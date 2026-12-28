"""A mutable calibration provider cannot rewrite an already submitted Cartesian request."""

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
from tesseract_robotics.planning.collision import Metres
from tesseract_robotics.planning.errors import TCPOffsetError

TOOL = "calibrated_tip"
SHORT_M = Metres(0.120)
LONG_M = Metres(0.170)


def _request(robot: Robot, length: Metres) -> CompositeInstruction:
    names = robot.get_joint_names("manipulator")
    q = np.array([0.35, 0.2, 0, 0, 0, 0])
    links = robot.env.getState(names, q).link_transforms
    goal = links["link_1"].inverse() * links["tool0"] * Pose.from_xyz(0, 0, length)
    program = MotionProgram("manipulator", "tool0", "link_1", tcp_offset=TOOL)
    program.add_targets([StateTarget(q), CartesianTarget(Pose(goal)), StateTarget(q)])
    request = program.to_composite_instruction(names)
    request[1].asMoveInstruction().getWaypoint().asCartesianWaypoint().setSeed(JointState(names, q))
    return request


@pytest.mark.parametrize("batch", [False, True])
def test_submitted_tool_survives_recalibration(batch: bool) -> None:
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    composer = TaskComposer.from_config(num_threads=2)
    length = SHORT_M
    lookups = 0

    def calibrate(info: ManipulatorInfo) -> Pose:
        nonlocal lookups
        assert info.tcp_offset == TOOL
        lookups += 1
        return Pose.from_xyz(0, 0, length)

    robot.env.addFindTCPOffsetCallback(calibrate)
    short = _request(robot, SHORT_M)
    if batch:
        results = composer.plan_each(robot, [short, short], auto_seed=False, max_in_flight=2)
    else:
        results = [composer.plan(robot, short, auto_seed=False)]
    assert all(result.successful for result in results)
    assert lookups > 0
    before = lookups
    length = LONG_M
    for result in results:
        robot.check_goals(short, result)
    assert lookups == before

    # A new request must see the new calibration. The first call cannot change its input.
    assert short.getManipulatorInfo().tcp_offset == TOOL
    long_tool = _request(robot, LONG_M)
    latest = composer.plan(robot, long_tool, auto_seed=False)
    assert latest.successful, latest.message
    assert lookups > before
    robot.check_goals(long_tool, latest)

    # A different returned transform remains a real discrepancy, even when it matches today's tool.
    raw = results[0].raw_results
    assert raw is not None
    changed = raw.getManipulatorInfo()
    changed.tcp_offset = Pose.from_xyz(0, 0, LONG_M)
    raw.setManipulatorInfo(changed)
    with pytest.raises(GoalValidationError, match=r"move 2.*TCP offset"):
        robot.check_goals(short, results[0])


def test_missing_tool_is_a_configuration_error_before_solving() -> None:
    robot = Robot.from_tesseract_support(
        "abb_irb2400", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    composer = TaskComposer.from_config(num_threads=2)
    with pytest.raises(TCPOffsetError, match=TOOL):
        composer.plan(robot, _request(robot, SHORT_M), auto_seed=False)
