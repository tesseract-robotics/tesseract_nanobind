"""The box problem of the OMPL measurements (#362): upstream's gtest problem, without pytest.

A thin box between two states 1 rad apart in `joint_a1` of the KUKA IIWA. The same scene and
request shape exist in `tests/tesseract_motion_planners/` (`test_ompl_termination.py`,
`ompl_helpers.py`); migrating those to this module is deferred.
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import (
    CompositeInstruction,
    MoveInstruction,
    MoveInstructionPoly,
    MoveInstructionType,
    ProfileDictionary,
    StateWaypoint,
    StateWaypointPoly,
)
from tesseract_robotics.common import GeneralResourceLocator, ManipulatorInfo
from tesseract_robotics.motion_planners import PlannerRequest
from tesseract_robotics.motion_planners_ompl import OMPLRealVectorMoveProfile
from tesseract_robotics.planning import Pose, Robot, box, create_obstacle

OMPL_NAMESPACE = "OMPLMotionPlannerTask"
PROFILE = "FREESPACE"
ROBOT_NAME = "lbr_iiwa_14_r820"
MANIPULATOR = "manipulator"
TCP_FRAME = "tool0"
WORKING_FRAME = "base_link"
BOX_EDGES_M = (0.4, 0.001, 0.4)
BOX_CENTER_M = (0.5, 0.0, 0.55)
BOX_LINK_NAME = "box_attached"
BOX_JOINT_START = np.array([-0.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0])
BOX_JOINT_END = np.array([0.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0])


def build_scene():
    """The IIWA with the box, as `(env, manipulator joint names)`."""
    robot = Robot.from_tesseract_support(
        ROBOT_NAME, GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    create_obstacle(robot, BOX_LINK_NAME, box(*BOX_EDGES_M), Pose.from_xyz(*BOX_CENTER_M))
    return robot.env, robot.get_joint_names(MANIPULATOR)


def build_request(
    env,
    joint_names: Sequence[str],
    profile: OMPLRealVectorMoveProfile,
    waypoints: Sequence[np.ndarray] = (BOX_JOINT_START, BOX_JOINT_END),
) -> PlannerRequest:
    """A freespace request through `waypoints` (joint states) with `profile` under `PROFILE`."""
    manip_info = ManipulatorInfo()
    manip_info.manipulator = MANIPULATOR
    manip_info.tcp_frame = TCP_FRAME
    manip_info.working_frame = WORKING_FRAME
    program = CompositeInstruction(PROFILE)
    program.setManipulatorInfo(manip_info)
    for joints in waypoints:
        wp = StateWaypointPoly(StateWaypoint(joint_names, joints))
        program.push_back(
            MoveInstructionPoly(MoveInstruction(wp, MoveInstructionType.FREESPACE, PROFILE))
        )
    profiles = ProfileDictionary()
    profiles.addProfile(OMPL_NAMESPACE, PROFILE, profile)
    request = PlannerRequest()
    request.instructions = program
    request.env = env
    request.profiles = profiles
    return request
