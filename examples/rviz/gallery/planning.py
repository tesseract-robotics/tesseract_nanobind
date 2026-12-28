"""Plan an ABB preview in a private copy of the user's simulated workcell."""

from math import dist, hypot, isfinite

import numpy as np
from geometry_msgs.msg import PoseStamped
from preview_contract import AnglesRad, LimitsRad, PlanError, PreviewError, named_target, trajectory
from scenes import Scene
from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator, Isometry3d
from tesseract_robotics.environment import Environment
from tesseract_robotics.examples.abb_irb2400_viewer import (
    START_JOINT_RAD,
    TOOL_QUAT_XYZW,
    WAYPOINT_1_Y_M,
    WAYPOINT_X_M,
    WAYPOINT_Z_M,
)
from tesseract_robotics.kinematics import getRedundantSolutions
from tesseract_robotics.planning import JointTarget, MotionProgram, Pose, Robot, TaskComposer
from tesseract_robotics.planning.errors import IKNoSolutionError
from tesseract_robotics.planning.geometry import box, create_obstacle
from tesseract_robotics.viewer import RecordingPhase
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker, MarkerArray

from .playback import Timeline
from .wire import WORLD

GROUP, BASE, TOOL = "manipulator", "base_link", "tool0"
# Ogre works in single precision. Allow the round-off of normalising four components.
UNIT_ERROR = 8 * float(np.finfo(np.float32).eps)
# A single interactive request needs only a planner and a pipeline worker.
PLANNER_THREADS = 2
# The ABB pipeline moved a pi-radian joint goal to upper minus 1 mrad.
# Select IK solutions clear of that band instead of accepting an altered endpoint.
GOAL_INSET_RAD = 0.001


class InvalidTarget(PreviewError):
    """The input is not a finite, oriented pose in the gallery world."""


class InvalidScene(PreviewError):
    """The submitted fixture list is not a complete set of rigid boxes."""


def world_pose(message: PoseStamped) -> Pose:
    """Read metres and a scalar-last unit quaternion from a world-frame message."""
    if message.header.frame_id != WORLD:
        raise InvalidTarget("Supply the target in the world frame")
    p, q = message.pose.position, message.pose.orientation
    xyz = (p.x, p.y, p.z)
    xyzw = (q.x, q.y, q.z, q.w)
    if not all(map(isfinite, xyz + xyzw)) or abs(hypot(*xyzw) - 1) > UNIT_ERROR:
        raise InvalidTarget("Expected finite metres and a unit quaternion")
    return Pose.from_xyz_quat(xyz, xyzw)


def limits(env: Environment) -> LimitsRad:
    robot = Robot.build(env)
    bounds = robot.get_joint_limits(GROUP)
    return {
        name: (bounds[name]["lower"], bounds[name]["upper"])
        for name in robot.get_joint_names(GROUP)
    }


def with_obstacles(base: Environment, boxes: MarkerArray) -> Environment:
    """Build a full replacement before changing anything in the displayed cell."""
    robot = Robot.build(base.clone())
    seen: set[tuple[str, int]] = set()
    for i, marker in enumerate(boxes.markers):
        key = marker.ns, marker.id
        if key in seen or marker.type != Marker.CUBE or marker.action != Marker.ADD:
            raise InvalidScene("Send one ADD cube per unique namespace and id")
        seen.add(key)
        size = marker.scale.x, marker.scale.y, marker.scale.z
        if not all(isfinite(d) and d > 0 for d in size):
            raise InvalidScene("Box dimensions must be finite positive metres")
        pose = world_pose(PoseStamped(header=marker.header, pose=marker.pose))
        create_obstacle(robot, f"fixture_{i}", box(*size), transform=pose, parent_link=BASE)
    return robot.env


def nearest_goal(
    robot: Robot, target: Isometry3d, start: AnglesRad, bounds: LimitsRad
) -> AnglesRad:
    """Include equivalent wrist turns before ranking solutions by joint travel."""
    candidates = robot.ik(GROUP, target, TOOL, seed=start, all_solutions=True)
    indices = robot.env.getJointGroup(GROUP).getRedundancyCapableJointIndices()
    ranges = np.array(list(bounds.values()))
    valid = [
        AnglesRad(tuple(map(float, q)))
        for solution in candidates
        for q in (solution, *getRedundantSolutions(solution, ranges, indices))
        if all(
            lo + GOAL_INSET_RAD <= angle <= hi - GOAL_INSET_RAD
            for angle, (lo, hi) in zip(q, bounds.values(), strict=True)
        )
    ]
    if not valid:
        raise IKNoSolutionError("No ABB solution at least 1 mrad inside the joint limits")
    return min(valid, key=lambda q: dist(start, q))


def abb_cell() -> Scene:
    """Open the example's first waypoint without running a random OMPL plan first."""
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    bounds = limits(robot.env)
    seed = AnglesRad((START_JOINT_RAD,) * len(bounds))
    home = Pose.from_xyz_quat([WAYPOINT_X_M, WAYPOINT_1_Y_M, WAYPOINT_Z_M], TOOL_QUAT_XYZW)
    robot.env.setState(list(bounds), nearest_goal(robot, home, seed, bounds))
    return Scene(robot.env, [])


def plan(env: Environment, target: Pose) -> tuple[Timeline, JointTrajectory]:
    """Solve against the snapshot, returning a preview only after checking both ends."""
    robot = Robot.build(env)
    bounds = limits(env)
    names = list(bounds)
    state = env.getState()
    start = named_target(names, [state.joints[n] for n in names], bounds)
    relative = state.link_transforms[BASE].inverse() * target
    goal = nearest_goal(robot, relative, start, bounds)
    program = MotionProgram(GROUP, TOOL, BASE).set_joint_names(names)
    program.move_to(JointTarget(start)).move_to(JointTarget(goal))
    result = TaskComposer.from_config(num_threads=PLANNER_THREADS).plan(robot, program)
    output = trajectory(result, bounds, start, goal)
    motion = result.raw_results
    if motion is None:
        raise PlanError("Planner returned no program to display")
    return Timeline.build(Scene(env, [RecordingPhase(env, motion)], [motion])), output
