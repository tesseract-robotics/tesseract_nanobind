"""The only model-specific part of this example. The ROS callbacks never own the robot."""

from collections.abc import Callable

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.planning import (
    JointTarget,
    MotionProgram,
    PlanningResult,
    Robot,
    TaskComposer,
)
from tesseract_robotics.scene_graph import JointType

from preview_contract import AnglesRad, AxisError, LimitsRad

GROUP = "manipulator"
type Solve = Callable[[AnglesRad, AnglesRad], PlanningResult]


def abb_planner() -> tuple[LimitsRad, Solve]:
    """Build one fixed cell for serial use by the worker."""
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    names = robot.get_joint_names(GROUP)
    if {j.name() for j in robot.env.getActiveJointIds()} != set(names):
        raise AxisError("The arm must include every active axis in the cell")
    if any(robot.env.getJoint(name).type != JointType.REVOLUTE for name in names):
        raise AxisError("This example accepts only bounded revolute axes")
    bounds = robot.get_joint_limits(GROUP)
    limits = {name: (bounds[name]["lower"], bounds[name]["upper"]) for name in names}
    composer = TaskComposer.from_config(num_threads=2)

    def plan(start: AnglesRad, goal: AnglesRad) -> PlanningResult:
        robot.set_joints(dict(zip(names, start, strict=True)))
        program = MotionProgram(GROUP, "tool0", "base_link").set_joint_names(names)
        program.move_to(JointTarget(start)).move_to(JointTarget(goal))
        return composer.plan(robot, program)

    return limits, plan
