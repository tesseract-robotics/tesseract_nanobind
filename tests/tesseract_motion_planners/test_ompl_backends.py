"""OMPL plans the same problem on every collision backend (#485).

The problem is upstream's freespace OMPL example: a KUKA iiwa swings joint_a1 from -0.4 to 0.4 rad
past a sphere. Without collision checking OMPL's simplified path is the straight joint line, which
puts link_7 into the sphere, so a path that clears it was steered by the environment's active
manager.

`OMPLRealVectorMoveProfile` reads the evaluator type of its `collision_check_config`
(tesseract_planning motion_planners/ompl/src/profile/ompl_real_vector_move_profile.cpp,
`createCollisionStateValidator` and `createMotionValidator`):

- `DISCRETE` and `LVS_DISCRETE` build the same checkers: a `StateCollisionValidator` on the
  active discrete manager, called by OMPL's `DiscreteMotionValidator` at every longest valid
  segment.
- `CONTINUOUS` and `LVS_CONTINUOUS` build the same checker: a `ContinuousMotionValidator` that
  casts each longest valid segment on the active continuous manager. No state is checked on the
  discrete manager while planning.

Whatever the type, the start and goal states are checked on the active discrete manager
(`createSimpleSetup`); in the continuous cases that is the environment's default one.

No assertion depends on OMPL's random stream: `RNG_setSeed` only takes effect before a process
draws its first sample, which an xdist worker has done by the time these tests run, and the
control path is the straight line whatever the stream.
"""

import numpy as np
import pytest

from tesseract_robotics.collision import (
    CollisionCheckConfig,
    CollisionEvaluatorType,
    ContactRequest,
    ContactTestType,
)
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.environment import checkTrajectory
from tesseract_robotics.motion_planners_ompl import (
    OMPLRealVectorMoveProfile,
    RRTConnectConfigurator,
)
from tesseract_robotics.planning import MotionProgram, StateTarget, TaskComposer
from tesseract_robotics.planning.profiles.names import OMPL_DEFAULT_NAMESPACE
from tesseract_robotics.planning.profiles.ompl import OMPL_CONTACT_MARGIN_M

from ..contact_manager_backends import EVALUATOR_MANAGERS, activate_manager, evaluator_cases
from ..planning_validity import COLLISION_CHECK_RESOLUTION_RAD, JointGoal, assert_trajectory_valid
from .ompl_helpers import JOINT_END, JOINT_START, PROFILE, sphere_scene

pytestmark = pytest.mark.ompl

GROUP = "manipulator"
PIPELINE = "OMPLPipeline"
OBSTACLE = "sphere_attached"
# The link the straight joint line puts into the sphere.
COLLIDING_LINK = "link_7"
# The task of the pipeline that checks the planned path on the active discrete manager.
CONTACT_CHECK_TASK = "DiscreteContactCheckTask"

# s; wall-clock cap of one solve. RRTConnect finds its first path in about 0.3 s on every
# manager (measured on macOS arm64); the cap only bounds a slow runner.
PLANNING_TIME_S = 5.0


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    """One composer for the module: each `from_config()` loads the task plugins again."""
    return TaskComposer.from_config()


def _program(joint_names: list[str]) -> MotionProgram:
    return (
        MotionProgram(GROUP, tcp_frame="tool0", working_frame="base_link", profile=PROFILE)
        .set_joint_names(joint_names)
        .move_to(StateTarget(JOINT_START, names=joint_names, profile=PROFILE))
        .move_to(StateTarget(JOINT_END, names=joint_names, profile=PROFILE))
    )


def _profiles(evaluator: CollisionEvaluatorType) -> ProfileDictionary:
    """One RRTConnect that stops at its first path and simplifies it, checking with `evaluator`.

    Simplifying makes the control deterministic: with every motion valid, OMPL's shortcutting
    reduces any path to the straight line from start to goal.
    """
    profile = OMPLRealVectorMoveProfile()
    profile.solver_config.planners = [RRTConnectConfigurator()]
    profile.solver_config.planning_time = PLANNING_TIME_S
    profile.solver_config.optimize = False
    profile.solver_config.max_solutions = 1
    profile.solver_config.simplify = True
    profile.contact_manager_config.default_margin = OMPL_CONTACT_MARGIN_M
    profile.collision_check_config.type = evaluator
    profiles = ProfileDictionary()
    profiles.addProfile(OMPL_DEFAULT_NAMESPACE, PROFILE, profile)
    return profiles


@pytest.mark.parametrize(("evaluator", "manager_name"), evaluator_cases(*EVALUATOR_MANAGERS))
def test_plan_clears_the_sphere(composer, evaluator, manager_name):
    robot, joint_names = sphere_scene()
    manager = activate_manager(robot.env, manager_name)

    result = composer.plan(
        robot, _program(joint_names), pipeline=PIPELINE, profiles=_profiles(evaluator)
    )

    assert_trajectory_valid(robot, result, JointGoal(JOINT_END), group=GROUP)
    # The manager that steered the solve finds no contact either, with the solve's evaluator.
    check = CollisionCheckConfig()
    check.type = evaluator
    check.longest_valid_segment_length = COLLISION_CHECK_RESOLUTION_RAD
    check.contact_request = ContactRequest(ContactTestType.FIRST)
    positions = np.array([point.positions for point in result.trajectory])
    contacts, _ = checkTrajectory(manager, robot.env.getJointGroup(GROUP), positions, check)
    assert not contacts, contacts.condensedSummary()


def test_without_collision_checking_the_plan_hits_the_sphere(composer, discrete_manager_name):
    """The control: the collision check is what clears the sphere.

    The pipeline checks the planned path on the active discrete manager, so every discrete
    manager has to find the contact.
    """
    robot, joint_names = sphere_scene()
    activate_manager(robot.env, discrete_manager_name)

    result = composer.plan(
        robot,
        _program(joint_names),
        pipeline=PIPELINE,
        profiles=_profiles(CollisionEvaluatorType.NONE),
    )

    assert not result.successful
    assert CONTACT_CHECK_TASK in result.message
    assert COLLIDING_LINK in result.message
    assert OBSTACLE in result.message
