"""TrajOptIfopt plans the same problem on every collision backend (#485).

The problem is upstream's freespace example: a KUKA iiwa swings joint_a1 from -0.4 to 0.4 rad
past a sphere. The planner's seed is the straight joint line, which puts link_7 into the sphere,
and without collision terms nothing moves the plan off it. A plan that clears the sphere was
steered by the distances of the environment's active manager.

The composite profile's collision terms honour all four evaluator types
(tesseract_planning motion_planners/trajopt_ifopt/src/trajopt_ifopt_utils.cpp,
`createCollisionConstraints`; trajopt trajopt_ifopt/src/constraints/collision/
discrete_collision_evaluators.cpp and continuous_collision_evaluators.cpp):

- `DISCRETE`: `SingleTimestepCollisionEvaluator`, on the active discrete manager.
- `LVS_DISCRETE`: `LVSDiscreteCollisionEvaluator`, on the active discrete manager.
- `CONTINUOUS` and `LVS_CONTINUOUS`: `LVSContinuousCollisionEvaluator`, on the active continuous
  manager; `CONTINUOUS` casts each segment once, `LVS_CONTINUOUS` splits it at the longest valid
  segment length.

That is the pairing `EVALUATOR_MANAGERS` holds, as for TrajOpt.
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
from tesseract_robotics.motion_planners_trajopt_ifopt import TrajOptIfoptDefaultCompositeProfile
from tesseract_robotics.planning import MotionProgram, StateTarget, TaskComposer
from tesseract_robotics.planning.profiles.names import TRAJOPT_IFOPT_DEFAULT_NAMESPACE
from tesseract_robotics.planning.profiles.trajopt import register_trajopt_ifopt

from ..contact_manager_backends import EVALUATOR_MANAGERS, activate_manager, evaluator_cases
from ..planning_validity import COLLISION_CHECK_RESOLUTION_RAD, JointGoal, assert_trajectory_valid
from .ompl_helpers import JOINT_END, JOINT_START, PROFILE, sphere_scene

GROUP = "manipulator"
PIPELINE = "TrajOptIfoptPipeline"
OBSTACLE = "sphere_attached"
# The link the straight joint line puts into the sphere.
COLLIDING_LINK = "link_7"
# The task of the pipeline that checks the planned path on the active discrete manager.
CONTACT_CHECK_TASK = "DiscreteContactCheckTask"

# m; clearance both collision terms drive toward. The profile's default is no margin, which
# leaves the plan on the zero-distance boundary; 10 mm is the margin of the C++
# glass_upright_example's TrajOptCollisionConfig(0.01, 1).
COLLISION_MARGIN_M = 0.01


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


def _profiles(evaluator: CollisionEvaluatorType | None) -> ProfileDictionary:
    """The default TrajOptIfopt profiles with both collision terms on `evaluator`; None switches
    them off."""
    profiles = ProfileDictionary()
    register_trajopt_ifopt(profiles, [PROFILE])
    composite = profiles.getProfile(
        TrajOptIfoptDefaultCompositeProfile.createKey(), TRAJOPT_IFOPT_DEFAULT_NAMESPACE, PROFILE
    )
    for term in (composite.collision_cost_config, composite.collision_constraint_config):
        if evaluator is None:
            term.enabled = False
        else:
            term.collision_check_config.type = evaluator
            term.contact_manager_config.default_margin = COLLISION_MARGIN_M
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


def test_without_collision_terms_the_plan_hits_the_sphere(composer, discrete_manager_name):
    """The control: the collision terms are what clears the sphere.

    The pipeline checks the planned path on the active discrete manager, so every discrete
    manager has to find the contact.
    """
    robot, joint_names = sphere_scene()
    activate_manager(robot.env, discrete_manager_name)

    result = composer.plan(
        robot, _program(joint_names), pipeline=PIPELINE, profiles=_profiles(None)
    )

    assert not result.successful
    assert CONTACT_CHECK_TASK in result.message
    assert COLLIDING_LINK in result.message
    assert OBSTACLE in result.message
