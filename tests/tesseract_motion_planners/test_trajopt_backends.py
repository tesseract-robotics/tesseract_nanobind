"""TrajOpt plans the same problem on every collision backend (#481).

The problem is upstream's glass-upright example: a KUKA iiwa swings its tool past a sphere with
the tool's orientation held. Without TrajOpt's collision terms the planned path puts link_7 into
the sphere, so a plan that clears it was steered by the distances of the environment's active
manager. Each collision evaluator runs on every manager of the kind it takes from the
environment: the discrete evaluators on Bullet, FCL and Coal, the continuous ones on Bullet and
Coal.
"""

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import (
    CollisionCheckConfig,
    CollisionEvaluatorType,
    ContactRequest,
    ContactTestType,
)
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.environment import checkTrajectory
from tesseract_robotics.examples.glass_upright_example import (
    END_JOINTS_RAD,
    SPHERE_RADIUS_M,
    SPHERE_XYZ_M,
    START_JOINTS_RAD,
)
from tesseract_robotics.planning import (
    MotionProgram,
    Pose,
    Robot,
    StateTarget,
    TaskComposer,
    create_obstacle,
    sphere,
)
from tesseract_robotics.planning.profiles.trajopt import (
    TRAJOPT_DEFAULT_NAMESPACE,
    create_trajopt_solver_profile,
    create_trajopt_upright_profile_pair,
)

from ..contact_manager_backends import EVALUATOR_MANAGERS, activate_manager, evaluator_cases
from ..planning_validity import COLLISION_CHECK_RESOLUTION_RAD, JointGoal, assert_trajectory_valid

GROUP = "manipulator"
PROFILE = "UPRIGHT"
PIPELINE = "TrajOptPipeline"
OBSTACLE = "sphere_attached"
# The link the path without collision terms puts into the sphere.
COLLIDING_LINK = "link_7"
# The task of the pipeline that checks the planned path on the active discrete manager.
CONTACT_CHECK_TASK = "DiscreteContactCheckTask"


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    """One composer for the module: each `from_config()` loads the task plugins again."""
    return TaskComposer.from_config()


def _robot() -> Robot:
    robot = Robot.from_tesseract_support(
        "lbr_iiwa_14_r820", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    create_obstacle(
        robot,
        name=OBSTACLE,
        geometry=sphere(SPHERE_RADIUS_M),
        transform=Pose.from_xyz(*SPHERE_XYZ_M),
    )
    robot.set_joints(np.array(START_JOINTS_RAD), joint_names=robot.get_joint_names(GROUP))
    return robot


def _program(robot: Robot) -> MotionProgram:
    names = robot.get_joint_names(GROUP)
    return (
        MotionProgram(GROUP, tcp_frame="tool0", working_frame="base_link", profile=PROFILE)
        .set_joint_names(names)
        .linear_to(StateTarget(np.array(START_JOINTS_RAD), names=names, profile=PROFILE))
        .linear_to(StateTarget(np.array(END_JOINTS_RAD), names=names, profile=PROFILE))
    )


def _profiles(evaluator: CollisionEvaluatorType | None) -> ProfileDictionary:
    """The UPRIGHT profiles with both collision terms on `evaluator`; None switches them off."""
    composite, move = create_trajopt_upright_profile_pair()
    for term in (composite.collision_cost_config, composite.collision_constraint_config):
        if evaluator is None:
            term.enabled = False
        else:
            term.collision_check_config.type = evaluator
    profiles = ProfileDictionary()
    profiles.addProfile(TRAJOPT_DEFAULT_NAMESPACE, PROFILE, composite)
    profiles.addProfile(TRAJOPT_DEFAULT_NAMESPACE, PROFILE, move)
    profiles.addProfile(TRAJOPT_DEFAULT_NAMESPACE, PROFILE, create_trajopt_solver_profile())
    return profiles


@pytest.mark.parametrize(("evaluator", "manager_name"), evaluator_cases(*EVALUATOR_MANAGERS))
def test_plan_clears_the_sphere(composer, evaluator, manager_name):
    robot = _robot()
    manager = activate_manager(robot.env, manager_name)

    result = composer.plan(robot, _program(robot), pipeline=PIPELINE, profiles=_profiles(evaluator))

    assert_trajectory_valid(robot, result, JointGoal(np.array(END_JOINTS_RAD)), group=GROUP)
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
    robot = _robot()
    activate_manager(robot.env, discrete_manager_name)

    result = composer.plan(robot, _program(robot), pipeline=PIPELINE, profiles=_profiles(None))

    assert not result.successful
    assert CONTACT_CHECK_TASK in result.message
    assert COLLIDING_LINK in result.message
    assert OBSTACLE in result.message


def test_standalone_task_rejects_the_contacting_candidate(composer, discrete_manager_name):
    """The terminal task can reject a plan without aborting the task context."""
    robot = _robot()
    activate_manager(robot.env, discrete_manager_name)
    result = composer.plan(robot, _program(robot), pipeline="TrajOptTask", profiles=_profiles(None))

    assert any(i.name == CONTACT_CHECK_TASK and i.return_value == 0 for i in result.task_infos)
    assert not result.successful
    assert not result.trajectory
    assert result.raw_results is None
    assert CONTACT_CHECK_TASK in result.message
    assert COLLIDING_LINK in result.message
    assert OBSTACLE in result.message
