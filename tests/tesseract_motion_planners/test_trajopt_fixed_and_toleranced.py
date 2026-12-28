"""Fixed endpoints in TrajOpt and toleranced waypoints in TrajOpt IFOPT."""

import numpy as np
import pytest

from tesseract_robotics import command_language as cl
from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics import motion_planners_trajopt as trajopt
from tesseract_robotics.collision import (
    CollisionCheckConfig,
    CollisionCheckExitType,
    CollisionEvaluatorType,
)
from tesseract_robotics.common import GeneralResourceLocator, ManipulatorInfo
from tesseract_robotics.environment import Environment, checkTrajectory
from tesseract_robotics.motion_planners import PlannerRequest
from tesseract_robotics.motion_planners_trajopt_ifopt import TrajOptIfoptDefaultMoveProfile
from tesseract_robotics.trajopt_ifopt import TrajOptCollisionConfig

from ..contact_manager_backends import activate_manager
from ..trajopt_ifopt.scenes import BOX_SIZE, TWO_BOXES_SRDF, TWO_BOXES_URDF
from .planned_result import planning_result


@pytest.fixture
def slider():
    srdf = TWO_BOXES_SRDF.replace(
        "</robot>", '<group name="slider"><joint name="slider_joint"/></group></robot>'
    )
    env = Environment()
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    assert env.init(TWO_BOXES_URDF, srdf, locator)
    return env, ManipulatorInfo("slider", "base_link", "slider_link")


def _move(wp):
    move = cl.MoveInstruction(cl.JointWaypointPoly(wp), cl.MoveInstructionType.FREESPACE)
    return cl.MoveInstructionPoly(move)


@pytest.mark.parametrize(
    ("start", "end", "violations"), [(0.005, 0.055, [0]), (0.055, 0.005, [2]), (0.015, 0.055, [])]
)
def test_discrete_fixed_endpoint_clearance(slider, discrete_manager_name, start, end, violations):
    env, mi = slider
    manager = activate_manager(env, discrete_manager_name)
    margin = 0.010
    program = cl.CompositeInstruction("DEFAULT", mi)
    for i, gap in enumerate(np.linspace(start, end, 3)):
        wp = cl.JointWaypoint(["slider_joint"], np.array([BOX_SIZE + gap]), is_constrained=i != 1)
        program.push_back(_move(wp))

    composite = trajopt.TrajOptDefaultCompositeProfile()
    composite.smooth_accelerations = composite.smooth_jerks = False
    composite.collision_cost_config.enabled = False
    composite.collision_constraint_config = TrajOptCollisionConfig(
        margin, 1.0, type=CollisionEvaluatorType.DISCRETE
    )
    profiles = cl.ProfileDictionary()
    profiles.addProfile("TrajOpt", "DEFAULT", trajopt.TrajOptDefaultMoveProfile())
    profiles.addProfile("TrajOpt", "DEFAULT", composite)
    profiles.addProfile("TrajOpt", "DEFAULT", trajopt.TrajOptPIQPSolverProfile())
    request = PlannerRequest()
    request.env = env
    request.instructions = program
    request.profiles = profiles
    response = trajopt.TrajOptMotionPlanner("TrajOpt").solve(request)
    assert response.successful, response.message

    path = np.array([p.positions for p in planning_result(response).trajectory])
    gaps = path[:, 0] - BOX_SIZE
    assert np.all(gaps > 0)
    assert np.flatnonzero(gaps < margin).tolist() == violations
    manager.setDefaultCollisionMargin(margin)
    check = CollisionCheckConfig(exit_condition=CollisionCheckExitType.ALL)
    _, rows = checkTrajectory(manager, env.getJointGroup("slider"), path, check)
    assert len(rows) == len(path) == 3
    assert [i for i, row in enumerate(rows) if row.count()] == violations
    for i in violations:
        assert 0 < rows[i].flattenCopyResults()[0].distance < margin


@pytest.mark.parametrize(("override", "width"), [(False, 0.125), (True, 0.03125)])
def test_ifopt_cost_override_preserves_constraint(slider, override, width):
    env, mi = slider
    band = np.array([0.125])
    wp = cl.JointWaypoint(["slider_joint"], np.array([0.5]), -band, band)
    profile = TrajOptIfoptDefaultMoveProfile()
    cost = profile.joint_cost_config
    cost.enabled = True
    cost.use_tolerance_override = override
    cost.lower_tolerance = np.array([-0.03125])
    cost.upper_tolerance = np.array([0.03125])
    info = profile.create(_move(wp), mi, env, 0)
    assert not info.fixed
    (soft,) = info.term_infos.squared_costs
    (hard,) = info.term_infos.constraints

    def bounds(term):
        return [(b.getLower(), b.getUpper()) for b in term.getBounds()]

    assert bounds(soft) == [(0.5 - width, np.inf), (-np.inf, 0.5 + width)]
    assert bounds(hard) == [(0.375, np.inf), (-np.inf, 0.625)]
