"""A signed distance field in an environment that declares a cast manager (#496).

An `Environment` populates every contact manager its plugin config declares, so whether a field
link can be added depends on the continuous managers there. Bullet's cast managers take convex
shapes only and refuse the field; `CoalCastBVHManager` checks a static field against swept convex
shapes (tesseract_collision_coal#47). The scene is sdf_collision_example's: a bored ball as a
static field, and a probe sphere on a prismatic joint along x.
"""

import numpy as np
import pytest
import yaml

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import (
    CollisionCheckConfig,
    CollisionEvaluatorType,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
)
from tesseract_robotics.common import CollisionMarginData
from tesseract_robotics.environment import checkTrajectory
from tesseract_robotics.examples.sdf_collision_example import (
    BALL_RADIUS,
    PROBE_RADIUS,
    attach_link,
    build_field,
    build_robot,
)
from tesseract_robotics.geometry import Sphere

from ..contact_manager_backends import (
    COAL_CAST_BVH,
    DISCRETE_MANAGERS,
    FACTORY_LIBRARIES,
    activate_manager,
    factory_class,
)

STOCK_PLUGINS = get_tesseract_support_path() / "urdf" / "contact_manager_plugins.yaml"
GROUP = "manipulator"
JOINT = "probe_x"
FIELD_LINK = "bored_ball"
# [m] Contact margin of every check.
MARGIN = 0.1
# [m] Probe positions on x: centre 0.22 puts the probe 0.08 m into the ball's shell; 0.6 leaves
# 0.3 m between the surfaces, three margins. Both are far beyond the field's error bound.
INSIDE_X_M = 0.22
CLEAR_X_M = 0.6
INSIDE_GAP_M = INSIDE_X_M - BALL_RADIUS - PROBE_RADIUS
# [m] Bound on a field's distance: upstream's for a sampled sphere field
# (tesseract/collision/test/collision_signed_distance_field_unit.cpp:116). This field's grid is
# finer (11 mm), so the bound is loose for it.
FIELD_DISTANCE_TOL_M = 0.02
# [m] Probe sweeps of the continuous check: across the whole ball along x, and clear of it (the
# joint's upper limit is 1.0 m).
THROUGH_SWEEP_M = (0.6, -0.6)
CLEAR_SWEEP_M = (0.6, 0.9)
# [m] Collision-check resolution of the joint path.
SEGMENT_LENGTH_M = 0.01


def _coal_cast_only_plugins() -> str:
    """Every discrete manager of the matrix, and `CoalCastBVHManager` as the only cast manager."""

    def plugins(names):
        return {
            "default": names[0],
            "plugins": {name: {"class": factory_class(name)} for name in names},
        }

    return yaml.safe_dump(
        {
            "contact_manager_plugins": {
                "search_libraries": list(FACTORY_LIBRARIES),
                "discrete_plugins": plugins(DISCRETE_MANAGERS),
                "continuous_plugins": plugins((COAL_CAST_BVH,)),
            }
        }
    )


def _robot_with_field(directory, plugins):
    robot = build_robot(directory, plugins)
    attach_link(robot, FIELD_LINK, build_field(), collision=True)
    return robot


def test_bullet_cast_managers_refuse_the_field(tmp_path):
    """The stock config declares Bullet's cast managers: adding the field link raises."""
    robot = build_robot(tmp_path, STOCK_PLUGINS.read_text(encoding="utf-8"))
    with pytest.raises(RuntimeError, match="convex shapes"):
        attach_link(robot, FIELD_LINK, build_field(), collision=True)


@pytest.fixture
def coal_cast_robot(tmp_path):
    """The probe cell with the field, under a config whose only cast manager is Coal's."""
    return _robot_with_field(tmp_path, _coal_cast_only_plugins())


def _discrete_distances(robot, manager, x):
    robot.set_joints({JOINT: x})
    manager.setActiveCollisionObjects(["probe"])
    manager.setCollisionMarginData(CollisionMarginData(MARGIN))
    manager.setCollisionObjectsTransform(robot.env.getState().link_transforms)
    result = ContactResultMap()
    manager.contactTest(result, ContactRequest(ContactTestType.CLOSEST))
    return [contact.distance for contact in result.flattenCopyResults()]


@pytest.mark.parametrize("manager_name", DISCRETE_MANAGERS)
def test_discrete_managers_see_the_static_field(coal_cast_robot, manager_name):
    """Inside the shell every discrete manager reports the penetration; clear of it, nothing."""
    manager = activate_manager(coal_cast_robot.env, manager_name)
    (inside,) = _discrete_distances(coal_cast_robot, manager, INSIDE_X_M)
    assert abs(inside - INSIDE_GAP_M) <= FIELD_DISTANCE_TOL_M, inside
    assert _discrete_distances(coal_cast_robot, manager, CLEAR_X_M) == []


def _cast_contacts(robot, sweep):
    manager = activate_manager(robot.env, COAL_CAST_BVH)
    manager.setCollisionMarginData(CollisionMarginData(MARGIN))
    check = CollisionCheckConfig()
    check.type = CollisionEvaluatorType.CONTINUOUS
    check.longest_valid_segment_length = SEGMENT_LENGTH_M
    check.contact_request = ContactRequest(ContactTestType.FIRST)
    path = np.array([[sweep[0]], [sweep[1]]])
    contacts, _ = checkTrajectory(manager, robot.env.getJointGroup(GROUP), path, check)
    return contacts


def test_coal_cast_manager_sees_the_static_field(coal_cast_robot):
    """A probe swept through the static field collides; one swept clear of it does not."""
    assert _cast_contacts(coal_cast_robot, THROUGH_SWEEP_M), "the sweep crosses the ball"
    assert not _cast_contacts(coal_cast_robot, CLEAR_SWEEP_M)


def test_coal_cast_control_with_a_solid_ball(tmp_path):
    """The control: with a solid ball in the field's place, the same sweeps give the same answer."""
    robot = build_robot(tmp_path, _coal_cast_only_plugins())
    attach_link(robot, FIELD_LINK, Sphere(BALL_RADIUS), collision=True)
    assert _cast_contacts(robot, THROUGH_SWEEP_M), "the sweep crosses the ball"
    assert not _cast_contacts(robot, CLEAR_SWEEP_M)
