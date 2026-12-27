"""A sphere on a revolute joint can swing outside its endpoint cast (#582).

A static sphere sits on the outward radius at the middle of the swing. Only the moving
sphere and this obstacle have collision geometry. FCL participates in the discrete checks
and has no cast manager.
"""

from __future__ import annotations

from math import ceil, cos, hypot, sin
from typing import NewType

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import (
    CollisionCheckConfig,
    CollisionCheckExitType,
    CollisionEvaluatorType,
    ContactRequest,
    ContactTestType,
)
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.environment import Environment, checkTrajectory
from tesseract_robotics.planning import Robot
from tesseract_robotics.planning.collision import Metres

from ..contact_manager_backends import activate_manager

Radians = NewType("Radians", float)
RADIUS = Metres(0.020)
HALF_SWING = Radians(0.045)
# One cast across the entire swing versus 18 casts with a boundary at the midpoint.
COARSE_STEP = Radians(0.1)
FINE_STEP = Radians(0.005)
# The same distance budget as test_cast_backends_agree for analytic sphere sweeps.
# The largest depth error here was 1e-11 m on macOS arm64, a thousandth of this tolerance.
DISTANCE_TOL = Metres(1e-8)

# Vary the lever at fixed overlap, then vary the gap at fixed lever. Negative means overlap.
SWINGS = pytest.mark.parametrize(
    ("lever", "gap"),
    [
        (Metres(0.25), Metres(-0.0005)),
        (Metres(1.0), Metres(-0.0005)),
        (Metres(2.0), Metres(-0.0005)),
        (Metres(1.0), Metres(-0.0015)),
        (Metres(1.0), Metres(0.0005)),
    ],
)

SRDF = """<robot name="arc">
  <group name="swing"><joint name="pivot"/></group>
  <contact_managers_plugin_config filename="package://tesseract/support/urdf/contact_manager_plugins.yaml"/>
</robot>"""


def _arm(lever: Metres, gap: Metres) -> Robot:
    stop_x = lever + 2 * RADIUS + gap
    urdf = f"""<robot name="arc" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">
  <link name="world"/><link name="arm"/>
  <link name="ball"><collision><geometry><sphere radius="{RADIUS}"/></geometry></collision></link>
  <link name="stop"><collision><geometry><sphere radius="{RADIUS}"/></geometry></collision></link>
  <joint name="pivot" type="revolute">
    <parent link="world"/><child link="arm"/><axis xyz="0 0 1"/>
    <limit lower="-2" upper="2" effort="10" velocity="1"/>
  </joint>
  <joint name="tool" type="fixed">
    <parent link="arm"/><child link="ball"/><origin xyz="{lever} 0 0"/>
  </joint>
  <joint name="fixture" type="fixed">
    <parent link="world"/><child link="stop"/><origin xyz="{stop_x} 0 0"/>
  </joint>
</robot>"""
    env = Environment()
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    assert env.init(urdf, SRDF, locator)
    return Robot.build(env, locator)


@SWINGS
def test_endpoint_and_midpoint_gaps(lever: Metres, gap: Metres, discrete_manager_name: str) -> None:
    robot = _arm(lever, gap)
    activate_manager(robot.env, discrete_manager_name)
    stop_x = lever + 2 * RADIUS + gap
    assert hypot(stop_x - lever * cos(HALF_SWING), lever * sin(HALF_SWING)) > 2 * RADIUS
    assert robot.contacts({"pivot": -HALF_SWING}) == ()
    assert robot.contacts({"pivot": HALF_SWING}) == ()

    midpoint = robot.contacts({"pivot": 0.0})
    if gap > 0:
        assert midpoint == ()
    else:
        (contact,) = midpoint
        assert (contact.link_a, contact.link_b) == ("ball", "stop")
        assert contact.distance == pytest.approx(gap, rel=0, abs=DISTANCE_TOL)


@SWINGS
@pytest.mark.parametrize("step", [COARSE_STEP, FINE_STEP])
def test_cast_against_arc_and_chord(
    lever: Metres, gap: Metres, step: Radians, continuous_manager_name: str
) -> None:
    env = _arm(lever, gap).env
    manager = activate_manager(env, continuous_manager_name)
    config = CollisionCheckConfig()
    config.type = CollisionEvaluatorType.LVS_CONTINUOUS
    config.longest_valid_segment_length = step
    config.contact_request = ContactRequest(ContactTestType.ALL)
    # First contact can be shallower than the midpoint. Collect every subsegment.
    config.exit_condition = CollisionCheckExitType.ALL
    path = np.array([[-HALF_SWING], [HALF_SWING]])
    summary, maps = checkTrajectory(manager, env.getStateSolver(), ["pivot"], path, config)

    # An even subdivision reaches the exact midpoint. For an odd one the central chord
    # sits this far inside the arc. A more accurate backend may detect an overlap there.
    count = ceil(2 * HALF_SWING / step)
    sagitta = lever * (1 - cos(HALF_SWING / count)) if count % 2 else 0.0
    chord_gap = gap + sagitta
    assert sum(step_map.count() for step_map in maps) == summary.numContacts()
    if not summary:
        assert chord_gap > 0
        return

    assert gap < 0
    worst = summary.worstCollision()[0]
    assert {link.name() for link in worst.link_ids} == {"ball", "stop"}
    assert worst.distance < 0
    assert gap - DISTANCE_TOL <= worst.distance <= chord_gap + DISTANCE_TOL
