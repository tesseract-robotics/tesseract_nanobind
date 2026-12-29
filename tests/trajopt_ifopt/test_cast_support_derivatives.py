"""Check a rotating, offset collision shape using independently derived distances."""

from math import atan2, pi

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics.collision import CollisionEvaluatorType
from tesseract_robotics.common import GeneralResourceLocator, LinkIdPair
from tesseract_robotics.environment import Environment

from ..contact_manager_backends import activate_manager

URDF = f"""
<robot name="rotor" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">
  <link name="stop"><collision><origin xyz="4 0.6 0"/>
    <geometry><sphere radius="0.5"/></geometry></collision></link>
  <link name="box"><collision><origin xyz="1 0 0" rpy="0 0 {pi / 2}"/>
    <geometry><box size="6 2 3"/></geometry></collision></link>
  <joint name="turn" type="revolute">
    <parent link="stop"/><child link="box"/><axis xyz="0 0 1"/>
    <limit effort="1" velocity="1" lower="-3" upper="3"/>
  </joint>
</robot>
"""
SRDF = """
<robot name="rotor">
  <contact_managers_plugin_config filename="package://tesseract/support/urdf/contact_manager_plugins.yaml"/>
</robot>
"""

ANGLE_RAD = atan2(3, 4)
MARGIN_M = 0.2
# Resolve the 0.1 m gap and the smaller 0.1 m/rad derivative to one part in a thousand.
GAP_TOL_M = 0.1 / 1000
SLOPE_TOL_M_RAD = 0.1 / 1000


@pytest.mark.parametrize("reverse", [False, True])
def test_rotating_box_supports(continuous_manager_name: str, reverse: bool) -> None:
    env = Environment()
    assert env.init(URDF, SRDF, GeneralResourceLocator(paths=[get_tesseract_resource_path()]))
    activate_manager(env, continuous_manager_name)
    group = env.getJointGroup("rotor", ["turn"])
    cfg = ti.TrajOptCollisionConfig(MARGIN_M, 1)
    cfg.collision_check_config.type = CollisionEvaluatorType.LVS_CONTINUOUS
    # Three casts, with enough slack to avoid rounding up at the threshold.
    cfg.collision_check_config.longest_valid_segment_length = 2.25 * ANGLE_RAD
    evaluator = ti.LVSContinuousCollisionEvaluator(group, env, cfg)
    start = np.array([(3 if reverse else -3) * ANGLE_RAD])
    end = -start
    count = evaluator.getCastCount(start, end)
    assert count == 3
    data = evaluator.calcCollisionData(start, end, False, False, 8)
    contacts = data.contact_results_map.getContainer()[LinkIdPair("box", "stop")]
    # The middle cast joins world points (3.4, ±1.2, 0). The sphere projects
    # a quarter of the way along this edge, leaving 4 - 3.4 - 0.5 metres.
    middle = [c for c in contacts if any(1 / 3 < t < 2 / 3 for t in c.cc_time)]
    assert len(middle) == 1
    contact = middle[0]
    assert contact.distance == pytest.approx(0.1, abs=GAP_TOL_M)
    result = ti.getGradient(start, end, contact, MARGIN_M, 0.0, group, cast_count=count)
    # Derivative of the gap for a rotation about Z is y at each vertex.
    # Local weights give (0.75 * 1.2, 0.25 * -1.2). The joint positions
    # at those vertices are one third and two thirds along the full segment.
    expected = [0.5, 0.1]
    if reverse:
        expected.reverse()
    slot = list(contact.link_ids).index("box")
    actual = []
    for block in (result.gradients, result.cc_gradients):
        assert block[slot].has_gradient
        actual.append(block[slot].scale * block[slot].gradient[0])
    np.testing.assert_allclose(actual, expected, rtol=0, atol=SLOPE_TOL_M_RAD)

    # A saved cast must survive reuse of the contact. In the box link frame,
    # its two supports are opposite ends of the x=2 m face. Each backend can
    # choose a different height on the vertical edge.
    saved = contact.cc_supports[slot]
    assert saved is not None
    assert contact.cc_supports[1 - slot] is None
    assert contact.cc_supports[slot] == saved
    assert contact.cc_supports[slot] is not saved
    with pytest.raises(AttributeError):
        setattr(saved, "start_time", 0.0)
    with pytest.raises(AttributeError):
        setattr(contact, "cc_supports", [None, None])
    contact.clear()
    assert contact.cc_supports == [None, None]
    start_local = saved.start_local
    end_local = saved.end_local
    assert not start_local.flags.writeable
    assert not end_local.flags.writeable
    assert (saved.start_time, saved.end_time) == pytest.approx((1 / 3, 2 / 3))
    del saved
    # The arrays keep the snapshot alive after the last Python name is gone.
    start_y_m = -3 if reverse else 3
    np.testing.assert_allclose(start_local[:2], [2, start_y_m], rtol=0, atol=GAP_TOL_M)
    np.testing.assert_allclose(end_local[:2], [2, -start_y_m], rtol=0, atol=GAP_TOL_M)
