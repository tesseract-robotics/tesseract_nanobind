"""A cap on collision rows must keep the largest violations (trajopt#663).

Exercise the wheel's complete manager list, including Coal. The native regression
uses a plate on a slide and four fixed pegs. Swapping names and peg depths moves
the active body between contact slots without changing the expected ordered rows.
"""

from itertools import permutations

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning.collision import Metres

from ..contact_manager_backends import activate_manager
from .scenes import TWO_BOXES_SRDF

# Native four-peg fixture. The positive row error is margin plus penetration depth.
DEPTHS = tuple(map(Metres, (0.001, 0.002, 0.004, 0.030)))
MARGIN = Metres(0.005)
PEG_LENGTH = Metres(0.2)
PEG_WIDTH = Metres(0.05)
PITCH = Metres(0.2)
THICKNESS = Metres(0.02)
# Half the smallest difference between penetrations distinguishes the pegs.
ROW_TOLERANCE = Metres(min(np.diff(DEPTHS)) / 2)
EXPECTED = np.array(DEPTHS[::-1]) + MARGIN


def _plate_urdf(plate: str, depths: tuple[Metres, ...]) -> str:
    pegs = []
    for i, depth in enumerate(depths):
        x = (THICKNESS + PEG_LENGTH) / 2 - depth
        y = PITCH * (i - (len(depths) - 1) / 2)
        pegs.append(f"""
            <link name="peg_{i}">
              <collision><geometry>
                <box size="{PEG_LENGTH} {PEG_WIDTH} {PEG_WIDTH}"/>
              </geometry></collision>
            </link>
            <joint name="fix_{i}" type="fixed">
              <parent link="world"/><child link="peg_{i}"/><origin xyz="{x} {y} 0"/>
            </joint>""")
    return f"""
        <robot name="two_boxes" xmlns:tesseract="http://ros.org/wiki/tesseract"
               tesseract:make_convex="false">
          <link name="world"/>
          {"".join(pegs)}
          <link name="{plate}">
            <collision><geometry><box size="{THICKNESS} 1.0 0.3"/></geometry></collision>
          </link>
          <joint name="x" type="prismatic">
            <parent link="world"/><child link="{plate}"/><axis xyz="1 0 0"/>
            <limit effort="1" lower="-1" upper="1" velocity="1"/>
          </joint>
        </robot>"""


@pytest.mark.parametrize("plate", ["a", "b", "c", "plate"])
def test_worst_contacts_survive_row_cap(discrete_manager_name: str, plate: str) -> None:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    for depths in permutations(DEPTHS):
        env = Environment()
        assert env.init(_plate_urdf(plate, depths), TWO_BOXES_SRDF, locator)
        activate_manager(env, discrete_manager_name)
        group = env.getJointGroup("manipulator", ["x"])
        bounds = ti.toBounds(group.getLimits().joint_limits)
        variables = ti.createNodesVariables("arm", ["x"], [np.zeros(1)], bounds)
        position = variables.getNodes()[0].getVar("joints")
        config = ti.TrajOptCollisionConfig(MARGIN, 1.0)
        for cap in range(1, len(depths)):
            evaluator = ti.SingleTimestepCollisionEvaluator(group, env, config)
            constraint = ti.DiscreteCollisionConstraint(evaluator, position, cap)
            constraint.linkWithVariables(variables)
            constraint.update()
            np.testing.assert_allclose(
                constraint.getValues(),
                EXPECTED[:cap],
                rtol=0,
                atol=ROW_TOLERANCE,
                err_msg=f"{plate=}, {depths=}, {cap=}",
            )
