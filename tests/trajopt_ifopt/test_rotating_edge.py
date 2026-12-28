"""The signed cast distance depends on where the witness loads the rotating edge."""

import numpy as np
import pytest

from tesseract_robotics import collision as tc
from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics.common import GeneralResourceLocator, Isometry3d
from tesseract_robotics.environment import Environment
from tesseract_robotics.geometry import ConvexMesh

GJK_TOL = 1e-6  # coal::GJK_DEFAULT_TOLERANCE, with a 1 m lever.
MARGIN = 0.25
FACES = [3, 1, 2, 3, 3, 0, 3, 2, 3, 0, 1, 3, 3, 0, 2, 1]
URDF = """<robot name="sweep" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="false">
  <link name="obstacle"/><link name="arm"/>
  <joint name="pivot" type="revolute">
    <parent link="obstacle"/><child link="arm"/><axis xyz="0 1 0"/>
    <limit lower="-2" upper="2" effort="1" velocity="1"/>
  </joint>
</robot>"""


@pytest.mark.parametrize("reverse_first", [False, True], ids=["forward", "reverse"])
@pytest.mark.parametrize("z", [0.25, 0.0, -0.25])
def test_rotating_edge_retains_witness_lever_arm(
    continuous_manager, z: float, reverse_first: bool
) -> None:
    locator = GeneralResourceLocator()
    env = Environment()
    assert env.init(URDF, locator)
    group = env.getJointGroup("sweep", ["pivot"])
    manager = continuous_manager

    start = Isometry3d.Identity()
    end = Isometry3d([[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 0, 1]])
    arm = ConvexMesh([(1, 0, -0.75), (1, 0, 0.75), (0, 2, 1), (0, 0, 0)], FACES)
    obstacle = ConvexMesh([(1.125, 1, z), (1.5, 1, z), (1.5, 1.25, z), (1.5, 1, z + 0.25)], FACES)
    assert manager.addCollisionObject("arm", 0, [arm], [start])
    assert manager.addCollisionObject("obstacle", 0, [obstacle], [start])
    manager.setActiveCollisionObjects(["arm"])
    manager.setDefaultCollisionMargin(MARGIN)

    # At y=1 the edge carries half the load at local z=2*z. Since dx/dq is world z,
    # the gap derivatives at the two poses are -z and zero, in either sweep direction.
    edge = (start, [0.0], -z)
    tip = (end, [np.pi / 2], 0.0)
    # Each direction runs once with a fresh pair and once after the opposite sweep.
    for reverse in (reverse_first, not reverse_first):
        (p0, q0, d0), (p1, q1, d1) = (tip, edge) if reverse else (edge, tip)
        manager.setCollisionObjectsTransform("arm", p0, p1)
        contacts = tc.ContactResultMap()
        manager.contactTest(contacts, tc.ContactRequest(tc.ContactTestType.ALL))
        (contact,) = contacts.flattenCopyResults()
        slot = [link.name() for link in contact.link_ids].index("arm")
        assert contact.distance == pytest.approx(0.125, rel=0, abs=GJK_TOL)
        assert contact.cc_type[slot] == tc.ContinuousCollisionType.CCType_Between
        assert contact.cc_time[slot] == pytest.approx(0.5, rel=0, abs=GJK_TOL)
        assert np.linalg.norm(contact.nearest_points[slot] - (1, 1, z)) <= GJK_TOL

        result = ti.getGradient(q0, q1, contact, MARGIN, 0.0, group)
        g0, g1 = result.gradients[slot], result.cc_gradients[slot]
        assert g0.has_gradient and g1.has_gradient
        assert g0.scale * g0.gradient[0] == pytest.approx(d0, rel=0, abs=GJK_TOL)
        assert g1.scale * g1.gradient[0] == pytest.approx(d1, rel=0, abs=GJK_TOL)
