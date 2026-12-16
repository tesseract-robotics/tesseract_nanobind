"""splitJoint expands a planar joint, which the state solver has no form of, into three joints."""

import numpy as np
import pytest

from tesseract_robotics.scene_graph import Joint, JointLimits, JointType
from tesseract_robotics.urdf import splitJoint

REACH_M = 2.0


def _joint(joint_type: JointType) -> Joint:
    joint = Joint("base")
    joint.type = joint_type
    joint.axis = np.array([0.0, 0.0, 1.0])
    joint.parent_link_id = "world"
    joint.child_link_id = "cart"
    joint.limits = JointLimits(-REACH_M, REACH_M, 10.0, 1.0, 1.0, 1.0)
    return joint


def test_planar_joint_becomes_a_chain_of_three():
    split = splitJoint(_joint(JointType.PLANAR))
    assert [joint.getName() for joint in split.joints] == [
        "base_x_planar",
        "base_y_planar",
        "base_yaw_planar",
    ]
    assert [joint.type for joint in split.joints] == [
        JointType.PRISMATIC,
        JointType.PRISMATIC,
        JointType.CONTINUOUS,
    ]
    assert [link.getName() for link in split.links] == ["base_x_planar_link", "base_y_planar_link"]
    assert split.joints[0].parent_link_id.name() == "world"
    assert split.joints[-1].child_link_id.name() == "cart"
    assert split.joints[0].limits.upper == REACH_M


def test_other_joints_come_back_unchanged():
    joint = _joint(JointType.REVOLUTE)
    split = splitJoint(joint)
    assert split.links == []
    assert [j.getName() for j in split.joints] == ["base"]


def test_planar_joint_without_limits_raises():
    joint = Joint("base")
    joint.type = JointType.PLANAR
    with pytest.raises(RuntimeError):
        splitJoint(joint)


def test_none_is_refused():
    with pytest.raises(TypeError):
        splitJoint(None)
