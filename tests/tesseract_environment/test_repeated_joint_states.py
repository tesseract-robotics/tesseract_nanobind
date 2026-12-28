"""Identical logical joint states must give identical link poses and Jacobians."""

from collections.abc import Callable

import numpy as np

from tesseract_robotics.environment import Environment

from . import test_tesseract_environment as cases

_fresh_env: Callable[[], Environment] = cases._fresh_env

# Three distinct backing rows. Only the first row is exposed to the consumer.
Q_RAD = np.linspace(0.0, 1.0, 3 * len(cases._IIWA_JOINTS)).reshape(3, -1)
REPEATED_RAD = np.broadcast_to(Q_RAD[:1], Q_RAD.shape)


def test_environment_repeats_requested_state() -> None:
    env = _fresh_env()
    pose = env.getState(cases._IIWA_JOINTS, Q_RAD[0]).link_transforms["tool0"].matrix
    states = env.link_transforms_batch(cases._IIWA_JOINTS, REPEATED_RAD, ["tool0"])
    expected = np.broadcast_to(pose, (len(Q_RAD), 1, 4, 4))
    np.testing.assert_array_equal(states, expected, strict=True)


def test_group_repeats_requested_state() -> None:
    group = _fresh_env().getJointGroup("manipulator")
    pose = group.calcFwdKin(Q_RAD[0])["tool0"].matrix
    states = group.calcFwdKin_each(REPEATED_RAD, ["tool0"])
    expected = np.broadcast_to(pose, (len(Q_RAD), 1, 4, 4))
    np.testing.assert_array_equal(states, expected, strict=True)


def test_group_repeats_requested_jacobian() -> None:
    group = _fresh_env().getJointGroup("manipulator")
    jacobian = group.calcJacobian(Q_RAD[0], "tool0")
    expected = np.broadcast_to(jacobian, (len(Q_RAD), *jacobian.shape))
    np.testing.assert_array_equal(
        group.calcJacobian_each(REPEATED_RAD, "tool0"), expected, strict=True
    )
