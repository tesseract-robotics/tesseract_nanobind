"""CartPosConstraint with its source frame in one state and its target frame in another."""

import numpy as np
import pytest

from tesseract_robotics import trajopt_ifopt as ti
from tesseract_robotics.common import Isometry3d

from .scenes import load_iiwa

IDENTITY = Isometry3d.Identity()
SOURCE, TARGET = "tool0", "link_4"  # both move, so each state counts
# [m] double-precision FK over a 1.3 m arm
FK_TOL = 1e-9
# [m or rad per rad] forward differences with trajopt's 1e-8 step
JACOBIAN_TOL = 1e-5
BOUNDS = [ti.Bounds(0.0, 0.0)] * 6


@pytest.fixture
def scene():
    iiwa = load_iiwa()
    n = len(iiwa.joint_names)
    q = [np.linspace(0.1, 0.4, n), np.linspace(-0.3, 0.5, n)]
    nodes = iiwa.nodes(*q)
    # the environment is returned to outlive its kinematic group
    return iiwa.env, iiwa.manip, nodes, [node.getVar("joints") for node in nodes.getNodes()], q


def _two_state(scene, **kwargs) -> ti.CartPosConstraint:
    _, manip, _, (a, b), _ = scene
    return ti.CartPosConstraint(a, b, manip, SOURCE, TARGET, IDENTITY, IDENTITY, **kwargs)


def _position_error(manip, q_source, q_target) -> np.ndarray:
    """The source's origin in the target's frame, each at its own state."""
    source = manip.calcFwdKin(q_source)[SOURCE].matrix
    target = manip.calcFwdKin(q_target)[TARGET].matrix
    return (np.linalg.inv(target) @ source)[:3, 3]


def test_values_take_each_frame_from_its_own_state(scene):
    _, manip, _, _, q = scene
    constraint = _two_state(scene)
    expected = _position_error(manip, q[0], q[1])
    np.testing.assert_allclose(constraint.getValues()[:3], expected, atol=FK_TOL)
    np.testing.assert_allclose(constraint.calcValues(q[0], q[1])[:3], expected, atol=FK_TOL)
    swapped = constraint.calcValues(source_vals=q[1], target_vals=q[0])[:3]
    np.testing.assert_allclose(swapped, _position_error(manip, q[1], q[0]), atol=FK_TOL)
    assert np.abs(swapped - expected).max() > 0.01


def test_jacobian_depends_on_both_states(scene):
    _, _, nodes, _, q = scene
    constraint = _two_state(scene)
    constraint.linkWithVariables(nodes)
    jacobian = constraint.getJacobian().toarray()
    n = len(q[0])
    step = 1e-6
    for column in range(2 * n):
        x = np.concatenate(q)
        x[column] += step
        numeric = (constraint.calcValues(x[:n], x[n:]) - constraint.calcValues(*q)) / step
        np.testing.assert_allclose(jacobian[:, column], numeric, atol=JACOBIAN_TOL)
    assert np.abs(jacobian[:, :n]).max() > 0.1
    assert np.abs(jacobian[:, n:]).max() > 0.1


def test_coefficients_and_bounds_form_drops_free_axes(scene):
    _, manip, _, (a, b), _ = scene
    constraint = ti.CartPosConstraint(
        a, b, np.array([1.0, 1.0, 1.0, 0.0, 0.0, 0.0]), BOUNDS, manip, SOURCE, TARGET,
        IDENTITY, IDENTITY, name="relative",
    )  # fmt: skip
    assert constraint.getRows() == 3
    assert constraint.getName() == "relative"


def test_one_state_constraint_refuses_two_states(scene):
    _, manip, _, (a, _), q = scene
    constraint = ti.CartPosConstraint(a, manip, SOURCE, "base_link", IDENTITY, IDENTITY)
    with pytest.raises(ti.NotTwoStateConstraintError, match="one state"):
        constraint.calcValues(q[0], q[1])


def test_wrong_number_of_joint_values_raises(scene):
    _, _, _, _, q = scene
    with pytest.raises(ti.JointValuesSizeError, match="7 joints"):
        _two_state(scene).calcValues(q[0], q[1][:3])


def test_link_refuses_a_set_without_the_target_state(scene):
    _, manip, _, (a, _), q = scene
    stray = ti.Var(0, "stray", [f"j{i}" for i in range(len(q[0]))], q[0], BOUNDS[:1] * len(q[0]))
    constraint = ti.CartPosConstraint(a, stray, manip, SOURCE, TARGET, IDENTITY, IDENTITY)
    _, _, nodes, _, _ = scene
    with pytest.raises(ti.VarNotInVariableSetError):
        constraint.linkWithVariables(nodes)
