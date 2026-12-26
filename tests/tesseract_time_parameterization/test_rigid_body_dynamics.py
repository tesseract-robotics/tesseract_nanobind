"""RigidBodyDynamics and Payload (tesseract/time_parameterization/toppra/rigid_body_dynamics.h).

The expected torques are the closed form of a pendulum: a link of mass M with its centre of mass at
distance R from a horizontal joint axis, at angle q from the horizontal.
"""

import numpy as np
import numpy.testing as nptest
import pytest
from numpy.typing import NDArray

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.common import GeneralResourceLocator, LinkId
from tesseract_robotics.environment import Environment
from tesseract_robotics.time_parameterization import (
    JointVectorSizeError,
    Payload,
    RigidBodyDynamics,
)

G = 9.81  # [m/s^2] the gravity upstream's model uses
M = 2.0  # [kg] mass of the arm
R = 0.5  # [m] joint axis to the arm's centre of mass
IYY = 0.03  # [kg m^2] the arm's inertia about its centre of mass, about the joint axis
PAYLOAD_MASS = 3.0  # [kg]
PAYLOAD_OFFSET = 0.2  # [m] payload centre of mass beyond the tool frame
TOOL = 1.0  # [m] joint axis to the tool frame
# [Nm] torques are of order 10 Nm and come from a handful of float64 products
TORQUE_ATOL = 1e-10

URDF = f"""<robot name="pendulum" xmlns:tesseract="http://ros.org/wiki/tesseract"
  tesseract:make_convex="false">
  <link name="base"/>
  <link name="arm">
    <inertial>
      <origin xyz="{R} 0 0"/>
      <mass value="{M}"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="{IYY}" iyz="0" izz="0.02"/>
    </inertial>
  </link>
  <link name="tool"/>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="arm"/>
    <axis xyz="0 -1 0"/>
    <limit lower="-3" upper="3" effort="100" velocity="1"/>
  </joint>
  <joint name="j_tool" type="fixed">
    <parent link="arm"/><child link="tool"/>
    <origin xyz="{TOOL} 0 0"/>
  </joint>
</robot>"""


@pytest.fixture(scope="module")
def env() -> Environment:
    environment = Environment()
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    assert environment.init(URDF, locator)
    return environment


def _dynamics(env: Environment, *payloads: Payload) -> RigidBodyDynamics:
    return RigidBodyDynamics(env.getSceneGraph(), env.getState(), ["j1"], "base", list(payloads))


def test_gravity_matches_the_pendulum(env: Environment) -> None:
    dynamics = _dynamics(env)
    assert dynamics.numJoints() == 1
    for q in (-0.7, 0.0, 0.4, np.pi / 2):
        nptest.assert_allclose(
            dynamics.gravity(np.array([q])), [M * G * R * np.cos(q)], atol=TORQUE_ATOL
        )


def test_inverse_dynamics_matches_the_pendulum(env: Environment) -> None:
    """One joint has no Coriolis torque: tau = (I + M R^2) a + g(q), whatever the velocity."""
    q, v, a = 0.4, 1.3, -2.0
    tau = _dynamics(env).inverseDynamics([q], [v], [a])
    expected = (IYY + M * R**2) * a + M * G * R * np.cos(q)
    nptest.assert_allclose(tau, [expected], atol=TORQUE_ATOL)


def test_payload_adds_its_weight_and_inertia(env: Environment) -> None:
    payload = Payload(
        link="tool",
        mass=PAYLOAD_MASS,
        center_of_mass=[PAYLOAD_OFFSET, 0.0, 0.0],
        inertia=np.diag([0.1, 0.2, 0.3]),
    )
    q, a = 0.4, 1.5
    reach = TOOL + PAYLOAD_OFFSET
    tau = _dynamics(env, payload).inverseDynamics([q], [0.0], [a])
    inertia = IYY + M * R**2 + 0.2 + PAYLOAD_MASS * reach**2
    weight = (M * R + PAYLOAD_MASS * reach) * G * np.cos(q)
    nptest.assert_allclose(tau, [inertia * a + weight], atol=TORQUE_ATOL)


def test_payload_fields() -> None:
    payload = Payload()
    assert payload.mass == 0.0
    nptest.assert_array_equal(payload.center_of_mass, np.zeros(3))
    nptest.assert_array_equal(payload.inertia, np.zeros((3, 3)))
    payload.link = "tool"
    payload.mass = PAYLOAD_MASS
    payload.center_of_mass = [0.0, 0.0, 0.1]
    assert payload.link == LinkId("tool")
    assert payload.mass == PAYLOAD_MASS
    nptest.assert_array_equal(payload.center_of_mass, [0.0, 0.0, 0.1])


@pytest.mark.parametrize("wrong", [np.zeros(0), np.zeros(2)], ids=["short", "long"])
def test_wrong_sized_joint_vectors_raise(env: Environment, wrong: NDArray[np.float64]) -> None:
    """The binding names each invalid vector before the model reorders it."""
    dynamics = _dynamics(env)
    ok = np.zeros(1)
    assert issubclass(JointVectorSizeError, ValueError)
    with pytest.raises(JointVectorSizeError, match="q"):
        dynamics.gravity(wrong)
    for name, args in (("q", (wrong, ok, ok)), ("v", (ok, wrong, ok)), ("a", (ok, ok, wrong))):
        with pytest.raises(JointVectorSizeError, match=f"{name} has {len(wrong)}"):
            dynamics.inverseDynamics(*args)


def test_invalid_groups_and_payload_links_raise(env: Environment) -> None:
    graph, state = env.getSceneGraph(), env.getState()
    with pytest.raises(RuntimeError, match="not below the base link"):
        RigidBodyDynamics(graph, state, ["j1"], "tool")
    with pytest.raises(RuntimeError, match="neither revolute"):
        RigidBodyDynamics(graph, state, ["j_tool"], "base")
    with pytest.raises(RuntimeError, match="payload link"):
        RigidBodyDynamics(graph, state, ["j1"], "base", [Payload(link="nowhere", mass=1.0)])


def test_loaded_pendulum_derivatives_are_owned_matrices(env: Environment) -> None:
    """Differentiate the pendulum equation including the load beyond the fixed tool."""
    payload = Payload("tool", PAYLOAD_MASS, [PAYLOAD_OFFSET, 0.0, 0.0])
    dynamics = _dynamics(env, payload)
    angle = 0.4
    dq, dv, da = dynamics.inverseDynamicsDerivatives([angle], [1.3], [-2.0])
    # A second evaluation overwrites Pinocchio's work buffers. The first result must survive.
    dynamics.inverseDynamicsDerivatives([0.0], [0.0], [0.0])
    reach = TOOL + PAYLOAD_OFFSET
    weight = (M * R + PAYLOAD_MASS * reach) * G
    inertia = IYY + M * R**2 + PAYLOAD_MASS * reach**2
    nptest.assert_allclose(dq, [[-weight * np.sin(angle)]], rtol=0, atol=TORQUE_ATOL)
    nptest.assert_array_equal(dv, [[0.0]])
    nptest.assert_allclose(da, [[inertia]], rtol=0, atol=TORQUE_ATOL)


@pytest.mark.parametrize("size", [0, 2], ids=["short", "long"])
def test_derivative_vector_sizes(env: Environment, size: int) -> None:
    dynamics = _dynamics(env)
    for index, name in enumerate(("q", "v", "a")):
        args = [np.zeros(1)] * 3
        args[index] = np.zeros(size)
        with pytest.raises(JointVectorSizeError, match=f"{name} has {size}"):
            dynamics.inverseDynamicsDerivatives(*args)
