"""Single-vector FK, Jacobian and IK refuse a joint vector of the wrong length (#528).

Upstream indexes the vector without a size check: a short one was read past its end and the call
returned a plausible pose, a long one was cut off without a word. The batched `*_each` forms
already refused both, with the same error.
"""

from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.common import Isometry3d
from tesseract_robotics.environment import Environment
from tesseract_robotics.kinematics import (
    KinematicsPluginFactory,
    KinGroupIKInput,
    KinGroupIKInputs,
)

from ..tesseract_support_resource_locator import TesseractSupportResourceLocator

N_JOINTS = 6  # abb_irb2400
TIP = "tool0"
BASE = "base_link"
POINT = np.array([0.1, 0.0, 0.0])  # m, in the tip link

KDL_CONFIG = f"""
kinematic_plugins:
  fwd_kin_plugins:
    manipulator:
      default: KDLFwdKinChain
      plugins:
        KDLFwdKinChain:
          class: KDLFwdKinChainFactory
          config:
            base_link: {BASE}
            tip_link: {TIP}
  inv_kin_plugins:
    manipulator:
      default: KDLInvKinChainLMA
      plugins:
        KDLInvKinChainLMA:
          class: KDLInvKinChainLMAFactory
          config:
            base_link: {BASE}
            tip_link: {TIP}
"""

WRONG_VECTORS = {
    "empty": np.ones(0),
    "short": np.ones(2),
    # The values behind the slice are in memory, so the call used to return the full vector's pose.
    "slice": np.ones(N_JOINTS)[:2],
    "long": np.ones(N_JOINTS + 2),
}


@pytest.fixture(scope="module")
def env():
    environment = Environment()
    urdf = Path(get_tesseract_support_path()) / "urdf"
    assert environment.init(
        urdf / "abb_irb2400.urdf", urdf / "abb_irb2400.srdf", TesseractSupportResourceLocator()
    )
    return environment


@pytest.fixture(scope="module")
def group(env):
    return env.getKinematicGroup("manipulator")


@pytest.fixture(scope="module")
def solvers(env):
    """A bare forward and inverse solver, and the factory that keeps their plugins loaded."""
    factory = KinematicsPluginFactory(KDL_CONFIG, TesseractSupportResourceLocator())
    scene, state = env.getSceneGraph(), env.getState()
    forward = factory.createFwdKin("manipulator", "KDLFwdKinChain", scene, state)
    inverse = factory.createInvKin("manipulator", "KDLInvKinChainLMA", scene, state)
    assert forward is not None
    assert inverse is not None
    return forward, inverse, factory


def _inputs(pose):
    inputs = KinGroupIKInputs()
    inputs.append(KinGroupIKInput(pose, BASE, TIP))
    return inputs


GROUP_CALLS = {
    "fwd_kin": lambda g, q: g.calcFwdKin(q),
    "jacobian": lambda g, q: g.calcJacobian(q, TIP),
    "jacobian_point": lambda g, q: g.calcJacobian(q, TIP, POINT),
    "jacobian_base": lambda g, q: g.calcJacobian(q, BASE, TIP),
    "jacobian_base_point": lambda g, q: g.calcJacobian(q, BASE, TIP, POINT),
    "inv_kin_input": lambda g, q: g.calcInvKin(KinGroupIKInput(Isometry3d(), BASE, TIP), q),
    "inv_kin_list": lambda g, q: g.calcInvKin([KinGroupIKInput(Isometry3d(), BASE, TIP)], q),
    "inv_kin_inputs": lambda g, q: g.calcInvKin(_inputs(Isometry3d()), q),
}

SOLVER_CALLS = {
    "fwd_kin": lambda fwd, inv, q: fwd.calcFwdKin(q),
    "jacobian": lambda fwd, inv, q: fwd.calcJacobian(q, TIP),
    "inv_kin": lambda fwd, inv, q: inv.calcInvKin({TIP: Isometry3d()}, q),
}


def _message(q):
    return f"got {len(q)} joint values, expected {N_JOINTS}"


@pytest.mark.parametrize("q", WRONG_VECTORS.values(), ids=WRONG_VECTORS.keys())
@pytest.mark.parametrize("call", GROUP_CALLS.values(), ids=GROUP_CALLS.keys())
def test_group_refuses_a_wrong_joint_count(group, call, q):
    with pytest.raises(ValueError, match=_message(q)):
        call(group, q)


@pytest.mark.parametrize("q", WRONG_VECTORS.values(), ids=WRONG_VECTORS.keys())
@pytest.mark.parametrize("call", SOLVER_CALLS.values(), ids=SOLVER_CALLS.keys())
def test_solver_refuses_a_wrong_joint_count(solvers, call, q):
    forward, inverse, _factory = solvers
    with pytest.raises(ValueError, match=_message(q)):
        call(forward, inverse, q)


@pytest.mark.parametrize("call", GROUP_CALLS.values(), ids=GROUP_CALLS.keys())
def test_group_takes_the_right_joint_count(group, call):
    call(group, np.ones(N_JOINTS))


@pytest.mark.parametrize("call", SOLVER_CALLS.values(), ids=SOLVER_CALLS.keys())
def test_solver_takes_the_right_joint_count(solvers, call):
    forward, inverse, _factory = solvers
    call(forward, inverse, np.ones(N_JOINTS))
