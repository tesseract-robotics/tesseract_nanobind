"""Named Cartesian seeds determine configuration in controller order."""

import re

import numpy as np
import pytest

from tesseract_robotics.command_language import MoveInstructionType
from tesseract_robotics.common import JointState
from tesseract_robotics.emitters.core import UncoordinatedTargetError, lower
from tests.emitters.controllers import EMIT
from tests.emitters.ls.spike import P1, SEED1_DEG
from tests.emitters.programs import JOINT_NAMES, cart_instruction, composite

_HALF_RAD_STEP = 0.5e-6  # Half the last displayed radian digit of qnear.


@pytest.mark.parametrize("order", [None, ("waist", "shoulder", "elbow", "roll", "pitch", "yaw")])
def test_seed_controls_posture_turns_and_ik(order: tuple[str, ...] | None) -> None:
    names = tuple(JOINT_NAMES) if order is None else order
    radians = np.deg2rad(SEED1_DEG)
    move = cart_instruction(P1, MoveInstructionType.FREESPACE, profile="DEFAULT")
    cart = move.getWaypoint().asCartesianWaypoint()
    cart.setSeed(JointState(names[::-1], radians[::-1].copy()))
    program = composite(move)
    options = {} if order is None else {"joint_order": order}
    rapid = EMIT["rapid"](program, **options).text
    assert "[-1, 0, 2, 0]" in rapid
    ls = EMIT["ls"](program, **options).text
    assert "CONFIG : 'N U T, 0, 0, 1'" in ls
    script = EMIT["urscript"](program, **options).text
    [near] = re.findall(r"qnear=\[([^]]+)\]", script)
    np.testing.assert_allclose(
        list(map(float, near.split(","))), radians, rtol=0, atol=_HALF_RAD_STEP
    )


@pytest.mark.parametrize(
    "names",
    [[], JOINT_NAMES[:-1], ["x", *JOINT_NAMES[1:]], ["joint_2", *JOINT_NAMES[1:]], JOINT_NAMES],
)
def test_malformed_seed_is_not_an_absent_seed(names: list[str]) -> None:
    seed = JointState()
    seed.joint_ids = names
    seed.position = [] if names == JOINT_NAMES else np.zeros(6)
    move = cart_instruction(P1)
    move.getWaypoint().asCartesianWaypoint().setSeed(seed)
    with pytest.raises(UncoordinatedTargetError):
        lower(composite(move))
