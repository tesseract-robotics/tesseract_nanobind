"""Pair an authored ABB program with the actual default TrajOpt result."""

import numpy as np
import pytest

from tesseract_robotics.command_language import CompositeInstruction, WaitInstruction
from tesseract_robotics.emitters.core import UnsupportedInstructionError
from tesseract_robotics.emitters.rapid import ExternalAxisLayout
from tesseract_robotics.planning import JointTarget, MotionProgram, plan_freespace
from tests.emitters.controllers import EMIT
from tests.emitters.programs import JOINT_NAMES, composite, irb2400, joint_instruction


@pytest.fixture(scope="module")
def waist_turn() -> tuple[CompositeInstruction, CompositeInstruction]:
    program = (
        MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        .move_to(JointTarget(np.zeros(6)))
        .move_to(JointTarget(np.array([0.30, 0, 0, 0, 0, 0])))
    )
    authored = program.to_composite_instruction(joint_names=JOINT_NAMES)
    result = plan_freespace(irb2400(), program)
    assert result.successful, result.message
    planned = result.raw_results
    assert planned is not None
    assert planned[0].asMoveInstruction().getWaypoint().isStateWaypoint()
    return authored, planned


@pytest.mark.parametrize("dialect", EMIT)
def test_authored_accepted_states_refused(
    dialect: str, waist_turn: tuple[CompositeInstruction, CompositeInstruction]
) -> None:
    authored, planned = waist_turn
    emit = EMIT[dialect]
    assert emit(authored).text
    with pytest.raises(
        UnsupportedInstructionError, match=r"move #1\b.*StateWaypoint.*timing.*blending"
    ):
        emit(planned)


def test_nested_state_rejected_before_rendering(
    waist_turn: tuple[CompositeInstruction, CompositeInstruction],
) -> None:
    _, planned = waist_turn
    # Rendering the earlier move would fail on its missing profile.
    program = composite(
        joint_instruction([0.0] * 6, profile="missing"), WaitInstruction(1.0), planned
    )
    with pytest.raises(
        UnsupportedInstructionError, match=r"move #2\b.*StateWaypoint.*timing.*blending"
    ):
        EMIT["rapid"](program, external_axes=ExternalAxisLayout.build(JOINT_NAMES, ()))
