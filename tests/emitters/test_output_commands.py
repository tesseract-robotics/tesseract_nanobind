"""Public instructions must reach the controller as executable lines."""

import re

import pytest

from tesseract_robotics.command_language import SetAnalogInstruction, SetDigitalInstruction
from tesseract_robotics.emitters import JbiProfile, UrScriptProfile
from tesseract_robotics.emitters.core.errors import UnsupportedInstructionError
from tesseract_robotics.planning import Pose
from tests.emitters.controllers import EMIT
from tests.emitters.programs import cart_instruction, composite, joint_instruction

_NUMBERED = {
    "krl": ("$OUT[1] = TRUE", "$ANOUT[1] = 0.25"),
    "ls": ("DO[1]=ON ;", "AO[1]=(0.25) ;"),
    "jbi": ("DOUT OT#(1) ON", "AOUT AO#(1) 0.25"),
    "urscript": ("set_standard_digital_out(1, True)", "set_standard_analog_out(1, 0.250000)"),
}


@pytest.mark.parametrize("dialect", _NUMBERED)
def test_empty_keys_emit_numbered_outputs(dialect: str) -> None:
    program = composite(
        joint_instruction([0.0] * 6, profile="DEFAULT"),
        SetDigitalInstruction("", 1, True),
        SetAnalogInstruction("", 1, 0.25),
    )
    lines = EMIT[dialect](program).text.splitlines()
    # Ignore indentation and Fanuc line numbers, keeping comment markers intact.
    commands = [re.sub(r"^\d+:", "", line.strip()) for line in lines]
    digital, analog = _NUMBERED[dialect]
    assert digital in commands
    assert analog in commands


@pytest.mark.parametrize("dialect", _NUMBERED)
@pytest.mark.parametrize(
    "output", [SetDigitalInstruction("pump", 1, True), SetAnalogInstruction("flow", 1, 0.25)]
)
def test_numbered_outputs_reject_names(dialect: str, output: object) -> None:
    with pytest.raises(UnsupportedInstructionError, match="named signal"):
        EMIT[dialect](composite(output))


def test_rapid_preserves_named_outputs() -> None:
    program = composite(
        SetDigitalInstruction("pump", 1, True), SetAnalogInstruction("flow", 0, 0.25)
    )
    lines = [line.strip() for line in EMIT["rapid"](program).text.splitlines()]
    assert "SetDO pump{1}, 1;" in lines
    assert "SetAO flow, 0.25;" in lines


def test_jbi_first_positive_speed_step() -> None:
    program = composite(joint_instruction([0.0] * 6, profile="DEFAULT"))
    profile = JbiProfile.build(joint_speed_percent=0.006)
    lines = EMIT["jbi"](program, profiles={"DEFAULT": profile}).text.splitlines()
    assert "MOVJ C00000 VJ=0.01" in lines


def test_urscript_first_positive_speed_step() -> None:
    program = composite(
        joint_instruction([0.0] * 6, profile="DEFAULT"),
        cart_instruction(Pose.from_xyz(0.5, 0.0, 0.4), profile="DEFAULT"),
    )
    profile = UrScriptProfile.build(joint_speed_rads=6e-7, linear_speed_ms=6e-7)
    lines = EMIT["urscript"](program, profiles={"DEFAULT": profile}).text.splitlines()
    assert (
        "  movej([0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000], "
        "a=1.400000, v=0.000001, t=0, r=0)"
    ) in lines
    assert (
        "  movel(p[0.500000, 0.000000, 0.400000, 0.000000, 0.000000, 0.000000], "
        "a=1.200000, v=0.000001, t=0, r=0.000000)"
    ) in lines
