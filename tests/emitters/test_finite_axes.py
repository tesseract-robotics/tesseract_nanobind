"""Bad controller coordinates must fail before posture, calibration or formatting."""

import math
import sys
from fractions import Fraction
from typing import Any

import numpy as np
import pytest

from tesseract_robotics.command_language import MoveInstructionType
from tesseract_robotics.common import JointState
from tesseract_robotics.emitters import core
from tesseract_robotics.emitters.jbi import JbiPulseCalibration
from tests.emitters.controllers import EMIT
from tests.emitters.ls.spike import P1, SEED1_DEG
from tests.emitters.programs import JOINT_NAMES, cart_instruction, composite, joint_instruction

_NONFINITE = (math.nan, math.inf, -math.inf)
_NAMES = JOINT_NAMES[::-1]
_ANGLES_RAD: list[float] = np.deg2rad(SEED1_DEG)[::-1].tolist()
_TRACK = core.ExternalAxisSpec.build("track", core.ExternalAxisKind.LINEAR)
_TABLE = core.ExternalAxisSpec.build("table", core.ExternalAxisKind.ROTARY)


@pytest.mark.parametrize("value", _NONFINITE)
@pytest.mark.parametrize("dialect", EMIT)
@pytest.mark.parametrize("seed", [False, True])
def test_nonfinite_axis_rejected_before_rendering(dialect: str, seed: bool, value: float) -> None:
    angles = _ANGLES_RAD.copy()
    # A NaN here used to change RAPID's posture code from 0 to 4, with no NaN in the text.
    angles[_NAMES.index("joint_2")] = value
    if seed:
        move = cart_instruction(P1, MoveInstructionType.FREESPACE, profile="DEFAULT")
        move.getWaypoint().asCartesianWaypoint().setSeed(JointState(_NAMES, angles))
    else:
        move = joint_instruction(angles, _NAMES, profile="DEFAULT")
    valid = joint_instruction(_ANGLES_RAD, _NAMES, profile="DEFAULT")
    with pytest.raises(core.NonFiniteAxisValueError, match=r"move #2.*joint_2.*finite") as failure:
        EMIT[dialect](composite(valid, move))
    error = failure.value
    assert error.move_index == 2 and error.joint_name == "joint_2"
    assert error.field == ("seed position" if seed else "target position")
    assert math.isnan(error.value) if math.isnan(value) else error.value == value


@pytest.mark.parametrize("value", _NONFINITE)
@pytest.mark.parametrize("axis", ["track", "table"])
def test_nonfinite_external_axis_is_named(axis: str, value: float) -> None:
    order = core.ExternalAxisLayout.build(JOINT_NAMES, [_TRACK, _TABLE])
    names = ["table", *_NAMES, "track"]
    values = [0.2, *_ANGLES_RAD, 0.125]
    values[names.index(axis)] = value
    program = composite(joint_instruction(values, names, profile="DEFAULT"))
    with pytest.raises(core.NonFiniteAxisValueError, match=rf"move #1.*{axis}.*finite") as failure:
        EMIT["rapid"](program, external_axes=order)
    assert failure.value.joint_name == axis


@pytest.mark.parametrize("field", ["velocity", "acceleration", "effort"])
def test_supplied_seed_fields_match_positions(field: str) -> None:
    move = cart_instruction(P1, MoveInstructionType.FREESPACE, profile="DEFAULT")
    waypoint = move.getWaypoint().asCartesianWaypoint()
    seed = JointState(_NAMES, _ANGLES_RAD)
    setattr(seed, field, [0.0])
    waypoint.setSeed(seed)
    with pytest.raises(core.InvalidSeedFieldError, match=field) as failure:
        core.lower(composite(move))
    assert failure.value.field == field
    values = np.zeros(len(_NAMES))
    values[0] = math.nan
    setattr(seed, field, values)
    waypoint.setSeed(seed)
    with pytest.raises(core.NonFiniteAxisValueError, match=rf"{field}.*{_NAMES[0]}.*finite"):
        core.lower(composite(move))


def test_seed_metadata_cannot_mask_an_absent_position() -> None:
    move = cart_instruction(P1, MoveInstructionType.FREESPACE, profile="DEFAULT")
    seed = JointState()
    seed.velocity = [0.0]
    move.getWaypoint().asCartesianWaypoint().setSeed(seed)
    with pytest.raises(core.InvalidSeedFieldError, match="velocity"):
        core.lower(composite(move))


def test_valid_seed_metadata_does_not_change_controller_configuration() -> None:
    move = cart_instruction(P1, MoveInstructionType.FREESPACE, profile="DEFAULT")
    seed = JointState(_NAMES, _ANGLES_RAD)
    waypoint = move.getWaypoint().asCartesianWaypoint()
    waypoint.setSeed(seed)
    expected = EMIT["rapid"](composite(move)).text
    seed.velocity = seed.acceleration = seed.effort = np.zeros(len(_NAMES))
    waypoint.setSeed(seed)
    assert EMIT["rapid"](composite(move)).text == expected
    seed.time = math.inf
    waypoint.setSeed(seed)
    with pytest.raises(core.InvalidSeedFieldError, match="time"):
        core.lower(composite(move))


@pytest.mark.parametrize("dialect", ["rapid", "krl", "ls", "jbi"])
def test_finite_input_overflowing_controller_units_is_rejected(dialect: str) -> None:
    program = composite(
        joint_instruction([sys.float_info.max, *_ANGLES_RAD[1:]], profile="DEFAULT")
    )
    with pytest.raises(core.InvalidDeclarationError, match="finite"):
        EMIT[dialect](program)


def test_finite_track_overflowing_millimetres_is_rejected() -> None:
    layout = core.ExternalAxisLayout.build(JOINT_NAMES, [_TRACK])
    move = joint_instruction(
        [sys.float_info.max, *_ANGLES_RAD], ["track", *_NAMES], profile="DEFAULT"
    )
    with pytest.raises(core.InvalidDeclarationError, match="finite"):
        EMIT["rapid"](composite(move), external_axes=layout)


def test_calibration_flag_cannot_become_one_pulse_per_radian() -> None:
    with pytest.raises(core.InvalidCalibrationError):
        JbiPulseCalibration.build(pulses_per_rad=[True, *([1.0] * 5)], zero_pulses=[0] * 6)


def test_direct_calibration_cannot_bypass_flag_validation() -> None:
    with pytest.raises(core.InvalidCalibrationError):
        JbiPulseCalibration((True, 1.0, 1.0, 1.0, 1.0, 1.0), (0, 0, 0, 0, 0, 0))


@pytest.mark.parametrize("entries", [{i: i * 100 for i in range(1, 7)}, set(range(1, 7))])
def test_calibration_rejects_keys_in_place_of_axis_values(entries: Any) -> None:
    with pytest.raises(core.InvalidCalibrationError, match="ordered"):
        JbiPulseCalibration.build(pulses_per_rad=entries, zero_pulses=[0] * 6)
    with pytest.raises(core.InvalidCalibrationError, match="ordered"):
        JbiPulseCalibration.build(pulses_per_rad=[1.0] * 6, zero_pulses=entries)


@pytest.mark.parametrize("direct", [False, True])
@pytest.mark.parametrize(
    "ratio",
    [Fraction(1, 10**400), 10**400, math.inf, math.nan, -0.0, "1"],
    ids=["underflow", "overflow", "infinity", "nan", "zero", "string"],
)
def test_invalid_pulse_ratio_rejected_at_construction(direct: bool, ratio: Any) -> None:
    make = JbiPulseCalibration if direct else JbiPulseCalibration.build
    with pytest.raises(core.InvalidCalibrationError, match="pulses_per_rad"):
        make(pulses_per_rad=(ratio, 1.0, 1.0, 1.0, 1.0, 1.0), zero_pulses=(0, 0, 0, 0, 0, 0))


@pytest.mark.parametrize(
    ("ratios", "zeros"),
    [([1000.0] * 6, (0,) * 6), ((1000.0,) * 6, [0] * 6)],
)
def test_direct_calibration_rejects_mutable_columns(ratios: Any, zeros: Any) -> None:
    with pytest.raises(core.InvalidCalibrationError, match="tuple"):
        JbiPulseCalibration(ratios, zeros)


def test_build_copies_calibration_before_emitting() -> None:
    ratios = [1000.0] * 6
    zeros = [0] * 6
    calibration = JbiPulseCalibration.build(pulses_per_rad=ratios, zero_pulses=zeros)
    ratios[0] = True
    zeros[1] = 50
    program = composite(joint_instruction([1.0] * 6, profile="DEFAULT"))
    text = EMIT["jbi"](program, calibration=calibration).text
    assert "C00000=1000,1000,1000,1000,1000,1000" in text.splitlines()
