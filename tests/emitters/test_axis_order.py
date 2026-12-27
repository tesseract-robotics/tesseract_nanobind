"""Read physical axes from controller text independently of the emitter IR."""

import re

import numpy as np
import pytest

from tesseract_robotics.command_language import MoveInstructionPoly
from tesseract_robotics.emitters.core import InvalidLayoutError, UncoordinatedTargetError, lower
from tesseract_robotics.emitters.rapid import ExternalAxisKind, ExternalAxisLayout, ExternalAxisSpec
from tests.emitters.controllers import EMIT
from tests.emitters.jbi.spike import PULSES_PER_DEG, ZERO_PULSES
from tests.emitters.programs import JOINT_NAMES, composite, joint_instruction

_ARM = tuple(JOINT_NAMES)
_CUSTOM = ("waist", "shoulder", "elbow", "roll", "pitch", "yaw")
_FORWARD = (0, 1, 2, 3, 4, 5)
_REVERSE = _FORWARD[::-1]
_CYCLE = (1, 2, 3, 4, 5, 0)
_HOLD = (10, 20, 30, 40, 50, 60)
_MOVE = (-35, 18, -21, 64, -42, 15)
_HALF_RAD_STEP = 0.5e-6  # URScript prints six decimal places in radians.


def _move(
    names: tuple[str, ...], degrees: tuple[int, ...], columns: tuple[int, ...]
) -> MoveInstructionPoly:
    return joint_instruction(
        np.deg2rad([degrees[i] for i in columns]).tolist(),
        [names[i] for i in columns],
        profile="DEFAULT",
    )


def _axes(row: str, prefix: str) -> list[float]:
    fields = re.findall(rf"{prefix}(\d+)\s*=?\s*([-\d.]+)", row)
    assert len(fields) == 6
    values = dict(fields)
    return [float(values[str(i)]) for i in range(1, 7)]


def _check_targets(dialect: str, text: str) -> None:
    degrees = np.array([_HOLD, _HOLD, _MOVE])
    if dialect == "rapid":
        rows = re.findall(r"MoveAbsJ \[\[([^]]+)\]", text)
        np.testing.assert_array_equal([list(map(float, row.split(","))) for row in rows], degrees)
    elif dialect == "krl":
        rows = re.findall(r"PTP \{([^}]+)\}", text)
        np.testing.assert_array_equal([_axes(row, "A") for row in rows], degrees)
    elif dialect == "ls":
        points = dict(re.findall(r"P\[(\d+)\]\{([^}]+)\}", text))
        refs = re.findall(r":J P\[(\d+)\]", text)
        np.testing.assert_array_equal([_axes(points[i], "J") for i in refs], degrees)
    elif dialect == "jbi":
        pulses = dict(re.findall(r"^(C\d+)=(.+)$", text, re.MULTILINE))
        refs = re.findall(r"MOVJ (C\d+)", text)
        actual = [list(map(int, pulses[i].split(","))) for i in refs]
        np.testing.assert_array_equal(actual, ZERO_PULSES + np.rint(degrees * PULSES_PER_DEG))
    elif dialect == "urscript":
        rows = re.findall(r"movej\(\[([^]]+)\]", text)
        radians = [list(map(float, row.split(","))) for row in rows]
        np.testing.assert_allclose(radians, np.deg2rad(degrees), rtol=0, atol=_HALF_RAD_STEP)
    else:
        raise AssertionError(dialect)


@pytest.mark.parametrize("dialect", EMIT)
@pytest.mark.parametrize("columns", [_REVERSE, _CYCLE])
@pytest.mark.parametrize("whole_program", [False, True])
@pytest.mark.parametrize("order", [None, _CUSTOM, _ARM[::-1]])
def test_hold_then_move(
    dialect: str, columns: tuple[int, ...], whole_program: bool, order: tuple[str, ...] | None
) -> None:
    names = _ARM if order is None else order
    program = composite(
        _move(names, _HOLD, columns if whole_program else _FORWARD),
        _move(names, _HOLD, columns),
        _move(names, _MOVE, columns),
    )
    emit = EMIT[dialect]
    result = emit(program) if order is None else emit(program, joint_order=order)
    _check_targets(dialect, result.text)


@pytest.mark.parametrize("dialect", EMIT)
@pytest.mark.parametrize("names", [_ARM[:-1], (*_ARM[:-1], "joint_1"), (*_ARM[:-1], "x"), _CUSTOM])
def test_bad_names_even_after_valid_move(dialect: str, names: tuple[str, ...]) -> None:
    bad = joint_instruction([0.0] * len(names), names, profile="DEFAULT")
    with pytest.raises(UncoordinatedTargetError):
        EMIT[dialect](composite(_move(_ARM, _HOLD, _FORWARD), bad))


def test_unknown_first_move_cannot_declare_order() -> None:
    program = composite(_move(_CUSTOM, _HOLD, _FORWARD))
    with pytest.raises(UncoordinatedTargetError, match="waist"):
        lower(program)


@pytest.mark.parametrize("count", [5, 7])
def test_target_requires_one_position_per_name(count: int) -> None:
    with pytest.raises(UncoordinatedTargetError, match=f"{count} positions"):
        lower(composite(joint_instruction([0.0] * count)))


@pytest.mark.parametrize("dialect", EMIT)
@pytest.mark.parametrize("order", [(), (*_ARM[:-1], "joint_1"), (*_ARM[:-1], ""), "abcdef"])
def test_invalid_order(dialect: str, order: tuple[str, ...] | str) -> None:
    with pytest.raises(InvalidLayoutError):
        EMIT[dialect](composite(_move(_ARM, _HOLD, _FORWARD)), joint_order=order)


def test_coordinated_rapid_keeps_arm_and_external_units() -> None:
    layout = ExternalAxisLayout.build(
        _CUSTOM,
        [
            ExternalAxisSpec.build("track", ExternalAxisKind.LINEAR),
            ExternalAxisSpec.build("table", ExternalAxisKind.ROTARY),
        ],
    )
    names = ("table", *_CUSTOM[::-1], "track")
    values = [np.deg2rad(-35), *np.deg2rad(_HOLD[::-1]), 0.125]
    program = composite(joint_instruction(values, names, profile="DEFAULT"))
    text = EMIT["rapid"](program, external_axes=layout).text
    [(arm, external)] = re.findall(r"MoveAbsJ \[\[([^]]+)\], \[([^]]+)\]\]", text)
    assert tuple(map(float, arm.split(","))) == _HOLD
    assert list(map(float, external.split(","))) == [125, -35, 9e9, 9e9, 9e9, 9e9]
    with pytest.raises(InvalidLayoutError):
        EMIT["rapid"](program, external_axes=layout, joint_order=_ARM)


def test_direct_layout_cannot_repeat_an_axis() -> None:
    program = composite(joint_instruction([0.0] * 5, _ARM[:5], profile="DEFAULT"))
    with pytest.raises(InvalidLayoutError):
        EMIT["rapid"](program, external_axes=ExternalAxisLayout((*_ARM[:5], _ARM[0]), ()))
