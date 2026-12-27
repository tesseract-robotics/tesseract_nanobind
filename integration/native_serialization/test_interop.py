"""Opt-in interoperability tests against a separately linked C++ consumer."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path
from typing import Literal

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.command_language import (
    CompositeInstruction,
    CompositeInstructionOrder,
    MoveInstruction,
    MoveInstructionType,
    StateWaypoint,
    StateWaypointPoly,
    toJointTrajectory,
)
from tesseract_robotics.common import GeneralResourceLocator, ManipulatorInfo
from tesseract_robotics.planning import Robot
from tesseract_robotics.serialization import (
    composite_instruction_from_binary,
    composite_instruction_from_file,
    composite_instruction_to_binary,
    composite_instruction_to_file,
)
from tesseract_robotics.viewer import Trajectory

type Record = tuple[str | float, ...]
type Defect = Literal["none", "missing", "swapped"]
type Archive = Literal["xml", "binary"]

FORMATS: tuple[Archive, ...] = ("xml", "binary")


@pytest.fixture(scope="session")
def consumer() -> Path:
    root = Path(__file__).resolve().parents[2]
    location = root / ".native" / "serialization-consumer" / "consumer-Release.txt"
    return Path(location.read_text().strip())


def abb_plan(defect: Defect = "none") -> CompositeInstruction:
    locator = GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    robot = Robot.from_tesseract_support("abb_irb2400", locator)
    names = robot.get_joint_names("manipulator")
    frames = ManipulatorInfo("manipulator", "base_link", "tool0")
    plan = CompositeInstruction("ABB_TIMED", frames)
    turn = CompositeInstruction("ABB_TURN", frames)
    base, shoulder = np.eye(len(names))[:2]

    for index, (position_rad, time_s) in enumerate(
        ((base / 8, 0.0), (shoulder / 4, 0.5), (base / 2, 1.25))
    ):
        if index == 1 and defect == "missing":
            continue
        order = list(range(len(names)))
        if index == 1 and defect == "swapped":
            order[0], order[1] = order[1], order[0]
        state = StateWaypoint(
            [names[column] for column in order],
            position_rad[order],
            (shoulder / 8)[order],
            (-base / 4)[order],
            time_s,
        )
        move = MoveInstruction(
            StateWaypointPoly(state), MoveInstructionType.FREESPACE, "ABB_MOVE", "ABB_PATH", frames
        )
        (turn if index == 1 else plan).push_back(move)
    plan.insert(1, turn)
    return plan


def records(program: CompositeInstruction) -> list[Record]:
    info = program.getManipulatorInfo()
    result: list[Record] = [
        (
            "composite",
            program.getProfile(),
            info.manipulator,
            info.working_frame.name(),
            info.tcp_frame.name(),
            float(program.getOrder().value),
            float(program.size()),
        )
    ]
    for instruction in program:
        if instruction.isCompositeInstruction():
            result.extend(records(instruction.asCompositeInstruction()))
            continue
        assert instruction.isMoveInstruction()
        move = instruction.asMoveInstruction()
        info = move.getManipulatorInfo()
        state = move.getWaypoint().asStateWaypoint()
        result.extend(
            [
                (
                    "move",
                    move.getProfile(),
                    move.getPathProfile(),
                    info.manipulator,
                    info.working_frame.name(),
                    info.tcp_frame.name(),
                    float(move.getMoveType().value),
                ),
                ("joints", *(joint.name() for joint in state.getJointIds())),
                ("position", *map(float, state.getPosition())),
                ("velocity", *map(float, state.getVelocity())),
                ("acceleration", *map(float, state.getAcceleration())),
                ("effort", *map(float, state.getEffort())),
                ("time", state.getTime()),
            ]
        )
    return result


def read_records(consumer: Path, archive: Path, fmt: Archive) -> list[Record]:
    output = subprocess.run(
        [consumer, "read", fmt, archive], check=True, stdout=subprocess.PIPE, text=True
    ).stdout
    text_fields = {"composite": 4, "move": 5}
    result: list[Record] = []
    for line in output.splitlines():
        kind, *fields = line.split("\t")
        count = len(fields) if kind == "joints" else text_fields.get(kind, 0)
        result.append((kind, *fields[:count], *map(float, fields[count:])))
    return result


def save(program: CompositeInstruction, archive: Path, fmt: Archive) -> None:
    if fmt == "xml":
        composite_instruction_to_file(program, archive)
    else:
        archive.write_bytes(composite_instruction_to_binary(program))


@pytest.mark.parametrize("fmt", FORMATS)
def test_cpp_reads_python_plan(consumer: Path, tmp_path: Path, fmt: Archive) -> None:
    original = abb_plan()
    archive = tmp_path / "abb"
    save(original, archive, fmt)
    assert read_records(consumer, archive, fmt) == records(original)


@pytest.mark.parametrize("fmt", FORMATS)
@pytest.mark.parametrize("defect", ["missing", "swapped"])
def test_endpoint_preserving_controls(
    consumer: Path, tmp_path: Path, fmt: Archive, defect: Defect
) -> None:
    original = abb_plan()
    changed = abb_plan(defect)
    original_view = Trajectory.from_composite(original)
    changed_view = Trajectory.from_composite(changed)
    np.testing.assert_array_equal(changed_view.positions[[0, -1]], original_view.positions[[0, -1]])
    np.testing.assert_array_equal(changed_view.times_s[[0, -1]], original_view.times_s[[0, -1]])

    archive = tmp_path / "changed"
    save(changed, archive, fmt)
    observed = read_records(consumer, archive, fmt)
    assert observed == records(changed)
    expected = records(original)
    assert observed != expected
    if defect == "missing":
        assert (
            sum(row[0] == "move" for row in observed)
            == sum(row[0] == "move" for row in expected) - 1
        )
    else:
        # The viewer aligns by joint name, so even the entire viewer motion agrees.
        np.testing.assert_array_equal(changed_view.positions, original_view.positions)
        assert [row for row in observed if row[0] == "joints"] != [
            row for row in expected if row[0] == "joints"
        ]


@pytest.mark.parametrize("fmt", FORMATS)
def test_fresh_python_reads_cpp_fixture(consumer: Path, tmp_path: Path, fmt: Archive) -> None:
    archive = tmp_path / "cpp"
    subprocess.run([consumer, "write", fmt, archive], check=True)
    subprocess.run([sys.executable, "-I", Path(__file__).resolve(), fmt, archive], check=True)


def check_cpp_fixture(fmt: str, archive: Path) -> None:
    if fmt == "xml":
        program = composite_instruction_from_file(archive)
    elif fmt == "binary":
        program = composite_instruction_from_binary(archive.read_bytes())
    else:
        raise RuntimeError(f"Unknown archive format: {fmt}")
    names = ("fixture_shoulder", "fixture_base")
    positions_rad = [(0.125, -0.25), (0.5, 0.125), (-0.125, -0.5)]
    times_s = [0.0, 0.75, 1.5]
    velocity_rad_s = (0.25, -0.125)
    acceleration_rad_s2 = (-0.5, 0.125)
    frames = ("fixture_arm", "fixture_world", "fixture_tcp")
    order = float(CompositeInstructionOrder.ORDERED.value)
    move_type = MoveInstructionType.FREESPACE
    expected: list[Record] = [("composite", "CPP_ROOT", *frames, order, float(len(positions_rad)))]
    for index, (position_rad, time_s) in enumerate(zip(positions_rad, times_s, strict=True)):
        if index == 1:
            expected.append(("composite", "CPP_TURN", *frames, order, 1.0))
        expected.extend(
            [
                ("move", "CPP_MOVE", "CPP_PATH", *frames, float(move_type.value)),
                ("joints", *names),
                ("position", *position_rad),
                ("velocity", *velocity_rad_s),
                ("acceleration", *acceleration_rad_s2),
                ("effort",),
                ("time", time_s),
            ]
        )
    assert records(program) == expected

    native = toJointTrajectory(program)
    assert len(native) == len(positions_rad)
    for state, position_rad, time_s in zip(native, positions_rad, times_s, strict=True):
        assert tuple(joint.name() for joint in state.joint_ids) == names
        np.testing.assert_array_equal(state.position, position_rad)
        np.testing.assert_array_equal(state.velocity, velocity_rad_s)
        np.testing.assert_array_equal(state.acceleration, acceleration_rad_s2)
        assert state.time == time_s

    viewer_input = Trajectory.from_composite(program)
    assert viewer_input.joint_names == names
    np.testing.assert_array_equal(viewer_input.positions, positions_rad)
    np.testing.assert_array_equal(viewer_input.times_s, times_s)
    assert viewer_input.move_types == (move_type,) * len(positions_rad)


if __name__ == "__main__":
    check_cpp_fixture(sys.argv[1], Path(sys.argv[2]))
