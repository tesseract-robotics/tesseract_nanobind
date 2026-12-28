"""Lower a tesseract `CompositeInstruction` to the brand-free event IR.

The single walk every backend shares. This is the anti-corruption layer at the
nanobind boundary: loosely-typed binding objects in, strictly-typed dataclasses
out. One instruction may expand to several events (Timer becomes Dwell +
SetDigital). Unknown instructions raise; nothing falls back silently.

Frames: tesseract resolves a move's `ManipulatorInfo` by overlaying it on its
parent composite's (`getCombined`: non-empty fields of the child win). The walk
does the same down the composite tree, so every move event carries the frames
the planner used.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Sequence

import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.command_language import (
    CartesianWaypointPoly,
    CompositeInstruction,
    InstructionPoly,
    MoveInstructionPoly,
    MoveInstructionType,
    TimerInstructionType,
    WaitInstructionType,
)
from tesseract_robotics.common import Isometry3d, ManipulatorInfo
from tesseract_robotics.planning.transforms import Pose

from .errors import (
    EmptyProgramError,
    InvalidLayoutError,
    InvalidSeedFieldError,
    MissingManipulatorInfoError,
    NonFiniteAxisValueError,
    TcpOffsetError,
    UncoordinatedTargetError,
    UnsupportedInstructionError,
)
from .events import (
    CartesianMove,
    Dwell,
    Event,
    JointMove,
    MoveKind,
    ProgramIR,
    SetAnalog,
    SetDigital,
    ToolChange,
    WaitDigital,
)
from .external_axes import ExternalAxisLayout, ExternalAxisValue
from .frames import FramedPose, MoveFrames

#: Controller axes 1 through 6 for the standard six-axis examples.
_DEFAULT_JOINT_ORDER = ("joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6")
#: `ProgramIR` name used when the `CompositeInstruction` has no description.
_DEFAULT_PROGRAM_NAME = "program"
#: Wait-instruction members that block on an input (vs an output) signal.
#: Compared explicitly rather than substring-sniffing `kind.name`: an upstream
#: enum rename would silently invert a name-sniff, but breaks this loudly.
_WAIT_INPUT_TYPES = frozenset(
    {WaitInstructionType.DIGITAL_INPUT_HIGH, WaitInstructionType.DIGITAL_INPUT_LOW}
)
#: Wait-instruction members that block until the signal is HIGH (vs LOW).
_WAIT_HIGH_TYPES = frozenset(
    {WaitInstructionType.DIGITAL_INPUT_HIGH, WaitInstructionType.DIGITAL_OUTPUT_HIGH}
)


def lower(
    composite: CompositeInstruction,
    *,
    joint_order: Sequence[str] | None = None,
    external_axes: ExternalAxisLayout | None = None,
) -> ProgramIR:
    """Walk `composite` into a `ProgramIR`.

    Args:
        composite: Authored program of joint or Cartesian moves and control instructions.
        joint_order: Six arm names in controller order for targets and Cartesian
            seeds. Defaults to `joint_1` through `joint_6` in numeric order.
        external_axes: Complete arm and external order in place of `joint_order`.

    Returns:
        The lowered program.

    Raises:
        EmptyProgramError: no leaf instructions.
        UnsupportedInstructionError: CIRCULAR moves, unknown instruction or waypoint
            types, or a coordinated Cartesian target (tesseract stores no
            external-axis target values for it).
        MissingManipulatorInfoError: a move has no working or TCP frame.
        TcpOffsetError: a move's `tcp_offset` names a link instead of a pose.
        InvalidLayoutError: invalid or conflicting axis orders.
        UncoordinatedTargetError: a target or seed does not match the axis order.
        NonFiniteAxisValueError: an axis value is NaN or infinite.
        InvalidSeedFieldError: a supplied seed field has the wrong length or invalid time.
    """
    if external_axes is None:
        names = _DEFAULT_JOINT_ORDER if joint_order is None else joint_order
        layout = ExternalAxisLayout.build(names, ())
    else:
        if joint_order is not None:
            raise InvalidLayoutError("Specify either joint_order or external_axes, never both")
        if not isinstance(external_axes, ExternalAxisLayout):
            raise InvalidLayoutError("external_axes must be an ExternalAxisLayout")
        # A caller may have constructed the dataclass directly, bypassing build().
        layout = ExternalAxisLayout.build(
            external_axes.arm_joint_names, external_axes.external_axes
        )

    leaves = list(_walk(composite, composite.getManipulatorInfo()))
    if not leaves:
        raise EmptyProgramError(composite.getDescription())
    events: list[Event] = []
    move_index = 0
    for instr, info in leaves:
        if instr.isMoveInstruction():
            move_index += 1
        events.extend(_lower_instruction(instr, info, move_index, layout))
    return ProgramIR(name=composite.getDescription() or _DEFAULT_PROGRAM_NAME, events=tuple(events))


def _walk(
    composite: CompositeInstruction, info: ManipulatorInfo
) -> Iterator[tuple[InstructionPoly, ManipulatorInfo]]:
    """Yield `(leaf, combined ManipulatorInfo)`, recursing into nested composites."""
    for instr in composite.getInstructions():
        if instr.isCompositeInstruction():
            child = instr.asCompositeInstruction()
            yield from _walk(child, info.getCombined(child.getManipulatorInfo()))
        else:
            yield instr, info


def _lower_instruction(
    instr: InstructionPoly,
    info: ManipulatorInfo,
    move_index: int,
    layout: ExternalAxisLayout,
) -> list[Event]:
    if instr.isMoveInstruction():
        move = instr.asMoveInstruction()
        if move.getWaypoint().isStateWaypoint():
            raise UnsupportedInstructionError(
                f"move #{move_index} contains an unsupported StateWaypoint. "
                "The emitter has no mapping for sample timing or controller blending."
            )
        frames = _move_frames(info.getCombined(move.getManipulatorInfo()), move_index)
        return [_lower_move(move, frames, layout, move_index)]

    if instr.isWaitInstruction():
        wait = instr.asWaitInstruction()
        kind = wait.getWaitType()
        if kind == WaitInstructionType.TIME:
            return [Dwell.build(float(wait.getWaitTime()))]
        return [
            WaitDigital(
                is_input=kind in _WAIT_INPUT_TYPES,
                index=int(wait.getWaitIO()),
                value=kind in _WAIT_HIGH_TYPES,
                timeout=None,
            )
        ]

    if instr.isTimerInstruction():
        # tesseract Timer = "after N s drive digital IO i {high,low}": Dwell + SetDigital.
        # key=None means unnamed output #i (RAPID renders do<i>, KRL renders $OUT[i]).
        timer = instr.asTimerInstruction()
        return [
            Dwell.build(float(timer.getTimerTime())),
            SetDigital(
                key=None,
                index=int(timer.getTimerIO()),
                value=timer.getTimerType() == TimerInstructionType.DIGITAL_OUTPUT_HIGH,
            ),
        ]

    # Map the binding's empty key to the IR's numbered output marker.
    if instr.isSetDigitalInstruction():
        sd = instr.asSetDigitalInstruction()
        return [
            SetDigital(key=sd.getKey() or None, index=int(sd.getIndex()), value=bool(sd.getValue()))
        ]

    if instr.isSetAnalogInstruction():
        sa = instr.asSetAnalogInstruction()
        return [
            SetAnalog(key=sa.getKey() or None, index=int(sa.getIndex()), value=float(sa.getValue()))
        ]

    if instr.isSetToolInstruction():
        return [ToolChange(tool_id=int(instr.asSetToolInstruction().getTool()))]

    raise UnsupportedInstructionError(
        f"Unrecognized instruction polymorphism: {instr.getDescription()!r}"
    )


def _move_frames(info: ManipulatorInfo, move_index: int) -> MoveFrames:
    """The `MoveFrames` of a combined `ManipulatorInfo`; raise on missing frames."""
    working = info.working_frame.name()
    tcp = info.tcp_frame.name()
    if not working:
        raise MissingManipulatorInfoError("working_frame", move_index)
    if not tcp:
        raise MissingManipulatorInfoError("tcp_frame", move_index)
    offset = info.tcp_offset
    if not isinstance(offset, Isometry3d):
        raise TcpOffsetError(
            "IR",
            f"move #{move_index} names tcp_offset link {offset.name()!r}; the emitter has no "
            "environment to resolve a link offset, pass the offset as a pose",
        )
    return MoveFrames(working_frame=working, tcp_frame=tcp, tcp_offset=Pose(offset.matrix))


def _lower_move(
    move: MoveInstructionPoly, frames: MoveFrames, layout: ExternalAxisLayout, move_index: int
) -> Event:
    profile = move.getProfile()
    waypoint = move.getWaypoint()
    move_type = move.getMoveType()

    if waypoint.isCartesianWaypoint():
        cart = waypoint.asCartesianWaypoint()
        if move_type == MoveInstructionType.LINEAR:
            kind = MoveKind.LINEAR
        elif move_type == MoveInstructionType.FREESPACE:
            kind = MoveKind.FREESPACE
        else:
            raise UnsupportedInstructionError(
                "CIRCULAR moves cannot be lowered from a CompositeInstruction "
                "(MoveInstructionPoly carries no via point)."
            )
        if layout.external_axes:
            raise UnsupportedInstructionError(
                "coordinated Cartesian target: a tesseract CartesianWaypoint stores no "
                "external-axis target values (its seed is an IK hint, not a target); "
                "plan coordinated motion as joint waypoints"
            )
        target = FramedPose(pose=Pose(cart.getTransform().matrix), frames=frames)
        return CartesianMove(
            target=target,
            kind=kind,
            profile=profile,
            seed_joints=_seed_joints(cart, layout, move_index),
        )

    if waypoint.isJointWaypoint():
        joint = waypoint.asJointWaypoint()
        positions = _to_tuple(joint.getPosition())
        names = tuple(jid.name() for jid in joint.getJointIds())
        arm, external = _split_external(names, positions, layout, move_index, "target position")
        return JointMove(joints=arm, profile=profile, frames=frames, external_axes=external)

    raise UnsupportedInstructionError(
        "Move waypoint type not supported: neither Cartesian nor Joint"
    )


def _require_finite(
    names: tuple[str, ...], values: tuple[float, ...], move_index: int, field: str
) -> None:
    for name, value in zip(names, values, strict=True):
        if not math.isfinite(value):
            raise NonFiniteAxisValueError(move_index, name, field, value)


def _split_external(
    names: tuple[str, ...],
    positions: tuple[float, ...],
    layout: ExternalAxisLayout,
    move_index: int,
    field: str,
) -> tuple[tuple[float, ...], tuple[ExternalAxisValue, ...]]:
    """Split a coordinated joint vector into (six arm values, external values) by name.

    The waypoint's joint-name set must exactly equal the layout's (arm and
    external); a missing external DOF, an unclassified joint, a length mismatch,
    or duplicate names all raise `UncoordinatedTargetError`. Arm values follow
    `layout.arm_joint_names` (robax order); external values follow
    `layout.external_axes` (eax-slot order).
    """
    layout_names = layout.joint_names
    waypoint_set = set(names)
    layout_set = set(layout_names)
    missing = tuple(name for name in layout_names if name not in waypoint_set)
    extra = tuple(name for name in names if name not in layout_set)
    if missing or extra or len(names) != len(positions) or len(waypoint_set) != len(names):
        raise UncoordinatedTargetError(
            missing=missing, extra=extra, waypoint_names=names, position_count=len(positions)
        )
    _require_finite(names, positions, move_index, field)
    by_name = dict(zip(names, positions, strict=True))
    arm = tuple(by_name[name] for name in layout.arm_joint_names)
    external = tuple(
        ExternalAxisValue(by_name[spec.joint_name], spec.kind) for spec in layout.external_axes
    )
    return arm, external


def _seed_joints(
    cart: CartesianWaypointPoly, layout: ExternalAxisLayout, move_index: int
) -> tuple[float, ...] | None:
    """Return radians in controller order, or `None` for an absent seed."""
    seed = cart.getSeed()
    pos = _to_tuple(seed.position)
    names = tuple(jid.name() for jid in seed.joint_ids)
    # Only positions determine controller posture. Check supplied metadata before dropping it.
    for field, values in (
        ("velocity", seed.velocity),
        ("acceleration", seed.acceleration),
        ("effort", seed.effort),
    ):
        if not values.size:
            continue
        if len(values) != len(names):
            raise InvalidSeedFieldError(
                move_index, field, f"has {len(values)} values for {len(names)} joints"
            )
        _require_finite(names, _to_tuple(values), move_index, f"seed {field}")
    if not math.isfinite(seed.time):
        raise InvalidSeedFieldError(move_index, "time", f"must be finite, got {seed.time} s")
    if not names and not pos:
        return None
    arm, _ = _split_external(names, pos, layout, move_index, "seed position")
    return arm


def _to_tuple(values: NDArray[np.float64]) -> tuple[float, ...]:
    """Read the values of a native joint vector in their supplied units."""
    return tuple(float(v) for v in values)
