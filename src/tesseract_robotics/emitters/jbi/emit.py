"""Public JBI emission: `CompositeInstruction` to `EmittedProgram`."""

from __future__ import annotations

from collections.abc import Mapping, Sequence

from tesseract_robotics.command_language import CompositeInstruction

from ..core.backend import drive
from ..core.frames import FrameBinding
from ..core.identity import EmitIdentity
from ..core.lowering import lower
from ..core.program import EmittedProgram
from .backend import JbiBackend
from .profile import JbiProfile
from .syntax import JbiPulseCalibration


def emit_jbi(
    composite: CompositeInstruction,
    profiles: Mapping[str, JbiProfile],
    *,
    frames: FrameBinding[int, int],
    calibration: JbiPulseCalibration,
    joint_order: Sequence[str] | None = None,
    program_name: str | None = None,
) -> EmittedProgram:
    """Emit a Yaskawa Motoman INFORM `.jbi` from a tesseract `CompositeInstruction`.

    Args:
        composite: `JointWaypoint` moves, waits, timers and numbered digital
            or analog outputs. Cartesian moves raise.
            The default TrajOpt pipeline returns unsupported `StateWaypoint` samples.
        joint_order: Six arm names in controller order, defaulting to `joint_1`
            through `joint_6`. Calibration follows this same order.
        profiles: tesseract profile name to `JbiProfile`; every move's profile
            must be present.
        frames: Binding of TCP frames to tool numbers (build with `jbi_frames`).
        calibration: Per-axis pulse calibration of the robot.
        program_name: JBI job name (`//NAME`); defaults to the composite description.

    Returns:
        One `<name>.jbi` file. The identity is on `EmittedProgram.identity` only:
        its lines exceed INFORM's 32-character comment limit.

    Raises:
        EmptyProgramError: no leaf instructions.
        MissingProfileError: a move's profile is absent from `profiles`.
        UnboundFrameError: a move's TCP frame is not in `frames`.
        ToolConflictError: moves bind to more than one tool.
        InvalidLayoutError: invalid controller order.
        UncoordinatedTargetError: a target or seed does not match the axis order.
        NonFiniteAxisValueError: an axis value is NaN or infinite.
        InvalidSeedFieldError: a seed field has an invalid length or time.
        UnsupportedInstructionError: state or Cartesian waypoints, tool changes,
            named signals, analog values outside the AOUT range.
        IdentifierError: the job name is not legal.
    """
    ir = lower(composite, joint_order=joint_order)
    name = program_name or ir.name
    identity = EmitIdentity.build(
        ir,
        profiles_repr=repr((sorted(profiles.items()), sorted(frames.tools.items()), calibration)),
    )
    backend = JbiBackend(
        profiles=profiles, frames=frames, calibration=calibration, program_name=name
    )
    return EmittedProgram(identity=identity, files=drive(ir, backend))
