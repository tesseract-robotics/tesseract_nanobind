"""Public URScript emission: `CompositeInstruction` to `EmittedProgram`."""

from __future__ import annotations

from collections.abc import Mapping, Sequence

from tesseract_robotics.command_language import CompositeInstruction
from tesseract_robotics.planning.transforms import Pose

from ..core.backend import drive
from ..core.frames import FrameBinding
from ..core.identity import EmitIdentity
from ..core.lowering import lower
from ..core.program import EmittedProgram
from .backend import UrScriptBackend
from .profile import UrScriptProfile


def _pose_items(mapping: Mapping[str, Pose]) -> list[tuple[str, list[list[float]]]]:
    return sorted((k, v.matrix.round(9).tolist()) for k, v in mapping.items())


def emit_urscript(
    composite: CompositeInstruction,
    profiles: Mapping[str, UrScriptProfile],
    *,
    frames: FrameBinding[Pose, Pose],
    joint_order: Sequence[str] | None = None,
    program_name: str | None = None,
) -> EmittedProgram:
    """Emit a Universal Robots `.script` from a tesseract `CompositeInstruction`.

    Args:
        composite: `JointWaypoint` moves, LINEAR or seeded FREESPACE
            `CartesianWaypoint` moves, waits, timers and numbered digital or analog outputs.
            The default TrajOpt pipeline returns unsupported `StateWaypoint` samples.
        joint_order: Six arm names in controller order, defaulting to `joint_1`
            through `joint_6`.
        profiles: tesseract profile name to `UrScriptProfile`; every move's
            profile must be present.
        frames: Binding of working frames to feature poses and TCP frames to
            flange-to-TCP poses (build with `ur_frames`).
        program_name: URScript `def` name; defaults to the composite description.

    Returns:
        One `<name>.script` file; the identity header is the first `#` comment
        lines of the `def` body.

    Raises:
        EmptyProgramError: no leaf instructions.
        MissingProfileError: a move's profile is absent from `profiles`.
        UnboundFrameError: a move's frame is not in `frames`.
        MissingConfigurationError: a FREESPACE Cartesian move without seed joints.
        InvalidLayoutError: invalid controller order.
        UncoordinatedTargetError: a target or seed does not match the axis order.
        NonFiniteAxisValueError: an axis value is NaN or infinite.
        InvalidSeedFieldError: a seed field has an invalid length or time.
        UnsupportedInstructionError: state waypoints, CIRCULAR Cartesian moves,
            tool changes, named signals,
            analog values outside `set_standard_analog_out`'s range.
        IdentifierError: the program name is not a legal URScript identifier.
    """
    ir = lower(composite, joint_order=joint_order)
    name = program_name or ir.name
    identity = EmitIdentity.build(
        ir,
        profiles_repr=repr(
            (sorted(profiles.items()), _pose_items(frames.work_frames), _pose_items(frames.tools))
        ),
    )
    backend = UrScriptBackend(
        profiles=profiles, frames=frames, program_name=name, identity=identity
    )
    return EmittedProgram(identity=identity, files=drive(ir, backend))
