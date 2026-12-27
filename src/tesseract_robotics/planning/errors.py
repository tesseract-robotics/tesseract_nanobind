"""Named exceptions of the planning API, one per failure mode.

Each subclasses the builtin its failure belongs to, so `except ValueError` still catches a bad
argument, while a caller that cares tells the modes apart by type.
"""

from __future__ import annotations

from tesseract_robotics.common import NonFiniteJointValueError as NonFiniteJointValueError


class ResourceNotFoundError(FileNotFoundError):
    """A URDF, SRDF or mesh resource URL or path does not resolve to a file."""


class EnvironmentInitError(RuntimeError):
    """`Environment.init` rejected a URDF / SRDF pair."""


class EnvironmentCommandError(RuntimeError):
    """The environment refused a command (add / remove / move link, collision matrix, margin)."""


class InvalidEnvironmentError(TypeError):
    """`Robot` was handed something that is not an initialised `Environment`."""


class JointNotFoundError(KeyError):
    """A joint name is not among a state's joints, or not an active joint of the environment."""


class JointNamesRequiredError(ValueError):
    """Joint positions were given without the joint names that order them."""


class JointCountMismatchError(ValueError):
    """Joint positions and joint names differ in length."""


class JointNamesTypeError(TypeError):
    """Joint names are not a sequence of `str` or `JointId`."""


class AmbiguousJointNamesError(ValueError):
    """Joint names were given next to a mapping, which already names its joints."""


class DuplicateJointError(ValueError):
    """The same joint was given more than once."""


class JointValueTypeError(TypeError):
    """Joint values are not real numbers."""


class NoContactManagerError(RuntimeError):
    """The environment has no discrete contact manager: its SRDF configures no plugins."""


class IKNoSolutionError(RuntimeError):
    """Inverse kinematics found no joint configuration for a pose."""


class UnknownJointGroupError(KeyError):
    """The program names a joint group absent from the environment."""


class TCPOffsetError(ValueError):
    """The requested TCP offset cannot be resolved to a finite, right-handed transform."""


class InvalidTrajectoryPointError(ValueError):
    """A trajectory entry is not a planned state or has an invalid timestamp."""


class EmptyProgramError(ValueError):
    """A motion program has no targets."""


class GoalValidationError(RuntimeError):
    """A plan failed, lost requested moves or missed a hard goal."""


class GoalConfigurationError(ValueError):
    """The request, correspondence or hard constraints cannot be established."""


class UnsupportedTrajectoryWaypointError(RuntimeError):
    """A pipeline returned a move without a planned joint state."""


class InvalidTargetError(ValueError):
    """A motion target is built from inconsistent or missing fields."""


class InvalidArrayShapeError(ValueError):
    """A vector or matrix argument does not have the required shape."""


class DegenerateRotationError(ValueError):
    """An axis or quaternion is too short to normalise."""


class MeshLoadError(RuntimeError):
    """A mesh file loaded no geometry."""


class AmbiguousMeshError(ValueError):
    """A mesh file holds several meshes where one geometry is required."""


class ConflictingExecutorError(ValueError):
    """Both `num_threads` and a pre-built executor were given."""


class InvalidThreadCountError(ValueError):
    """A thread count is fewer than 1 thread."""


class InvalidInFlightLimitError(ValueError):
    """The number of outstanding motion programs must be a positive integer."""


class InvalidProgramSequenceError(TypeError):
    """A batch is unordered or contains something other than a motion program."""


class PlanEachFromWorkerError(RuntimeError):
    """A callback tried to orchestrate a batch on its own Taskflow executor."""


class UnknownPipelineError(ValueError):
    """A pipeline name is not among the factory's configured task nodes."""


class PipelineLayoutError(RuntimeError):
    """A pipeline lacks the `program` input / output port the composer binds."""


class NoDefaultProfilesError(ValueError):
    """No default profiles are defined for a pipeline; pass `profiles=` explicitly."""


class PipelineWarmupError(RuntimeError):
    """A pipeline named for warmup does not load."""


class ConflictingProfileArgumentsError(ValueError):
    """A full profile override was combined with arguments that configure the same profile."""


class InvalidProfileArgumentError(ValueError):
    """A profile helper argument is out of range (planner count, planning time, ...)."""


class UninitializedEnvironmentError(ValueError):
    """An `Environment` that has not been initialised, or was cleared."""
