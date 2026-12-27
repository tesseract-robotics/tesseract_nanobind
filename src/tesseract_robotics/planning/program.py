"""
Motion program builder with automatic poly-type wrapping.

Provides a fluent builder API for constructing motion programs without
needing to manually wrap waypoints and instructions in poly types.

Example:
    ```python
    from tesseract_robotics.planning import (
        MotionProgram,
        JointTarget,
        CartesianTarget,
        Pose,
    )

    # Build a program with fluent API
    program = (MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        .add_target(JointTarget([0, 0, 0, 0, 0, 0]))
        .move_to(CartesianTarget(Pose.from_xyz(0.5, 0, 0.5)))
        .move_to(JointTarget([0.5, 0, 0, 0, 0, 0]))
    )

    # Access underlying CompositeInstruction for low-level API; joint targets without
    # names take them from here
    joint_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
    composite = program.to_composite_instruction(joint_names)
    ```
"""

from __future__ import annotations

import copy
from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum, auto
from typing import Self, overload

import numpy as np
from numpy.typing import ArrayLike

from tesseract_robotics.command_language import (
    DEFAULT_PROFILE_KEY,
    CartesianWaypoint,
    CartesianWaypointPoly,
    CompositeInstruction,
    JointWaypoint,
    JointWaypointPoly,
    MoveInstruction,
    MoveInstructionPoly,
    MoveInstructionType,
    StateWaypoint,
    StateWaypointPoly,
)
from tesseract_robotics.common import Isometry3d, ManipulatorInfo
from tesseract_robotics.planning._joint_vectors import joint_order, joint_vector
from tesseract_robotics.planning.errors import EmptyProgramError, InvalidTargetError
from tesseract_robotics.planning.transforms import Pose


class MoveType(Enum):
    """Motion type for move instructions."""

    FREESPACE = auto()  # Point-to-point, collision-free
    LINEAR = auto()  # Linear interpolation in Cartesian space
    CIRCULAR = auto()  # Circular interpolation in Cartesian space


def _instruction_type(move_type: MoveType) -> MoveInstructionType:
    """The low-level move instruction type of a `MoveType`."""
    if move_type == MoveType.LINEAR:
        return MoveInstructionType.LINEAR
    if move_type == MoveType.CIRCULAR:
        return MoveInstructionType.CIRCULAR
    return MoveInstructionType.FREESPACE


@dataclass
class CartesianTarget:
    """
    Cartesian waypoint target (pose in Cartesian space).

    Attributes:
        pose: Target pose of the TCP in the program's working frame. An `Isometry3d` is
            converted to a `Pose`.
        move_type: Motion type (FREESPACE, LINEAR or CIRCULAR)
        profile: Motion profile name; None inherits the program's profile

    Raises:
        InvalidTargetError: `pose` is not an `Isometry3d`.

    Example:
        ```python
        # From a Pose
        target = CartesianTarget(Pose.from_xyz(0.5, 0, 0.5))

        # From position and scalar-last quaternion [qx, qy, qz, qw]
        target = CartesianTarget.from_xyz_quat([0.5, 0, 0.5], [0, 0, 0.707, 0.707])

        # Linear motion on a named profile
        target = CartesianTarget(
            Pose.from_xyz(0.5, 0, 0.5),
            move_type=MoveType.LINEAR,
            profile="CARTESIAN",
        )
        ```
    """

    pose: Pose
    move_type: MoveType = MoveType.FREESPACE
    profile: str | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.pose, Isometry3d):
            raise InvalidTargetError(
                f"CartesianTarget.pose must be a Pose or Isometry3d, got {type(self.pose).__name__}; "
                f"build one with CartesianTarget.from_xyz_quat(position, quaternion)"
            )
        if not isinstance(self.pose, Pose):
            self.pose = Pose(self.pose)

    @overload
    @classmethod
    def from_xyz_quat(
        cls,
        position: ArrayLike,
        quaternion: ArrayLike,
        /,
        *,
        move_type: MoveType = MoveType.FREESPACE,
        profile: str | None = None,
    ) -> Self: ...
    @overload
    @classmethod
    def from_xyz_quat(
        cls,
        x: float,
        y: float,
        z: float,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
        /,
        *,
        move_type: MoveType = MoveType.FREESPACE,
        profile: str | None = None,
    ) -> Self: ...
    @classmethod
    def from_xyz_quat(  # pyright: ignore[reportInconsistentOverload]
        cls,
        *args: ArrayLike,
        move_type: MoveType = MoveType.FREESPACE,
        profile: str | None = None,
    ) -> Self:
        """Target from position `[x, y, z]` and scalar-last quaternion `[qx, qy, qz, qw]`.

        Two calling conventions, as `Pose.from_xyz_quat`: `(position, quaternion)` or
        `(x, y, z, qx, qy, qz, qw)`.

        Raises:
            TypeError: wrong number of arguments.
            InvalidArrayShapeError: position or quaternion has the wrong number of elements.
            DegenerateRotationError: the quaternion is too short to normalise.
        """
        return cls(Pose.from_xyz_quat(*args), move_type=move_type, profile=profile)

    def to_waypoint(self) -> CartesianWaypoint:
        """Convert to low-level CartesianWaypoint."""
        return CartesianWaypoint(self.pose)

    def _get_move_type(self) -> MoveInstructionType:
        """Get low-level move instruction type."""
        return _instruction_type(self.move_type)


@dataclass
class JointTarget:
    """
    Joint waypoint target (joint positions).

    Attributes:
        positions: Target joint positions (radians for revolute joints)
        names: Order of the input positions. Defaults to the program order, then the robot group.
        move_type: Motion type (FREESPACE or LINEAR)
        profile: Motion profile name; None inherits the program's profile

    Example:
        # Just positions (names from robot)
        target = JointTarget([0, 0, 0, -1.57, 0, 0])

        # With explicit names
        target = JointTarget(
            positions=[0, 0, 0, -1.57, 0, 0],
            names=["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"],
        )
    """

    positions: ArrayLike
    names: list[str] | None = None
    move_type: MoveType = MoveType.FREESPACE
    profile: str | None = None

    def __post_init__(self) -> None:
        self.positions = np.asarray(self.positions, dtype=np.float64)

    def to_waypoint(self, joint_names: list[str] | None = None) -> JointWaypoint:
        """
        Convert to low-level JointWaypoint.

        Args:
            joint_names: Joint names to use if not set on target
        """
        return self._waypoint(*joint_order(self.names if self.names is not None else joint_names))

    def _waypoint(self, names: list[str], columns: list[int] | None) -> JointWaypoint:
        return JointWaypoint(names, joint_vector(self.positions, "positions", names, columns))

    def _get_move_type(self) -> MoveInstructionType:
        return _instruction_type(self.move_type)


@dataclass
class StateTarget:
    """
    State waypoint target (joint positions with optional velocities/accelerations).

    Used for time-parameterized trajectories or when specifying full state.

    Attributes:
        positions: Joint positions
        names: Order of all input vectors. Defaults to the program order, then the robot group.
        velocities: Optional joint velocities
        accelerations: Optional joint accelerations
        time: Optional timestamp
        move_type: Motion type
        profile: Motion profile name; None inherits the program's profile
    """

    positions: ArrayLike
    names: list[str] | None = None
    velocities: ArrayLike | None = None
    accelerations: ArrayLike | None = None
    time: float | None = None
    move_type: MoveType = MoveType.FREESPACE
    profile: str | None = None

    def __post_init__(self) -> None:
        self.positions = np.asarray(self.positions, dtype=np.float64)
        if self.velocities is not None:
            self.velocities = np.asarray(self.velocities, dtype=np.float64)
        if self.accelerations is not None:
            self.accelerations = np.asarray(self.accelerations, dtype=np.float64)

    def to_waypoint(self, joint_names: list[str] | None = None) -> StateWaypoint:
        """Convert to low-level StateWaypoint."""
        return self._waypoint(*joint_order(self.names if self.names is not None else joint_names))

    def _waypoint(self, names: list[str], columns: list[int] | None) -> StateWaypoint:
        wp = StateWaypoint(names, joint_vector(self.positions, "positions", names, columns))
        if self.velocities is not None:
            wp.setVelocity(joint_vector(self.velocities, "velocities", names, columns))
        if self.accelerations is not None:
            wp.setAcceleration(joint_vector(self.accelerations, "accelerations", names, columns))
        if self.time is not None:
            if not np.isfinite(self.time) or self.time < 0:
                raise InvalidTargetError(f"Expected a finite nonnegative time, got {self.time} s")
            wp.setTime(self.time)
        return wp

    def _get_move_type(self) -> MoveInstructionType:
        return _instruction_type(self.move_type)


# Any target type
type Target = CartesianTarget | JointTarget | StateTarget


class MotionProgram:
    """
    Fluent builder for motion programs.

    Provides a high-level API for building motion programs with automatic
    poly-type wrapping. Supports chaining with method calls.

    Attributes:
        group_name: Kinematic group name (e.g., "manipulator")
        tcp_frame: Link the TCP is attached to
        working_frame: Link Cartesian targets are relative to
        tcp_offset: Offset from `tcp_frame` (named TCP or Isometry3d), or None for identity
        profile: Profile of every target that sets none
        targets: List of motion targets

    Example:
        ```python
        # Build program with chained calls
        program = (MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
            .add_target(JointTarget([0, 0, 0, 0, 0, 0]))
            .move_to(CartesianTarget(Pose.from_xyz(0.5, 0, 0.5)))
            .linear_to(CartesianTarget(Pose.from_xyz(0.5, 0.2, 0.5)))
            .move_to(JointTarget([0, 0, 0, 0, 0, 0]))
        )

        # Or add targets individually
        program = MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link")
        program.add_target(JointTarget([0, 0, 0, 0, 0, 0]))
        program.add_target(CartesianTarget(pose))
        ```
    """

    def __init__(
        self,
        group_name: str,
        tcp_frame: str,
        working_frame: str,
        profile: str = DEFAULT_PROFILE_KEY,
        *,
        tcp_offset: str | Isometry3d | None = None,
    ):
        """
        Initialize motion program builder.

        The TCP is `tcp_frame * tcp_offset`; see
        how a named offset resolves: `Environment.findTCPOffset`.

        Args:
            group_name: Kinematic group name
            tcp_frame: Link the TCP is attached to (e.g. "tool0")
            working_frame: Link Cartesian targets are relative to (e.g. "base_link")
            profile: Profile name of every target that sets none
            tcp_offset: Offset from `tcp_frame`: a named TCP (SRDF `group_tcps` of this group,
                or a find-TCP callback), resolved by the environment at plan time, or an
                `Isometry3d`. None leaves upstream's default, identity.
        """
        self.group_name = group_name
        self.tcp_frame = tcp_frame
        self.working_frame = working_frame
        self.tcp_offset = tcp_offset
        self.profile = profile
        self._targets: list[Target] = []
        self._joint_names: list[str] | None = None

    def set_joint_names(self, names: list[str]) -> MotionProgram:
        """
        Set the input order for joint and state targets that omit their own names.

        Args:
            names: List of joint names

        Returns:
            Self for chaining
        """
        self._joint_names = names
        return self

    def move_to(self, target: Target) -> MotionProgram:
        """
        Add a freespace motion to target.

        Sets target move_type to FREESPACE.

        Args:
            target: Motion target

        Returns:
            Self for chaining
        """
        t = copy.copy(target)
        t.move_type = MoveType.FREESPACE
        return self.add_target(t)

    def linear_to(self, target: Target) -> MotionProgram:
        """
        Add a linear motion to target.

        Sets target move_type to LINEAR.

        Args:
            target: Motion target

        Returns:
            Self for chaining
        """
        t = copy.copy(target)
        t.move_type = MoveType.LINEAR
        return self.add_target(t)

    def circular_to(self, target: Target) -> MotionProgram:
        """
        Add a circular motion to target.

        Sets target move_type to CIRCULAR.

        Args:
            target: Motion target

        Returns:
            Self for chaining
        """
        t = copy.copy(target)
        t.move_type = MoveType.CIRCULAR
        return self.add_target(t)

    def add_target(self, target: Target) -> MotionProgram:
        """
        Add a target to the program.

        Args:
            target: Motion target (CartesianTarget, JointTarget, or StateTarget)

        Returns:
            Self for chaining
        """
        self._targets.append(target)
        return self

    def add_targets(self, targets: Sequence[Target]) -> MotionProgram:
        """
        Add multiple targets to the program.

        Args:
            targets: Sequence of motion targets

        Returns:
            Self for chaining
        """
        self._targets.extend(targets)
        return self

    @property
    def targets(self) -> list[Target]:
        """Get list of motion targets."""
        return self._targets

    def __len__(self) -> int:
        """Return number of targets in program."""
        return len(self._targets)

    def to_composite_instruction(
        self,
        joint_names: list[str] | None = None,
    ) -> CompositeInstruction:
        """
        Convert to low-level CompositeInstruction.

        Handles all poly-type wrapping automatically. The composite's ManipulatorInfo carries
        the program's group, frames and TCP offset unchanged.

        Args:
            joint_names: Group order for the output and default input order when neither the
                target nor the program gives one. Omit to keep each target's input order.

        Returns:
            CompositeInstruction ready for planning

        Raises:
            EmptyProgramError: The program has no targets.
            JointNamesRequiredError: A joint or state target has no names and none are given.
            JointNamesTypeError: A joint name or list of names is malformed.
            DuplicateJointError: An axis occurs more than once.
            JointNotFoundError: A target names an axis outside the group.
            JointCountMismatchError: A group axis is missing or a vector has the wrong length.
            NonFiniteJointValueError: A joint vector contains infinity or NaN.
            InvalidTargetError: A state timestamp is negative or nonfinite.
        """
        if not self._targets:
            raise EmptyProgramError("Program has no targets")

        if joint_names is not None:
            joint_names, _ = joint_order(joint_names)

        manip_info = ManipulatorInfo(self.group_name, self.working_frame, self.tcp_frame)
        if self.tcp_offset is not None:
            manip_info.tcp_offset = self.tcp_offset

        # Create composite instruction
        program = CompositeInstruction(self.profile)
        program.setManipulatorInfo(manip_info)

        # Add each target as a move instruction
        for target in self._targets:
            instruction = self._target_to_instruction(target, joint_names)
            wrapped = MoveInstructionPoly(instruction)
            program.push_back(wrapped)

        return program

    def _target_to_instruction(
        self,
        target: Target,
        joint_names: list[str] | None,
    ) -> MoveInstruction:
        """Convert a target to a MoveInstruction with wrapped waypoint."""
        profile = target.profile if target.profile is not None else self.profile
        move_type = target._get_move_type()

        if isinstance(target, CartesianTarget):
            return MoveInstruction(CartesianWaypointPoly(target.to_waypoint()), move_type, profile)

        default = self._joint_names if self._joint_names is not None else joint_names
        source = target.names if target.names is not None else default
        names, columns = joint_order(source, joint_names)
        if isinstance(target, JointTarget):
            return MoveInstruction(
                JointWaypointPoly(target._waypoint(names, columns)), move_type, profile
            )
        return MoveInstruction(
            StateWaypointPoly(target._waypoint(names, columns)), move_type, profile
        )

    def __repr__(self) -> str:
        return f"MotionProgram(group={self.group_name!r}, targets={len(self._targets)})"
