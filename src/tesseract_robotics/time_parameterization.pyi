"""tesseract_time_parameterization Python bindings"""

from collections.abc import Sequence
from typing import Annotated, overload

import numpy
from numpy.typing import NDArray

import tesseract_robotics.command_language
import tesseract_robotics.common
import tesseract_robotics.environment
import tesseract_robotics.scene_graph
import tesseract_robotics.state_solver


class StaleTrajectoryError(RuntimeError):
    """
    The program changed after the InstructionsTrajectory was built; build a new one.
    """

class InstructionsTrajectory:
    def __init__(self, program: tesseract_robotics.command_language.CompositeInstruction) -> None:
        """
        Build a trajectory view over the move instructions of `program`.

        The trajectory keeps `program` alive and reads and writes its waypoints in place
        (`setData` changes `program`). Once instructions are appended, inserted or erased
        in `program`, every method raises `StaleTrajectoryError`: build a new
        trajectory. Each call re-flattens `program`, O(number of instructions).

        Raises:
            StaleTrajectoryError: on any method call after `program` changed (a `RuntimeError`).
            IndexError: an index method got `i` outside `[0, size())`; negative `i` is not wrapped.
        """

    def getPosition(self, i: int) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Joint positions of waypoint `i`."""

    def getVelocity(self, i: int) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Joint velocities of waypoint `i`."""

    def getAcceleration(self, i: int) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Joint accelerations of waypoint `i`."""

    def getTimeFromStart(self, i: int) -> float:
        """Time of waypoint `i` from the start [s]."""

    def setData(self, i: int, velocity: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], acceleration: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], time: float) -> None:
        """
        Write velocity, acceleration and time from start [s] into waypoint `i`.
        """

    def size(self) -> int:
        """The number of waypoints."""

    def dof(self) -> int:
        """The number of joints per waypoint."""

    def empty(self) -> bool:
        """True if there is no waypoint."""

    def isTimeStrictlyIncreasing(self) -> bool:
        """True if every waypoint's time is above the previous one's."""

class TimeOptimalTrajectoryGenerationCompositeProfile(tesseract_robotics.command_language.Profile):
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, max_velocity_scaling_factor: float, max_acceleration_scaling_factor: float, path_tolerance: float, min_angle_change: float) -> None: ...

    @property
    def override_limits(self) -> bool:
        """
        Use `velocity_limits` / `acceleration_limits` (/ `jerk_limits`) instead of the joint group's.
        """

    @override_limits.setter
    def override_limits(self, arg: bool, /) -> None: ...

    @property
    def velocity_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]:
        """
        Per-joint (lower, upper) velocity limits [m/s or rad/s], used when `override_limits`.
        """

    @velocity_limits.setter
    def velocity_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def acceleration_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]:
        """
        Per-joint (lower, upper) acceleration limits [m/s² or rad/s²], used when `override_limits`.
        """

    @acceleration_limits.setter
    def acceleration_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def max_velocity_scaling_factor(self) -> float:
        """Fraction of the velocity limits to plan with, in (0, 1]."""

    @max_velocity_scaling_factor.setter
    def max_velocity_scaling_factor(self, arg: float, /) -> None: ...

    @property
    def max_acceleration_scaling_factor(self) -> float:
        """Fraction of the acceleration limits to plan with, in (0, 1]."""

    @max_acceleration_scaling_factor.setter
    def max_acceleration_scaling_factor(self, arg: float, /) -> None: ...

    @property
    def path_tolerance(self) -> float:
        """
        How far the path may deviate from the waypoints where TOTG blends them [rad or m, joint space].
        """

    @path_tolerance.setter
    def path_tolerance(self, arg: float, /) -> None: ...

    @property
    def min_angle_change(self) -> float:
        """Smallest direction change [rad] TOTG treats as a corner to blend."""

    @min_angle_change.setter
    def min_angle_change(self, arg: float, /) -> None: ...

    @staticmethod
    def createKey() -> int:
        """The key every profile of this class carries in a ProfileDictionary."""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class IterativeSplineParameterizationCompositeProfile(tesseract_robotics.command_language.Profile):
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, max_velocity_scaling_factor: float, max_acceleration_scaling_factor: float) -> None: ...

    @property
    def add_points(self) -> bool:
        """
        Add points between the first two and the last two waypoints for smoother start and end.
        """

    @add_points.setter
    def add_points(self, arg: bool, /) -> None: ...

    @property
    def override_limits(self) -> bool:
        """
        Use `velocity_limits` / `acceleration_limits` (/ `jerk_limits`) instead of the joint group's.
        """

    @override_limits.setter
    def override_limits(self, arg: bool, /) -> None: ...

    @property
    def velocity_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]:
        """
        Per-joint (lower, upper) velocity limits [m/s or rad/s], used when `override_limits`.
        """

    @velocity_limits.setter
    def velocity_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def acceleration_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]:
        """
        Per-joint (lower, upper) acceleration limits [m/s² or rad/s²], used when `override_limits`.
        """

    @acceleration_limits.setter
    def acceleration_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def max_velocity_scaling_factor(self) -> float:
        """Fraction of the velocity limits to plan with, in (0, 1]."""

    @max_velocity_scaling_factor.setter
    def max_velocity_scaling_factor(self, arg: float, /) -> None: ...

    @property
    def max_acceleration_scaling_factor(self) -> float:
        """Fraction of the acceleration limits to plan with, in (0, 1]."""

    @max_acceleration_scaling_factor.setter
    def max_acceleration_scaling_factor(self, arg: float, /) -> None: ...

    @property
    def minimum_time_delta(self) -> float:
        """Smallest time step between waypoints [s]."""

    @minimum_time_delta.setter
    def minimum_time_delta(self, arg: float, /) -> None: ...

    @staticmethod
    def createKey() -> int:
        """The key every profile of this class carries in a ProfileDictionary."""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class IterativeSplineParameterizationMoveProfile(tesseract_robotics.command_language.Profile):
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, max_velocity_scaling_factor: float, max_acceleration_scaling_factor: float) -> None: ...

    @property
    def max_velocity_scaling_factor(self) -> float:
        """Fraction of the velocity limits to plan with, in (0, 1]."""

    @max_velocity_scaling_factor.setter
    def max_velocity_scaling_factor(self, arg: float, /) -> None: ...

    @property
    def max_acceleration_scaling_factor(self) -> float:
        """Fraction of the acceleration limits to plan with, in (0, 1]."""

    @max_acceleration_scaling_factor.setter
    def max_acceleration_scaling_factor(self, arg: float, /) -> None: ...

    @staticmethod
    def createKey() -> int:
        """The key every profile of this class carries in a ProfileDictionary."""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class TimeParameterization:
    def getName(self) -> str:
        """The name this parameterization registers its profiles under."""

    def compute(self, composite_instruction: tesseract_robotics.command_language.CompositeInstruction, env: tesseract_robotics.environment.Environment, profiles: tesseract_robotics.command_language.ProfileDictionary) -> bool: ...

class TimeOptimalTrajectoryGeneration(TimeParameterization):
    def __init__(self, name: str = 'TOTG') -> None: ...

class IterativeSplineParameterization(TimeParameterization):
    def __init__(self, name: str = 'ISP') -> None: ...

class ConstantTCPSpeedParameterizationCompositeProfile(tesseract_robotics.command_language.Profile):
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, max_translational_velocity: float, max_rotational_velocity: float, max_translational_acceleration: float, max_rotational_acceleration: float, max_velocity_scaling_factor: float = 1.0, max_acceleration_scaling_factor: float = 1.0) -> None: ...

    @property
    def max_translational_velocity(self) -> float:
        """TCP speed limit [m/s]."""

    @max_translational_velocity.setter
    def max_translational_velocity(self, arg: float, /) -> None: ...

    @property
    def max_rotational_velocity(self) -> float:
        """TCP angular speed limit [rad/s]."""

    @max_rotational_velocity.setter
    def max_rotational_velocity(self, arg: float, /) -> None: ...

    @property
    def max_translational_acceleration(self) -> float:
        """TCP acceleration limit [m/s²]."""

    @max_translational_acceleration.setter
    def max_translational_acceleration(self, arg: float, /) -> None: ...

    @property
    def max_rotational_acceleration(self) -> float:
        """TCP angular acceleration limit [rad/s²]."""

    @max_rotational_acceleration.setter
    def max_rotational_acceleration(self, arg: float, /) -> None: ...

    @property
    def max_velocity_scaling_factor(self) -> float:
        """Fraction of the velocity limits to plan with, in (0, 1]."""

    @max_velocity_scaling_factor.setter
    def max_velocity_scaling_factor(self, arg: float, /) -> None: ...

    @property
    def max_acceleration_scaling_factor(self) -> float:
        """Fraction of the acceleration limits to plan with, in (0, 1]."""

    @max_acceleration_scaling_factor.setter
    def max_acceleration_scaling_factor(self, arg: float, /) -> None: ...

    @staticmethod
    def createKey() -> int:
        """The key every profile of this class carries in a ProfileDictionary."""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class ConstantTCPSpeedParameterization(TimeParameterization):
    """
    Time the offset TCP relative to ManipulatorInfo.working_frame, including a moving workpiece.
    """

    def __init__(self, name: str = 'ConstantTCPSpeed') -> None: ...

class RuckigTrajectorySmoothingCompositeProfile(tesseract_robotics.command_language.Profile):
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, duration_extension_fraction: float, max_duration_extension_factor: float) -> None: ...

    @property
    def duration_extension_fraction(self) -> float:
        """Fraction by which each retry stretches the segment durations."""

    @duration_extension_fraction.setter
    def duration_extension_fraction(self, arg: float, /) -> None: ...

    @property
    def max_duration_extension_factor(self) -> float:
        """Largest total stretch before smoothing gives up."""

    @max_duration_extension_factor.setter
    def max_duration_extension_factor(self, arg: float, /) -> None: ...

    @property
    def override_limits(self) -> bool:
        """
        Use `velocity_limits` / `acceleration_limits` (/ `jerk_limits`) instead of the joint group's.
        """

    @override_limits.setter
    def override_limits(self, arg: bool, /) -> None: ...

    @property
    def velocity_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]:
        """
        Per-joint (lower, upper) velocity limits [m/s or rad/s], used when `override_limits`.
        """

    @velocity_limits.setter
    def velocity_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def acceleration_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]:
        """
        Per-joint (lower, upper) acceleration limits [m/s² or rad/s²], used when `override_limits`.
        """

    @acceleration_limits.setter
    def acceleration_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def jerk_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]:
        """
        Per-joint (lower, upper) jerk limits [m/s³ or rad/s³], used when `override_limits`.
        """

    @jerk_limits.setter
    def jerk_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @staticmethod
    def createKey() -> int:
        """The key every profile of this class carries in a ProfileDictionary."""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class RuckigTrajectorySmoothing(TimeParameterization):
    def __init__(self, name: str = 'RuckigTrajectorySmoothing') -> None: ...

class ToppraCompositeProfile(tesseract_robotics.command_language.Profile):
    def __init__(self) -> None: ...

    @property
    def override_limits(self) -> bool:
        """
        Use `velocity_limits` / `acceleration_limits` instead of the joint group's.
        """

    @override_limits.setter
    def override_limits(self, arg: bool, /) -> None: ...

    @property
    def velocity_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]:
        """
        Per-joint (lower, upper) velocity limits [m/s or rad/s], used when `override_limits`.
        """

    @velocity_limits.setter
    def velocity_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def acceleration_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]:
        """
        Per-joint (lower, upper) acceleration limits [m/s² or rad/s²], used when `override_limits`.
        """

    @acceleration_limits.setter
    def acceleration_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def max_velocity_scaling_factor(self) -> float:
        """Fraction of the velocity limits to plan with, in (0, 1]."""

    @max_velocity_scaling_factor.setter
    def max_velocity_scaling_factor(self, arg: float, /) -> None: ...

    @property
    def max_acceleration_scaling_factor(self) -> float:
        """Fraction of the acceleration limits to plan with, in (0, 1]."""

    @max_acceleration_scaling_factor.setter
    def max_acceleration_scaling_factor(self, arg: float, /) -> None: ...

    @property
    def max_translational_velocity(self) -> float:
        """Tool speed limit [m/s]; not enforced unless positive."""

    @max_translational_velocity.setter
    def max_translational_velocity(self, arg: float, /) -> None: ...

    @property
    def max_rotational_velocity(self) -> float:
        """Tool angular speed limit [rad/s]; not enforced unless positive."""

    @max_rotational_velocity.setter
    def max_rotational_velocity(self, arg: float, /) -> None: ...

    @property
    def max_translational_acceleration(self) -> float:
        """Tool acceleration limit [m/s²]; not enforced unless positive."""

    @max_translational_acceleration.setter
    def max_translational_acceleration(self, arg: float, /) -> None: ...

    @property
    def max_rotational_acceleration(self) -> float:
        """
        Tool angular acceleration limit [rad/s²]; not enforced unless positive.
        """

    @max_rotational_acceleration.setter
    def max_rotational_acceleration(self, arg: float, /) -> None: ...

    @property
    def cartesian_acceleration_polygon_sides(self) -> int:
        """
        Sides of the polygon approximating the tool acceleration limit from inside, a multiple of four; a mixed acceleration loses at most 1 - cos(pi / sides) of the limit.
        """

    @cartesian_acceleration_polygon_sides.setter
    def cartesian_acceleration_polygon_sides(self, arg: int, /) -> None: ...

    @property
    def limit_torque(self) -> bool:
        """
        Limit the joint torques, from the rigid-body dynamics of the environment's scene graph (Pinocchio).
        """

    @limit_torque.setter
    def limit_torque(self, arg: bool, /) -> None: ...

    @property
    def torque_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """
        Per-joint torque [Nm] or force [N] limits; empty: the effort limits of the scene graph.
        """

    @torque_limits.setter
    def torque_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def max_torque_scaling_factor(self) -> float:
        """Fraction of the torque limits to plan with, in (0, 1]."""

    @max_torque_scaling_factor.setter
    def max_torque_scaling_factor(self, arg: float, /) -> None: ...

    @property
    def coulomb_friction(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """
        Per-joint Coulomb friction, in the units of the torque limits; empty: none.
        """

    @coulomb_friction.setter
    def coulomb_friction(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def viscous_friction(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Per-joint viscous friction, torque per joint velocity; empty: none."""

    @viscous_friction.setter
    def viscous_friction(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def payload_mass(self) -> float:
        """
        Mass of a payload carried by the tool frame [kg]; none unless positive.
        """

    @payload_mass.setter
    def payload_mass(self, arg: float, /) -> None: ...

    @property
    def payload_center_of_mass(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Centre of mass of the payload in the tool frame [m]."""

    @payload_center_of_mass.setter
    def payload_center_of_mass(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], /) -> None: ...

    @property
    def payload_inertia(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')]:
        """
        Rotational inertia of the payload about its centre of mass, in the tool frame [kg m²].
        """

    @payload_inertia.setter
    def payload_inertia(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def max_path_deviation(self) -> float:
        """
        Largest joint difference [rad] the interpolating spline may stray from the straight segments between waypoints; beyond it the parameterization fails.
        """

    @max_path_deviation.setter
    def max_path_deviation(self, arg: float, /) -> None: ...

    @property
    def max_grid_step(self) -> float:
        """
        Largest step [rad of joint-space path length] between the grid points where the limits are enforced.
        """

    @max_grid_step.setter
    def max_grid_step(self, arg: float, /) -> None: ...

    @property
    def min_angle_change(self) -> float:
        """
        At least one joint must change by more than this [rad] for a waypoint to be kept.
        """

    @min_angle_change.setter
    def min_angle_change(self, arg: float, /) -> None: ...

    @property
    def limit_tolerance(self) -> float:
        """
        How far any limit may be used beyond 1 along the motion, checked also between grid points.
        """

    @limit_tolerance.setter
    def limit_tolerance(self, arg: float, /) -> None: ...

    @property
    def verification_samples(self) -> int:
        """
        Evenly spaced positions between neighbouring grid points at which the limits are checked.
        """

    @verification_samples.setter
    def verification_samples(self, arg: int, /) -> None: ...

    @property
    def max_tightening_rounds(self) -> int:
        """How often the limits may be tightened and the problem solved again."""

    @max_tightening_rounds.setter
    def max_tightening_rounds(self, arg: int, /) -> None: ...

    @property
    def allow_best_effort(self) -> bool:
        """
        Return the trajectory even if a limit is still exceeded after the last round; the excess is logged and reported.
        """

    @allow_best_effort.setter
    def allow_best_effort(self, arg: bool, /) -> None: ...

    @staticmethod
    def createKey() -> int:
        """The key every profile of this class carries in a ProfileDictionary."""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class ToppraMoveProfile(tesseract_robotics.command_language.Profile):
    """
    Tool limits for the stretch of path leading to one move's waypoint, overriding the composite profile's. Not positive: the composite profile's limit; infinity lifts it for this move.
    """

    def __init__(self) -> None: ...

    @property
    def max_translational_velocity(self) -> float:
        """Tool speed limit [m/s]."""

    @max_translational_velocity.setter
    def max_translational_velocity(self, arg: float, /) -> None: ...

    @property
    def max_rotational_velocity(self) -> float:
        """Tool angular speed limit [rad/s]."""

    @max_rotational_velocity.setter
    def max_rotational_velocity(self, arg: float, /) -> None: ...

    @property
    def max_translational_acceleration(self) -> float:
        """Tool acceleration limit [m/s²]."""

    @max_translational_acceleration.setter
    def max_translational_acceleration(self, arg: float, /) -> None: ...

    @property
    def max_rotational_acceleration(self) -> float:
        """Tool angular acceleration limit [rad/s²]."""

    @max_rotational_acceleration.setter
    def max_rotational_acceleration(self, arg: float, /) -> None: ...

    @staticmethod
    def createKey() -> int:
        """The key every profile of this class carries in a ProfileDictionary."""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class ToppraParameterizationReport:
    def __init__(self) -> None: ...

    @property
    def success(self) -> bool:
        """True if velocity, acceleration and time were written to the waypoints."""

    @success.setter
    def success(self, arg: bool, /) -> None: ...

    @property
    def worst_limit_ratio(self) -> float:
        """
        Largest use of any limit along the motion, also between grid points; 1 means a limit is exactly reached.
        """

    @worst_limit_ratio.setter
    def worst_limit_ratio(self, arg: float, /) -> None: ...

    @property
    def worst_limit(self) -> str:
        """The limit that is used most."""

    @worst_limit.setter
    def worst_limit(self, arg: str, /) -> None: ...

    @property
    def tightening_rounds(self) -> int:
        """How often the limits were tightened and the problem solved again."""

    @tightening_rounds.setter
    def tightening_rounds(self, arg: int, /) -> None: ...

class ToppraParameterization(TimeParameterization):
    """
    Time-optimal path parameterization by reachability analysis (TOPP-RA): joint velocity, acceleration and torque limits and tool speed and acceleration limits, verified between grid points. Preserves the path.
    """

    def __init__(self, name: str = 'TOPPRA') -> None: ...

    def computeWithReport(self, composite_instruction: tesseract_robotics.command_language.CompositeInstruction, env: tesseract_robotics.environment.Environment, profiles: tesseract_robotics.command_language.ProfileDictionary) -> ToppraParameterizationReport:
        """
        As compute, and reports how far the limits are used along the resulting motion.
        """

class JointVectorSizeError(ValueError):
    """A joint vector is not numJoints() long."""

class Payload:
    """A rigid body carried by a link, in addition to the link's own inertia."""

    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, link: tesseract_robotics.common.LinkId | str, mass: float, center_of_mass: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float] = ..., inertia: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')] | Sequence[Sequence[float]] = ...) -> None: ...

    @property
    def link(self) -> tesseract_robotics.common.LinkId:
        """The link that carries the body."""

    @link.setter
    def link(self, arg: tesseract_robotics.common.LinkId | str, /) -> None: ...

    @property
    def mass(self) -> float:
        """The mass [kg]; a payload is ignored unless it is positive."""

    @mass.setter
    def mass(self, arg: float, /) -> None: ...

    @property
    def center_of_mass(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """The centre of mass in the frame of the link [m]."""

    @center_of_mass.setter
    def center_of_mass(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], /) -> None: ...

    @property
    def inertia(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')]:
        """
        The rotational inertia about the centre of mass, in the axes of the link frame [kg m²].
        """

    @inertia.setter
    def inertia(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')] | Sequence[Sequence[float]], /) -> None: ...

class RigidBodyDynamics:
    """
    The rigid-body dynamics of a joint group, computed with Pinocchio: the model behind the torque limits of ToppraParameterization. Every link below the base link contributes its inertia; joints outside the group keep the value they have in `state`. Gravity acts along -z of the world frame. Friction is not included.
    """

    def __init__(self, scene_graph: tesseract_robotics.scene_graph.SceneGraph, state: tesseract_robotics.state_solver.SceneState, joint_ids: Sequence[tesseract_robotics.common.JointId | str], base_link: tesseract_robotics.common.LinkId | str, payloads: Sequence[Payload] = []) -> None:
        """
        Build the model; `scene_graph` and `state` are read here and not kept. Raises RuntimeError if a joint is not below `base_link` or is neither revolute, continuous nor prismatic, or if a payload's link is not below `base_link`.
        """

    def numJoints(self) -> int:
        """The number of joints of the group."""

    def getJointIds(self) -> list[tesseract_robotics.common.JointId]:
        """
        Joint order of the input vectors, output efforts and both axes of each derivative.
        """

    def inverseDynamics(self, q: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], v: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], a: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """
        The joint torques [Nm] or forces [N] that produce the acceleration: M(q) a + C(q, v) v + g(q). Raises JointVectorSizeError unless each vector is numJoints() long.
        """

    def inverseDynamicsDerivatives(self, q: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], v: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], a: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]) -> tuple[Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')], Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')], Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]]:
        """
        Analytic (dtau_dq, dtau_dv, dtau_da) of inverseDynamics, each a square matrix in getJointIds() order. The last is the full symmetric joint inertia M(q). Raises JointVectorSizeError unless each vector is numJoints() long.
        """

    def gravity(self, q: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """
        The joint torques [Nm] or forces [N] that hold the group still against gravity: g(q).
        """

class RelativeTCPKinematicsError(RuntimeError):
    """A relative TCP chain could not be built or evaluated."""

class DuplicateGroupJointError(RelativeTCPKinematicsError):
    """The joint order contains a duplicate."""

class UnknownGroupJointError(RelativeTCPKinematicsError):
    """A requested joint is absent from the scene graph."""

class TCPChainParseError(RelativeTCPKinematicsError):
    """The scene has no usable chain between the working frame and the TCP."""

class KDLSolverError(RelativeTCPKinematicsError):
    """A KDL solver failed while evaluating the TCP chain."""

class RelativeTCPKinematics:
    """
    Pose and differential kinematics of the offset TCP relative to a working frame. All joint vectors follow the order supplied to build().
    """

    @staticmethod
    def build(env: tesseract_robotics.environment.Environment, joint_ids: Sequence[tesseract_robotics.common.JointId | str], working_frame: tesseract_robotics.common.LinkId | str, tcp_frame: tesseract_robotics.common.LinkId | str, tcp_offset: tesseract_robotics.common.Isometry3d) -> RelativeTCPKinematics:
        """
        Build the chain from working_frame to tcp_frame and append tcp_offset. Joints outside joint_ids keep their current state. Rebuild after moving a parked axis. Keep the environment unchanged during this call.
        """

    def numJoints(self) -> int:
        """Number of entries in each input joint vector."""

    def calcPose(self, q: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> tesseract_robotics.common.Isometry3d:
        """Pose of the offset TCP in the working frame at joint positions q."""

    def calcJacobian(self, q: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]:
        """
        6 by numJoints() Jacobian at the TCP point, expressed in the working frame. J @ q_dot gives linear velocity [m/s] followed by angular velocity [rad/s]. Joints off the chain have zero columns.
        """

    def calcJacobianDotQDot(self, q: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], q_dot: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(6), order='C')]:
        """
        J_dot @ q_dot at the TCP point in the working frame, linear [m/s²] then angular [rad/s²]. Add J @ q_ddot for the full acceleration.
        """

class ScalingsLengthError(ValueError):
    """rescaleTimings got a scalings list that is not len(program) long."""

def rescaleTimings(program: tesseract_robotics.command_language.CompositeInstruction, scalings: Sequence[float]) -> None:
    """
    Rescale the timing of each sub-composite of `program` in place.

    Every element of `program` must be a CompositeInstruction; `scalings[i]` scales
    element i linearly (0.5 is half speed). A scaling below 1e-6 is replaced by 1.0
    with only a logged warning.

    Raises:
        ScalingsLengthError: `scalings` is not `len(program)` long (a `ValueError`).
    """
