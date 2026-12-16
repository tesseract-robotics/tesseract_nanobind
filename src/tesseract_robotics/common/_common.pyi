"""tesseract_common Python bindings (nanobind)"""

from collections.abc import Callable, Iterator, Mapping, Sequence
import datetime
import enum
import io
import os
from typing import Annotated, Self, overload

import numpy
from numpy.typing import NDArray


class LinkId:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, name: str) -> None: ...

    def name(self) -> str: ...

    def value(self) -> int: ...

    def isValid(self) -> bool: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def __lt__(self, arg: LinkId | str, /) -> bool: ...

    def __hash__(self) -> int: ...

    def __str__(self) -> str: ...

    def __repr__(self) -> str: ...

    def __getstate__(self) -> str: ...

    def __setstate__(self, arg: str, /) -> None: ...

class JointId:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, name: str) -> None: ...

    def name(self) -> str: ...

    def value(self) -> int: ...

    def isValid(self) -> bool: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def __lt__(self, arg: JointId | str, /) -> bool: ...

    def __hash__(self) -> int: ...

    def __str__(self) -> str: ...

    def __repr__(self) -> str: ...

    def __getstate__(self) -> str: ...

    def __setstate__(self, arg: str, /) -> None: ...

class LinkIdPair:
    @overload
    def __init__(self, link_id1: LinkId | str, link_id2: LinkId | str) -> None: ...

    @overload
    def __init__(self, pair: tuple[LinkId | str, LinkId | str]) -> None: ...

    def first(self) -> LinkId: ...

    def second(self) -> LinkId: ...

    def orderedNameView(self) -> tuple[str, str]: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    def __hash__(self) -> int: ...

    def __repr__(self) -> str: ...

EIGEN_DEFAULT_PREC: float = 1e-12

class Isometry3d:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, other: Isometry3d) -> None: ...

    @overload
    def __init__(self, matrix: Annotated[NDArray[numpy.float64], dict(shape=(4, 4), order='F')] | Sequence[Sequence[float]]) -> None: ...

    @overload
    def __init__(self, rotation_quaternion: Quaterniond) -> None:
        """
        Pure rotation by `rotation_quaternion`. The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    @overload
    def __init__(self, rotation_angle_axis: AngleAxisd) -> None: ...

    @overload
    def __init__(self, translation: Translation3d) -> None: ...

    @overload
    def __init__(self, translation: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], rotation: Quaterniond) -> None:
        """
        Rotation `rotation`, then translation `translation` [m]. The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    @overload
    def __init__(self, translation: Translation3d, rotation: Quaterniond) -> None:
        """
        Rotation `rotation`, then translation `translation` [m]. The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    @staticmethod
    def Identity() -> Isometry3d: ...

    def setIdentity(self) -> None: ...

    @property
    def matrix(self) -> Annotated[NDArray[numpy.float64], dict(shape=(4, 4), order='F')]: ...

    @property
    def translation(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    @property
    def rotation(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')]: ...

    @property
    def linear(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')]: ...

    def inverse(self) -> Self: ...

    @overload
    def __mul__(self, arg: Isometry3d, /) -> Self: ...

    @overload
    def __mul__(self, arg: Translation3d, /) -> Isometry3d: ...

    @overload
    def __mul__(self, arg: Quaterniond, /) -> Isometry3d:
        """
        self * Isometry3d(q). The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    @overload
    def __mul__(self, arg: AngleAxisd, /) -> Isometry3d: ...

    @overload
    def __mul__(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], /) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    def apply_points(self, points: Annotated[NDArray[numpy.float64], dict(shape=(None, 3), writable=False)] | Sequence[Sequence[float]]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 3), order='C')]: ...

    def apply_directions(self, vectors: Annotated[NDArray[numpy.float64], dict(shape=(None, 3), writable=False)] | Sequence[Sequence[float]]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 3), order='C')]: ...

    def compose_each(self, transforms: Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C', writable=False)]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C')]: ...

    def precompose_each(self, transforms: Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C', writable=False)]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C')]: ...

    def translate(self, vec: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> Isometry3d: ...

    def pretranslate(self, vec: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> Isometry3d: ...

    @overload
    def rotate(self, rotation: Quaterniond) -> Isometry3d:
        """
        self = self * Isometry3d(rotation), in place; returns self. The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    @overload
    def rotate(self, rotation: AngleAxisd) -> Isometry3d: ...

    @overload
    def rotate(self, rotation: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')] | Sequence[Sequence[float]]) -> Isometry3d: ...

    @overload
    def prerotate(self, rotation: Quaterniond) -> Isometry3d:
        """
        self = Isometry3d(rotation) * self, in place; returns self. The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    @overload
    def prerotate(self, rotation: AngleAxisd) -> Isometry3d: ...

    @overload
    def prerotate(self, rotation: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')] | Sequence[Sequence[float]]) -> Isometry3d: ...

    def isApprox(self, other: Isometry3d, prec: float = 1e-12) -> bool: ...

    def __repr__(self) -> str: ...

class Translation3d:
    @overload
    def __init__(self, x: float, y: float, z: float) -> None: ...

    @overload
    def __init__(self, vector: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> None: ...

    @property
    def x(self) -> float: ...

    @property
    def y(self) -> float: ...

    @property
    def z(self) -> float: ...

    def translation(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    def inverse(self) -> Translation3d: ...

    @overload
    def __mul__(self, arg: Isometry3d, /) -> Isometry3d: ...

    @overload
    def __mul__(self, arg: Translation3d, /) -> Translation3d: ...

    @overload
    def __mul__(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], /) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    def isApprox(self, other: Translation3d, prec: float = 1e-12) -> bool: ...

    def __repr__(self) -> str: ...

class Quaterniond:
    @overload
    def __init__(self, rotation_matrix: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')] | Sequence[Sequence[float]]) -> None: ...

    @overload
    def __init__(self, angle_axis: AngleAxisd) -> None: ...

    @overload
    def __init__(self, xyzw: Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')] | Sequence[float]) -> None: ...

    @staticmethod
    def Identity() -> Quaterniond: ...

    @staticmethod
    def FromTwoVectors(a: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], b: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> Quaterniond: ...

    @staticmethod
    def from_xyzw(qx: float, qy: float, qz: float, qw: float) -> Quaterniond: ...

    @overload
    @staticmethod
    def from_rpy(roll: float, pitch: float, yaw: float) -> Quaterniond: ...

    @overload
    @staticmethod
    def from_rpy(rpy: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> Quaterniond: ...

    @property
    def w(self) -> float: ...

    @property
    def x(self) -> float: ...

    @property
    def y(self) -> float: ...

    @property
    def z(self) -> float: ...

    def coeffs(self) -> Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')]: ...

    def vec(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    def toRotationMatrix(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')]:
        """
        The 3x3 rotation matrix; bitwise Isometry3d(q).linear. The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    def slerp(self, t: float, other: Quaterniond) -> Quaterniond: ...

    @overload
    def __mul__(self, arg: Quaterniond, /) -> Quaterniond: ...

    @overload
    def __mul__(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], /) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """
        `v` rotated by the quaternion. The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    def conjugate(self) -> Quaterniond: ...

    def inverse(self) -> Quaterniond: ...

    def dot(self, arg: Quaterniond, /) -> float: ...

    def angularDistance(self, arg: Quaterniond, /) -> float: ...

    def norm(self) -> float: ...

    def squaredNorm(self) -> float: ...

    def normalize(self) -> None: ...

    def normalized(self) -> Quaterniond: ...

    def setIdentity(self) -> None: ...

    def isApprox(self, other: Quaterniond, prec: float = 1e-12) -> bool: ...

    def to_rpy(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """
        (roll, pitch, yaw) [rad] of R = Rz(yaw)·Ry(pitch)·Rx(roll), the inverse of from_rpy; read from toRotationMatrix(). The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    def eulerAngles(self, order: str) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """
        Intrinsic Euler angles [rad] in the 3-axis `order` (e.g. 'ZYX'), Eigen's eulerAngles of toRotationMatrix(). The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    def __repr__(self) -> str: ...

class AngleAxisd:
    @overload
    def __init__(self, angle: float, axis: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> None:
        """Rotation by `angle` [rad] about `axis` (normalized; zero raises)."""

    @overload
    def __init__(self, quaternion: Quaterniond) -> None:
        """
        The rotation of `quaternion` as angle [rad] and unit axis. The quaternion is converted as given when |q.squaredNorm() - 1| <= 6·eps (unit to float64 rounding) and as q / |q| otherwise, so every member gives one quaternion the same rotation, bit for bit. A zero or non-finite quaternion raises DegenerateRotationError.
        """

    @overload
    def __init__(self, rotation_matrix: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')] | Sequence[Sequence[float]]) -> None: ...

    @property
    def angle(self) -> float: ...

    @property
    def axis(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    def inverse(self) -> AngleAxisd: ...

    def toRotationMatrix(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')]: ...

    def isApprox(self, other: AngleAxisd, prec: float = 1e-12) -> bool: ...

    def __repr__(self) -> str: ...

def apply_directions_each(transforms: Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C', writable=False)], vectors: Annotated[NDArray[numpy.float64], dict(shape=(None, 3), writable=False)] | Sequence[Sequence[float]]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 3), order='C')]: ...

class NotRotationError(ValueError):
    """
    A matrix offered as a rotation (or rigid transform) is not one: max|RᵀR − I| above EIGEN_DEFAULT_PREC, a non-finite entry, or a bottom row other than [0, 0, 0, 1].
    """

class DegenerateRotationError(ValueError):
    """
    A quaternion or rotation axis that is zero or not finite: it names no rotation.
    """

class DegenerateGeometryError(ValueError):
    """
    A Hyperplane3d / ParametrizedLine3d input with no direction: a zero normal or direction, coincident points, or collinear points.
    """

class NonFiniteMatrixError(ValueError):
    """nearest_rotation got a matrix with a NaN or infinite entry."""

def nearest_rotation(matrix: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')] | Sequence[Sequence[float]]) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')]:
    """
    The rotation closest to a 3x3 matrix in the Frobenius norm, U·diag(1, 1, det(U·Vᵀ))·Vᵀ from its SVD; det is +1 also for a reflection. A new array; the input is unchanged.
    """

def orthonormality_residual(matrix: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')] | Sequence[Sequence[float]]) -> float:
    """max|RᵀR − I| of a 3x3 matrix, dimensionless: 0 for an exact rotation."""

def determinant(matrix: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')] | Sequence[Sequence[float]]) -> float:
    """
    The determinant of a 3x3 matrix: +1 for a rotation, -1 for a reflection.
    """

def orthonormality_residual_each(transforms: Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C', writable=False)]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
    """
    max|RᵀR − I| of the rotation block of each transform of an (M, 4, 4) stack, (M,); row i is bitwise orthonormality_residual(stack[i, :3, :3]).
    """

def rotation_determinant_each(transforms: Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C', writable=False)]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
    """
    The determinant of the rotation block of each transform of an (M, 4, 4) stack, (M,); row i is bitwise determinant(stack[i, :3, :3]).
    """

def norm_each(vectors: Annotated[NDArray[numpy.float64], dict(shape=(None, 3), writable=False)] | Sequence[Sequence[float]]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
    """The Euclidean norm of each row of an (N, 3) array, (N,)."""

class Hyperplane3d:
    @overload
    def __init__(self, normal: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], offset: float) -> None: ...

    @overload
    def __init__(self, normal: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> None: ...

    @staticmethod
    def Through(p0: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], p1: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], p2: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> Hyperplane3d: ...

    @property
    def normal(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    @property
    def offset(self) -> float: ...

    def coeffs(self) -> Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')]: ...

    def signedDistance(self, point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> float: ...

    def absDistance(self, point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> float: ...

    def projection(self, point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    def normalize(self) -> Hyperplane3d: ...

    def transform(self, transform: Isometry3d) -> Hyperplane3d: ...

    def isApprox(self, other: Hyperplane3d, prec: float = 1e-12) -> bool: ...

    def __repr__(self) -> str: ...

class ParametrizedLine3d:
    def __init__(self, origin: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], direction: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> None: ...

    @staticmethod
    def Through(p0: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], p1: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> ParametrizedLine3d: ...

    @property
    def origin(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    @property
    def direction(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    def distance(self, point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> float: ...

    def squaredDistance(self, point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> float: ...

    def projection(self, point: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    def pointAt(self, t: float) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    def intersectionParameter(self, plane: Hyperplane3d) -> float: ...

    def intersectionPoint(self, plane: Hyperplane3d) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    def transform(self, transform: Isometry3d) -> ParametrizedLine3d: ...

    def isApprox(self, other: ParametrizedLine3d, prec: float = 1e-12) -> bool: ...

    def __repr__(self) -> str: ...

class ResourceLocator:
    def __init__(self) -> None: ...

    def locateResource(self, url: str) -> Resource | None: ...

class GeneralResourceLocator(ResourceLocator):
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, *, environment_variables: Sequence[str]) -> None: ...

    @overload
    def __init__(self, *, paths: Sequence[str | os.PathLike], environment_variables: Sequence[str] = ...) -> None: ...

    def addPath(self, path: str | os.PathLike) -> bool: ...

    def loadEnvironmentVariable(self, environment_variable: str) -> bool: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class Resource(ResourceLocator):
    def isFile(self) -> bool: ...

    def getUrl(self) -> str: ...

    def getFilePath(self) -> str: ...

    def getResourceContents(self) -> bytes: ...

    def getResourceContentStream(self) -> io.BytesIO: ...

class BytesResource(Resource):
    @overload
    def __init__(self, url: str, bytes: Sequence[int], parent: ResourceLocator | None = None) -> None: ...

    @overload
    def __init__(self, url: str, bytes: bytes, parent: ResourceLocator | None = None) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class SimpleLocatedResource(Resource):
    @overload
    def __init__(self, url: str, filename: str) -> None: ...

    @overload
    def __init__(self, url: str, filename: str, parent: ResourceLocator) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class ManipulatorInfo:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, manipulator: str, working_frame: LinkId | str, tcp_frame: LinkId | str, tcp_offset: LinkId | str | Isometry3d = ...) -> None: ...

    @property
    def manipulator(self) -> str: ...

    @manipulator.setter
    def manipulator(self, arg: str, /) -> None: ...

    @property
    def manipulator_ik_solver(self) -> str: ...

    @manipulator_ik_solver.setter
    def manipulator_ik_solver(self, arg: str, /) -> None: ...

    @property
    def working_frame(self) -> LinkId: ...

    @working_frame.setter
    def working_frame(self, arg: LinkId | str, /) -> None: ...

    @property
    def tcp_frame(self) -> LinkId: ...

    @tcp_frame.setter
    def tcp_frame(self, arg: LinkId | str, /) -> None: ...

    @property
    def tcp_offset(self) -> LinkId | Isometry3d:
        """
        TCP offset: a link (LinkId, or its name as str) or a pose (Isometry3d). Reading returns a copy.
        """

    @tcp_offset.setter
    def tcp_offset(self, arg: LinkId | str | Isometry3d, /) -> None: ...

    def getCombined(self, manip_info_override: ManipulatorInfo) -> ManipulatorInfo: ...

    def empty(self) -> bool: ...

    def __repr__(self) -> str: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class JointState:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, joint_ids: Sequence[JointId | str], position: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]) -> None: ...

    @property
    def joint_ids(self) -> list[JointId]: ...

    @joint_ids.setter
    def joint_ids(self, arg: Sequence[JointId | str], /) -> None: ...

    @property
    def position(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @position.setter
    def position(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def velocity(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @velocity.setter
    def velocity(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def acceleration(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @acceleration.setter
    def acceleration(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def effort(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @effort.setter
    def effort(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def time(self) -> float: ...

    @time.setter
    def time(self, arg: float, /) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class JointTrajectory:
    @overload
    def __init__(self, description: str = '') -> None: ...

    @overload
    def __init__(self, states: Sequence[JointState], description: str = '') -> None: ...

    @property
    def states(self) -> list[JointState]: ...

    @states.setter
    def states(self, arg: Sequence[JointState], /) -> None: ...

    @property
    def description(self) -> str: ...

    @description.setter
    def description(self, arg: str, /) -> None: ...

    @property
    def uuid(self) -> str:
        """UUID as its canonical string; a malformed string raises ValueError."""

    @uuid.setter
    def uuid(self, arg: str, /) -> None: ...

    def __len__(self) -> int: ...

    def __getitem__(self, index: int) -> JointState:
        """A copy of the state at `index`; write back with `traj[index] = js`."""

    def __setitem__(self, index: int, state: JointState) -> None: ...

    def __iter__(self) -> Iterator[JointState]:
        """Iterate over copies of the states."""

    def empty(self) -> bool: ...

    def max_size(self) -> int: ...

    def reserve(self, n: int) -> None: ...

    def capacity(self) -> int: ...

    def shrink_to_fit(self) -> None: ...

    def front(self) -> JointState: ...

    def back(self) -> JointState: ...

    def at(self, n: int) -> JointState: ...

    def clear(self) -> None: ...

    def push_back(self, x: JointState) -> None: ...

    def pop_back(self) -> None: ...

    def insert(self, index: int, state: JointState) -> None: ...

    @overload
    def __delitem__(self, index: int) -> None: ...

    @overload
    def __delitem__(self, slice: slice) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class AllowedCollisionMatrix:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, entries: Mapping[LinkIdPair, str] | Mapping[tuple[str, str], str]) -> None: ...

    @overload
    def addAllowedCollision(self, link_id1: LinkId | str, link_id2: LinkId | str, reason: str) -> None: ...

    @overload
    def addAllowedCollision(self, pair: LinkIdPair | tuple[str, str], reason: str) -> None: ...

    @overload
    def removeAllowedCollision(self, link_id1: LinkId | str, link_id2: LinkId | str) -> None: ...

    @overload
    def removeAllowedCollision(self, pair: LinkIdPair | tuple[str, str]) -> None: ...

    @overload
    def removeAllowedCollision(self, link_id: LinkId | str) -> None: ...

    def isCollisionAllowed(self, pair: LinkIdPair | tuple[str, str]) -> bool: ...

    def clearAllowedCollisions(self) -> None: ...

    def getAllAllowedCollisions(self) -> dict[LinkIdPair, str]: ...

    def insertAllowedCollisionMatrix(self, arg: AllowedCollisionMatrix, /) -> None: ...

    def reserveAllowedCollisionMatrix(self, size: int) -> None: ...

    def __str__(self) -> str: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

def getAllowedCollisions(link_ids: Sequence[LinkId | str], acm_entries: Mapping[LinkIdPair, str] | Mapping[tuple[str, str], str], remove_duplicates: bool = True) -> list[LinkId]: ...

class ContactAllowedValidator:
    def __call__(self, pair: LinkIdPair | tuple[str, str]) -> bool: ...

class ACMContactAllowedValidator(ContactAllowedValidator):
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, acm: AllowedCollisionMatrix) -> None: ...

class CombinedContactAllowedValidatorType(enum.Enum):
    AND = 0

    OR = 1

class CombinedContactAllowedValidator(ContactAllowedValidator):
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, validators: Sequence[ContactAllowedValidator], type: CombinedContactAllowedValidatorType) -> None: ...

class CollisionMarginPairOverrideType(enum.Enum):
    NONE = 0

    REPLACE = 1

    MODIFY = 2

class CollisionMarginPairData:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, pair_margins: Mapping[LinkIdPair, float] | Mapping[tuple[str, str], float]) -> None: ...

    def setCollisionMargin(self, link_id1: LinkId | str, link_id2: LinkId | str, margin: float) -> None: ...

    def getCollisionMargin(self, pair: LinkIdPair | tuple[str, str]) -> float | None: ...

    def getCollisionMargins(self) -> dict[LinkIdPair, float]: ...

    @overload
    def getMaxCollisionMargin(self) -> float | None:
        """Largest pair margin, or None when no pair margin is set."""

    @overload
    def getMaxCollisionMargin(self, obj_id: LinkId | str) -> float | None:
        """
        Largest pair margin involving `obj_id`, or None when no pair involves it.
        """

    def incrementMargins(self, increment: float) -> None: ...

    def scaleMargins(self, scale: float) -> None: ...

    def apply(self, pair_margin_data: CollisionMarginPairData, override_type: CollisionMarginPairOverrideType) -> None: ...

    def empty(self) -> bool: ...

    def clear(self) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class CollisionMarginData:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, arg: float, /) -> None: ...

    @overload
    def __init__(self, default_collision_margin: float, pair_collision_margins: CollisionMarginPairData) -> None: ...

    @overload
    def __init__(self, pair_collision_margins: CollisionMarginPairData) -> None: ...

    def getDefaultCollisionMargin(self) -> float: ...

    def setDefaultCollisionMargin(self, arg: float, /) -> None: ...

    @overload
    def getCollisionMargin(self, link_id1: LinkId | str, link_id2: LinkId | str) -> float: ...

    @overload
    def getCollisionMargin(self, pair: LinkIdPair | tuple[str, str]) -> float: ...

    def setCollisionMargin(self, link_id1: LinkId | str, link_id2: LinkId | str, collision_margin: float) -> None: ...

    def getCollisionMarginPairData(self) -> CollisionMarginPairData: ...

    @overload
    def getMaxCollisionMargin(self) -> float: ...

    @overload
    def getMaxCollisionMargin(self, obj_id: LinkId | str) -> float:
        """
        Largest margin involving `obj_id`: its largest pair margin or the default, whichever is larger.
        """

    def incrementMargins(self, increment: float) -> None: ...

    def scaleMargins(self, scale: float) -> None: ...

    def apply(self, pair_margin_data: CollisionMarginPairData, override_type: CollisionMarginPairOverrideType) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class KinematicLimits:
    def __init__(self) -> None: ...

    @property
    def joint_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]: ...

    @joint_limits.setter
    def joint_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def velocity_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]: ...

    @velocity_limits.setter
    def velocity_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def acceleration_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]: ...

    @acceleration_limits.setter
    def acceleration_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    @property
    def jerk_limits(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')]: ...

    @jerk_limits.setter
    def jerk_limits(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')] | Sequence[Sequence[float]], /) -> None: ...

    def resize(self, size: int) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

@overload
def satisfiesLimits(values: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], limits: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), writable=False)] | Sequence[Sequence[float]], max_diff: float = 1e-06, max_rel_diff: float = 2.220446049250313e-16) -> bool: ...

@overload
def satisfiesLimits(values: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], limits: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), writable=False)] | Sequence[Sequence[float]], max_diff: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], max_rel_diff: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> bool: ...

class LimitsSizeMismatchError(ValueError):
    """
    isWithinLimits / enforceLimits got `values` and `limits` of different lengths.
    """

def isWithinLimits(values: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], limits: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), writable=False)] | Sequence[Sequence[float]]) -> bool:
    """True if every value lies in its [lower, upper] row; no tolerance."""

def enforceLimits(values: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], limits: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), writable=False)] | Sequence[Sequence[float]]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
    """
    `values` clamped into `limits`, as a new array; the input is unchanged.
    """

class ToleranceSizeMismatchError(ValueError):
    """
    lower_tolerance / upper_tolerance are not both empty or both the expected size.
    """

def twistChangeRefPoint(twist: Annotated[NDArray[numpy.float64], dict(shape=(6), order='C')], ref_point: Annotated[NDArray[numpy.float64], dict(shape=(3), writable=False)] | Sequence[float]) -> None:
    """
    Move the twist's reference point by `ref_point` (v += ω × ref_point), in place.
    """

def twistChangeBase(twist: Annotated[NDArray[numpy.float64], dict(shape=(6), order='C')], change_base: Isometry3d) -> None:
    """Rotate the twist into the frame `change_base`, in place."""

def jacobianChangeBase(jacobian: Annotated[NDArray[numpy.float64], dict(shape=(6, None))], change_base: Isometry3d) -> None:
    """
    Rotate every column of a (6, n) Fortran-order jacobian into `change_base`, in place.
    """

def jacobianChangeRefPoint(jacobian: Annotated[NDArray[numpy.float64], dict(shape=(6, None))], ref_point: Annotated[NDArray[numpy.float64], dict(shape=(3), writable=False)] | Sequence[float]) -> None:
    """
    Move the reference point of a (6, n) Fortran-order jacobian by `ref_point`, in place.
    """

def calcRotationalError(R: Annotated[NDArray[numpy.float64], dict(shape=(3, 3), writable=False)] | Sequence[Sequence[float]]) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
    """Angle-axis vector θ·a of the rotation `R`, with θ in [-π, π]."""

def calcTransformError(t1: Isometry3d, t2: Isometry3d) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
    """Error of `t1.inverse() * t2` as [translation, angle-axis rotation]."""

@overload
def calcJacobianTransformErrorDiff(target: Isometry3d, source: Isometry3d, source_perturbed: Isometry3d) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

@overload
def calcJacobianTransformErrorDiff(target: Isometry3d, target_perturbed: Isometry3d, source: Isometry3d, source_perturbed: Isometry3d) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

@overload
def calcJacobianTransformErrorDiff(target: Isometry3d, source: Isometry3d, source_perturbed: Isometry3d, lower_tolerance: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], upper_tolerance: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

@overload
def calcJacobianTransformErrorDiff(target: Isometry3d, target_perturbed: Isometry3d, source: Isometry3d, source_perturbed: Isometry3d, lower_tolerance: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], upper_tolerance: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

def applyTolerances(v: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], lower_tolerance: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float], upper_tolerance: Annotated[NDArray[numpy.float64], dict(shape=(None,), writable=False)] | Sequence[float]) -> None:
    """
    In place: 0 inside [lower, upper], v - lower below it, v - upper above it; no-op when both are empty.
    """

class PluginInfo:
    def __init__(self) -> None: ...

    @property
    def class_name(self) -> str: ...

    @class_name.setter
    def class_name(self, arg: str, /) -> None: ...

    @property
    def config(self) -> str:
        """Plugin config as a YAML document string (a YAML::Node in C++)."""

    @config.setter
    def config(self, arg: str, /) -> None: ...

    def getConfigString(self) -> str: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class PluginInfoContainer:
    def __init__(self) -> None: ...

    @property
    def default_plugin(self) -> str: ...

    @default_plugin.setter
    def default_plugin(self, arg: str, /) -> None: ...

    @property
    def plugins(self) -> dict[str, PluginInfo]: ...

    @plugins.setter
    def plugins(self, arg: Mapping[str, PluginInfo], /) -> None: ...

    def clear(self) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class PluginDiscoveryInfo:
    """
    Plugin library discovery: search paths and library names (without prefix or suffix).
    """

    def __init__(self) -> None: ...

    @property
    def search_paths(self) -> list[str]: ...

    @search_paths.setter
    def search_paths(self, arg: Sequence[str], /) -> None: ...

    @property
    def search_libraries(self) -> list[str]: ...

    @search_libraries.setter
    def search_libraries(self, arg: Sequence[str], /) -> None: ...

    def insert(self, other: PluginDiscoveryInfo) -> None: ...

    def clear(self) -> None: ...

    def empty(self) -> bool: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class PropertyTree:
    """
    A node of a configuration schema: a YAML value, metadata attributes and ordered children.
    """

    def __init__(self) -> None: ...

    def applyConfig(self, config: str, allow_extra_properties: bool = False) -> list[str]:
        """
        Merge the YAML config text into the schema and validate it; returns every error, empty when valid. A key the schema does not declare is an error unless allow_extra_properties. Malformed YAML raises ValueError.
        """

    def validate(self, allow_extra_properties: bool = False) -> list[str]:
        """Every validation error of the tree, empty when valid."""

    def at(self, key: str) -> PropertyTree:
        """The child at key; raises IndexError when absent."""

    def __getitem__(self, key: str) -> PropertyTree:
        """The child at key; raises KeyError when absent."""

    def find(self, key: str) -> PropertyTree:
        """The child at key, or None."""

    def __contains__(self, key: str) -> bool: ...

    def setValue(self, value: str) -> None:
        """Set the value from YAML text."""

    def getValue(self) -> str:
        """The value as YAML text."""

    def isNull(self) -> bool: ...

    def isContainer(self) -> bool: ...

    def keys(self) -> list[str]:
        """The child keys, in insertion order."""

    @overload
    def setAttribute(self, name: str, attr: str) -> None: ...

    @overload
    def setAttribute(self, name: str, attr: bool) -> None: ...

    @overload
    def setAttribute(self, name: str, attr: int) -> None: ...

    @overload
    def setAttribute(self, name: str, attr: float) -> None: ...

    @overload
    def setAttribute(self, name: str, attr: Sequence[str]) -> None: ...

    def hasAttribute(self, name: str) -> bool: ...

    def getAttribute(self, name: str) -> str | None:
        """The attribute as YAML text, or None."""

    def getAttributeKeys(self) -> list[str]: ...

    def isRequired(self) -> bool: ...

    @staticmethod
    def fromYAML(text: str) -> PropertyTree:
        """A tree from the YAML that toYAML(exclude_attributes=False) writes."""

    def toYAML(self, exclude_attributes: bool = True) -> str:
        """The tree as YAML text."""

    def size(self) -> int: ...

    def __len__(self) -> int: ...

    def empty(self) -> bool: ...

    def __bool__(self) -> bool: ...

    def __str__(self) -> str: ...

class KinematicsPluginInfo(PluginDiscoveryInfo):
    def __init__(self) -> None: ...

    @property
    def search_paths(self) -> list[str]: ...

    @search_paths.setter
    def search_paths(self, arg: Sequence[str], /) -> None: ...

    @property
    def search_libraries(self) -> list[str]: ...

    @search_libraries.setter
    def search_libraries(self, arg: Sequence[str], /) -> None: ...

    @property
    def fwd_plugin_infos(self) -> dict[str, PluginInfoContainer]: ...

    @fwd_plugin_infos.setter
    def fwd_plugin_infos(self, arg: Mapping[str, PluginInfoContainer], /) -> None: ...

    @property
    def inv_plugin_infos(self) -> dict[str, PluginInfoContainer]: ...

    @inv_plugin_infos.setter
    def inv_plugin_infos(self, arg: Mapping[str, PluginInfoContainer], /) -> None: ...

    @overload
    def insert(self, other: KinematicsPluginInfo) -> None: ...

    @overload
    def insert(self, other: PluginDiscoveryInfo) -> None: ...

    def clear(self) -> None: ...

    def empty(self) -> bool: ...

    CONFIG_KEY: str = 'kinematic_plugins'

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class ContactManagersPluginInfo(PluginDiscoveryInfo):
    def __init__(self) -> None: ...

    @property
    def search_paths(self) -> list[str]: ...

    @search_paths.setter
    def search_paths(self, arg: Sequence[str], /) -> None: ...

    @property
    def search_libraries(self) -> list[str]: ...

    @search_libraries.setter
    def search_libraries(self, arg: Sequence[str], /) -> None: ...

    @property
    def discrete_plugin_infos(self) -> PluginInfoContainer: ...

    @discrete_plugin_infos.setter
    def discrete_plugin_infos(self, arg: PluginInfoContainer, /) -> None: ...

    @property
    def continuous_plugin_infos(self) -> PluginInfoContainer: ...

    @continuous_plugin_infos.setter
    def continuous_plugin_infos(self, arg: PluginInfoContainer, /) -> None: ...

    @overload
    def insert(self, other: ContactManagersPluginInfo) -> None: ...

    @overload
    def insert(self, other: PluginDiscoveryInfo) -> None: ...

    def clear(self) -> None: ...

    def empty(self) -> bool: ...

    CONFIG_KEY: str = 'contact_manager_plugins'

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class CalibrationInfo:
    def __init__(self) -> None: ...

    @property
    def joints(self) -> dict[str, Isometry3d]:
        """
        Joint name -> calibrated joint origin. A copy on read: assign the whole dict, or use insert.
        """

    @joints.setter
    def joints(self, arg: Mapping[JointId, Isometry3d] | Mapping[str, Isometry3d], /) -> None: ...

    def insert(self, other: CalibrationInfo) -> None: ...

    def clear(self) -> None: ...

    def empty(self) -> bool: ...

    CONFIG_KEY: str = 'calibration'

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class TaskComposerPluginInfo(PluginDiscoveryInfo):
    def __init__(self) -> None: ...

    @property
    def search_paths(self) -> list[str]: ...

    @search_paths.setter
    def search_paths(self, arg: Sequence[str], /) -> None: ...

    @property
    def search_libraries(self) -> list[str]: ...

    @search_libraries.setter
    def search_libraries(self, arg: Sequence[str], /) -> None: ...

    @property
    def executor_plugin_infos(self) -> PluginInfoContainer: ...

    @executor_plugin_infos.setter
    def executor_plugin_infos(self, arg: PluginInfoContainer, /) -> None: ...

    @property
    def task_plugin_infos(self) -> PluginInfoContainer: ...

    @task_plugin_infos.setter
    def task_plugin_infos(self, arg: PluginInfoContainer, /) -> None: ...

    @overload
    def insert(self, other: TaskComposerPluginInfo) -> None: ...

    @overload
    def insert(self, other: PluginDiscoveryInfo) -> None: ...

    def clear(self) -> None: ...

    def empty(self) -> bool: ...

    CONFIG_KEY: str = 'task_composer_plugins'

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class ProfilesPluginInfo(PluginDiscoveryInfo):
    def __init__(self) -> None: ...

    @property
    def search_paths(self) -> list[str]: ...

    @search_paths.setter
    def search_paths(self, arg: Sequence[str], /) -> None: ...

    @property
    def search_libraries(self) -> list[str]: ...

    @search_libraries.setter
    def search_libraries(self, arg: Sequence[str], /) -> None: ...

    @property
    def plugin_infos(self) -> dict[str, dict[str, PluginInfo]]: ...

    @plugin_infos.setter
    def plugin_infos(self, arg: Mapping[str, Mapping[str, PluginInfo]], /) -> None: ...

    @overload
    def insert(self, other: ProfilesPluginInfo) -> None: ...

    @overload
    def insert(self, other: PluginDiscoveryInfo) -> None: ...

    def clear(self) -> None: ...

    def empty(self) -> bool: ...

    CONFIG_KEY: str = 'profile_plugins'

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class LogLevel(enum.Enum):
    trace = 0

    debug = 1

    info = 2

    warn = 3

    err = 4

    critical = 5

    off = 6

class LogSink:
    """An spdlog sink: one place a Logger writes its records"""

    def level(self) -> LogLevel: ...

    def set_level(self, level: LogLevel) -> None:
        """Drop records below this level at this sink only"""

    def set_pattern(self, pattern: str) -> None:
        """
        Format records with an spdlog pattern (e.g. '%v (%g:%#)' for the message and its source)
        """

class StderrSink(LogSink):
    """
    Colored standard error, the kind of sink tesseract's default logger starts with
    """

    def __init__(self) -> None: ...

class PythonLoggingSink(LogSink):
    """
    Writes each record to Python's logging module, on the logger named `name`, with its level,
    source file, line and function; the text is the sink's pattern ('%v', the message, by default).
    Records the Python logger is not enabled for are dropped there. Takes the GIL on the logging thread.
    """

    def __init__(self, name: str = 'tesseract') -> None: ...

    @property
    def name(self) -> str:
        """The Python logger records go to"""

class Logger:
    """A named spdlog logger (tesseract's default is 'tesseract')"""

    def name(self) -> str: ...

    def level(self) -> LogLevel: ...

    def set_level(self, level: LogLevel) -> None: ...

    def should_log(self, level: LogLevel) -> bool: ...

    @property
    def sinks(self) -> list[LogSink]:
        """
        The logger's sinks, as a list. Assign a new list to change them, before other threads
        log (spdlog's sink list is not thread safe), e.g. at startup. A logger created later by
        getLogger(name) copies the default logger's sinks.
        """

    @sinks.setter
    def sinks(self, arg: Sequence, /) -> None: ...

    def set_pattern(self, pattern: str) -> None:
        """Set the pattern of every sink"""

    def flush(self) -> None: ...

class LogRecord:
    """One tesseract log event, as passed to a record handler"""

    @property
    def timestamp(self) -> datetime.datetime: ...

    @property
    def level(self) -> LogLevel: ...

    @property
    def logger_name(self) -> str: ...

    @property
    def component_name(self) -> str: ...

    @property
    def message(self) -> str: ...

    @property
    def attributes(self) -> dict[str, bool | int | int | float | str]: ...

    @property
    def filename(self) -> str: ...

    @property
    def line(self) -> int: ...

    @property
    def function_name(self) -> str: ...

def getLogger(name: str = 'tesseract') -> Logger:
    """
    Get (or create) a tesseract spdlog logger; set_level() on it controls tesseract's output
    """

def isLogLevelEnabled(level: LogLevel) -> bool:
    """Whether the default tesseract logger emits at this level"""

def addLogRecordHandler(handler: Callable) -> int:
    """
    Register handler(record: LogRecord), called for every emitted record; returns its id
    """

def removeLogRecordHandler(handler_id: int) -> bool:
    """Unregister a handler by id; False if the id is not registered"""

class SplineInputError(ValueError):
    """
    The inputs cannot define a spline: sizes differ, fewer than two points, a NaN or infinite value, x not strictly increasing, a derivative index out of range, degree 0, a negative derivative order or a negative result_length.
    """

class SplineFunction:
    """
    One-dimensional B-spline through (x, y), fit with Eigen's SplineFitting over x scaled to [0, 1]. Values and derivatives are in the units of x and y.
    """

    @overload
    def __init__(self, x_vec: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], y_vec: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], degree: int = 3) -> None:
        """
        Interpolate y_vec over x_vec (strictly increasing, at least two points) with a B-spline of `degree` (at least 1), lowered to len(x_vec) - 1 for short inputs.
        """

    @overload
    def __init__(self, x_vec: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], y_vec: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], derivatives: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], indices: Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')] | Sequence[int]) -> None:
        """
        Interpolate with a cubic B-spline (lower for fewer than four points) whose slope dy/dx at x_vec[indices[i]] is derivatives[i], in the units of x_vec and y_vec.
        """

    @overload
    def __call__(self, x: float) -> float:
        """The spline's value at x."""

    @overload
    def __call__(self, x_vec: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """The spline's value at each x, as a new array."""

    @overload
    def derivative(self, x: float, order: int) -> float:
        """
        d^order y / dx^order at x; order 0 is the value, orders above degree() are 0.
        """

    @overload
    def derivative(self, x_vec: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], order: int) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """d^order y / dx^order at each x, as a new array."""

    def degree(self) -> int:
        """Degree of the fitted B-spline: lower than requested for short inputs."""

def interpolateCubicSpline(input_traj: Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='C')] | Sequence[Sequence[float]], result_length: int) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='C')]:
    """
    Fit each column of input_traj (rows = waypoints, at least two) with a cubic spline over t = 0, 1, ..., rows - 1 and sample it at result_length evenly spaced t. The output holds the input rows only when result_length = n * (rows - 1) + 1.
    """
