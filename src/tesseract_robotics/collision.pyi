"""tesseract_collision Python bindings"""

from collections.abc import (
    Callable,
    Iterator,
    Mapping,
    Sequence,
    Set
)
import enum
import os
from typing import Annotated, overload

import numpy
from numpy.typing import NDArray

import tesseract_robotics.common
import tesseract_robotics.geometry


def getCollisionObjectPairs(active_links: Sequence[tesseract_robotics.common.LinkId | str], static_links: Sequence[tesseract_robotics.common.LinkId | str], validator: tesseract_robotics.common.ContactAllowedValidator | None = None) -> list[tesseract_robotics.common.LinkIdPair]:
    """
    Return active-active and active-static candidates, excluding pairs allowed by the validator. An empty active list yields no pairs. No geometry is tested.
    """

def isLinkActive(active: Set[tesseract_robotics.common.LinkId | str], id: tesseract_robotics.common.LinkId | str) -> bool:
    """Return True if the active set is empty or contains the link."""

@overload
def isContactAllowed(pair: tesseract_robotics.common.LinkIdPair | tuple[tesseract_robotics.common.LinkId | str, tesseract_robotics.common.LinkId | str], validator: tesseract_robotics.common.ContactAllowedValidator | None = None, verbose: bool = False) -> bool: ...

@overload
def isContactAllowed(id1: tesseract_robotics.common.LinkId | str, id2: tesseract_robotics.common.LinkId | str, validator: tesseract_robotics.common.ContactAllowedValidator | None = None, verbose: bool = False) -> bool:
    """Return True for self-contact or when the validator allows the pair."""

class ContinuousCollisionType(enum.Enum):
    CCType_None = 0

    CCType_Time0 = 1

    CCType_Time1 = 2

    CCType_Between = 3

class ContactTestType(enum.Enum):
    FIRST = 0

    CLOSEST = 1

    ALL = 2

    LIMITED = 3

class CollisionEvaluatorType(enum.Enum):
    NONE = 0

    DISCRETE = 1

    LVS_DISCRETE = 2

    CONTINUOUS = 3

    LVS_CONTINUOUS = 4

class CollisionCheckProgramType(enum.Enum):
    ALL = 0

    ALL_EXCEPT_START = 1

    ALL_EXCEPT_END = 2

    START_ONLY = 3

    END_ONLY = 4

    INTERMEDIATE_ONLY = 5

class ACMOverrideType(enum.Enum):
    NONE = 0

    ASSIGN = 1

    AND = 2

    OR = 3

class CollisionCheckExitType(enum.Enum):
    FIRST = 0

    ONE_PER_STEP = 1

    ALL = 2

class CastSupportPoints:
    """
    Support points at the two ends of a cast. Times are fractions of the enclosing segment.
    """

    @property
    def start_local(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C', writable=False)]:
        """Point in the link frame at start_time, in m."""

    @property
    def end_local(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C', writable=False)]:
        """Point in the link frame at end_time, in m."""

    @property
    def start_time(self) -> float:
        """Start fraction of the cast interval."""

    @property
    def end_time(self) -> float:
        """End fraction of the cast interval."""

    def __eq__(self, other: object, /) -> bool: ...

    __hash__: None = None

class ContactResult:
    """
    One contact between two links. Entry k of every two-slot field (link_ids, type_id, shape_id,
    subshape_id, nearest_points, nearest_points_local, transform, cc_time, cc_type, cc_transform, cc_supports)
    describes the same body, link_ids[k]; normal points from link_ids[0] towards link_ids[1].

    Which body is slot 0 is chosen by the contact manager and not alphabetical. FCL takes the
    ContactResultMap key's first(); elsewhere it can change with insertion order, object names and
    the build. Resolve a body by link_ids, never by slot.
    """

    def __init__(self) -> None: ...

    @property
    def distance(self) -> float:
        """
        Signed distance between nearest_points[0] and nearest_points[1], in m: negative when the links penetrate.
        """

    @distance.setter
    def distance(self, arg: float, /) -> None: ...

    @property
    def type_id(self) -> list[int]:
        """
        [k]: the type id (the mask id given to addCollisionObject) of link_ids[k].
        """

    @type_id.setter
    def type_id(self, arg: Sequence[int], /) -> None: ...

    @property
    def link_ids(self) -> list[tesseract_robotics.common.LinkId]:
        """
        The two links in contact. Entry k of every two-slot field describes link_ids[k]. Which link is first is the contact manager's choice (see the class docstring); never rely on it.
        """

    @link_ids.setter
    def link_ids(self, arg: Sequence[tesseract_robotics.common.LinkId | str], /) -> None: ...

    @property
    def shape_id(self) -> list[int]:
        """
        [k]: index of the shape of link_ids[k] in contact (a link can have several).
        """

    @shape_id.setter
    def shape_id(self, arg: Sequence[int], /) -> None: ...

    @property
    def subshape_id(self) -> list[int]:
        """
        [k]: sub-shape of link_ids[k] in contact (mesh triangle, octree box); -1 for none.
        """

    @subshape_id.setter
    def subshape_id(self, arg: Sequence[int], /) -> None: ...

    @property
    def nearest_points(self) -> list[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]]:
        """
        [k]: the point of link_ids[k] nearest the other link, world frame, in m.
        """

    @nearest_points.setter
    def nearest_points(self, arg: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], /) -> None: ...

    @property
    def nearest_points_local(self) -> list[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]]:
        """
        [k]: nearest_points[k] in the frame of link_ids[k] (transform[k] is its world pose), in m.
        """

    @nearest_points_local.setter
    def nearest_points_local(self, arg: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], /) -> None: ...

    @property
    def transform(self) -> list[tesseract_robotics.common.Isometry3d]:
        """[k]: world pose of link_ids[k] (for a cast, its start pose)."""

    @transform.setter
    def transform(self, arg: Sequence[tesseract_robotics.common.Isometry3d], /) -> None: ...

    @property
    def normal(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """
        Unit vector, world frame: points from link_ids[0] towards link_ids[1], the direction to move link_ids[1] to separate the links.
        """

    @normal.setter
    def normal(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], /) -> None: ...

    @property
    def cc_time(self) -> list[float]:
        """
        [k]: where along its cast link_ids[k] is in contact, 0 at its start pose and 1 at its end pose; -1 when link_ids[k] was not cast.
        """

    @cc_time.setter
    def cc_time(self, arg: Sequence[float], /) -> None: ...

    @property
    def cc_type(self) -> list[ContinuousCollisionType]:
        """
        [k]: the ContinuousCollisionType of link_ids[k]; CCType_None when it was not cast.
        """

    @cc_type.setter
    def cc_type(self, arg: Sequence[ContinuousCollisionType], /) -> None: ...

    @property
    def cc_transform(self) -> list[tesseract_robotics.common.Isometry3d]:
        """
        [k]: world end pose of the cast of link_ids[k] (identity when it was not cast). The pose at contact interpolates transform[k] and cc_transform[k] at cc_time[k].
        """

    @cc_transform.setter
    def cc_transform(self, arg: Sequence[tesseract_robotics.common.Isometry3d], /) -> None: ...

    @property
    def cc_supports(self) -> list[CastSupportPoints | None]:
        """
        [k]: snapshot of the two cast supports for link_ids[k], or None without a pair.
        """

    @property
    def single_contact_point(self) -> bool:
        """
        True when the checker gave one contact point, so nearest_points[0] == nearest_points[1].
        """

    @single_contact_point.setter
    def single_contact_point(self, arg: bool, /) -> None: ...

    def clear(self) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

    def __copy__(self) -> ContactResult: ...

    def __deepcopy__(self, memo: dict) -> ContactResult: ...

class ContactArrays:
    """
    Contact results as NumPy arrays with one row per contact in each populated field.

    `ContactResultMap.to_arrays()` and `ContactResultVector.to_arrays()` preserve the
    container's order and the manager's choice of slot 0. `contactTest_each` and
    `ContactTestEach.run` group rows by input sample and put the link whose name
    sorts first in slot 0. Discrete queries populate the optional fields with
    `full=True`. Continuous sweeps always populate every field.

    For row r, column k of each two-slot field describes `links[link_index[r, k]]`.
    `normal[r]` points from slot 0 towards slot 1. Each array owns its buffer, so the
    data remains valid independently of the source results.
    """

    @property
    def distance(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """
        (n,) float64, m: signed distance between the two nearest points; negative when the bodies penetrate.
        """

    @property
    def normal(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 3), order='C')]:
        """
        (n, 3) float64, world frame, unit vector: points from link slot 0 towards slot 1, the direction to move slot 1 to separate the pair.
        """

    @property
    def nearest_points(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2, 3), order='C')]:
        """
        (n, 2, 3) float64, world frame, m: [r, k] is the point of link slot k nearest the other.
        """

    @property
    def nearest_points_local(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2, 3), order='C')]:
        """
        (n, 2, 3) float64, m: nearest_points[r, k] in the frame of link slot k (transform[r, k] is that frame's world pose).
        """

    @property
    def transform(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2, 4, 4), order='C')]:
        """
        (n, 2, 4, 4) float64, homogeneous, translation in m: [r, k] is the world pose of link slot k (for a cast, its start pose).
        """

    @property
    def type_id(self) -> Annotated[NDArray[numpy.int32], dict(shape=(None, 2), order='C')]:
        """
        (n, 2) int32: [r, k] is the type id (the mask id given to addCollisionObject) of link slot k.
        """

    @property
    def shape_id(self) -> Annotated[NDArray[numpy.int32], dict(shape=(None, 2), order='C')]:
        """
        (n, 2) int32: [r, k] is the index of the shape of link slot k in contact.
        """

    @property
    def subshape_id(self) -> Annotated[NDArray[numpy.int32], dict(shape=(None, 2), order='C')]:
        """
        (n, 2) int32: [r, k] is the sub-shape (mesh triangle, octree box) of link slot k; -1 for none.
        """

    @property
    def single_contact_point(self) -> Annotated[NDArray[numpy.bool_], dict(shape=(None,), order='C')]:
        """
        (n,) bool: True when the checker gave one contact point, so nearest_points[r, 0] == nearest_points[r, 1].
        """

    @property
    def cc_time(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='C')]:
        """
        (n, 2) float64, dimensionless: [r, k] is where in its cast link slot k is in contact, 0 at its start pose, 1 at its end pose; -1 when slot k was not cast.
        """

    @property
    def cc_type(self) -> Annotated[NDArray[numpy.uint8], dict(shape=(None, 2), order='C')]:
        """
        (n, 2) uint8: [r, k] is the ContinuousCollisionType value of link slot k (0 CCType_None, 1 CCType_Time0, 2 CCType_Time1, 3 CCType_Between); ContinuousCollisionType(int(v)) gives the enum.
        """

    @property
    def cc_transform(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 2, 4, 4), order='C')]:
        """
        (n, 2, 4, 4) float64, homogeneous, translation in m: [r, k] is the world end pose of the cast of link slot k (identity when slot k was not cast).
        """

    @property
    def link_index(self) -> Annotated[NDArray[numpy.int32], dict(shape=(None, 2), order='C')]:
        """(n, 2) int32: links[link_index[r, k]] is link_ids[k] of result r."""

    @property
    def links(self) -> tuple[tesseract_robotics.common.LinkId, ...]:
        """
        The distinct links of the results, in order of first appearance (row by row, slot 0 before slot 1). A new tuple per read.
        """

    def __repr__(self) -> str: ...

class ContactResultHeldError(BufferError):
    """
    A ContactResultVector call would reallocate or destroy its elements while Python holds a reference to one (`x = v[i]`).
    """

class ContactResultVector:
    """
    List of ContactResult. `v[i]` is a reference into the vector: `v[i].distance = d` writes through. While Python holds such a reference, `append`, `clear` and `ContactResultMap.flattenMoveResults(v)` raise ContactResultHeldError and leave `v` unchanged; delete the reference, or hold a copy (`copy.copy(v[i])`), first.
    """

    def __init__(self) -> None: ...

    def __len__(self) -> int: ...

    def __getitem__(self, index: int) -> ContactResult:
        """
        Reference to the element at the index (write-through), kept valid by refusing reallocation while it is held.
        """

    def append(self, item: ContactResult) -> None:
        """
        Append a copy of `item`; raises ContactResultHeldError while an element is held.
        """

    def clear(self) -> None:
        """
        Remove every element; raises ContactResultHeldError while an element is held.
        """

    def to_arrays(self) -> ContactArrays:
        """
        Every result as one ContactArrays: row r of each array is result r.

        Rows follow this container's order: ContactResultMap.flattenCopyResults() order for a map,
        element order for a vector. Each array is a new C-contiguous copy that owns its buffer: it
        stays valid after clear(), and writing to it does not change the results. For n results it
        costs one pass in C++ instead of one Python object per field read.
        """

class TransformCountMismatchError(ValueError):
    """
    setCollisionObjectsTransform(ids, transforms) got a different number of ids than (K, 4, 4) transforms, or contactTest_each(ids, transforms) than (M, K, 4, 4) transforms have per configuration, or the start and end batches differ in size.
    """

class ThreadCountError(ValueError):
    """
    contactTest_each or ContactTestEach got threads outside 1 to 1024, or ContactTestEach found no usable CPU count to default to.
    """

class UnregisteredCollisionObjectError(KeyError):
    """
    A batch requested pose updates on a manager with no registered collision objects.
    """

class EmptyContactResultsError(ValueError):
    """A ContactResultMap vector overload got an empty ContactResultVector."""

class ContactResultMap:
    def __init__(self) -> None: ...

    def count(self) -> int: ...

    def size(self) -> int: ...

    def empty(self) -> bool: ...

    def clear(self) -> None: ...

    def release(self) -> None: ...

    def getSummary(self) -> str: ...

    def flattenCopyResults(self) -> ContactResultVector: ...

    def to_arrays(self) -> ContactArrays:
        """
        Every result as one ContactArrays: row r of each array is result r.

        Rows follow this container's order: ContactResultMap.flattenCopyResults() order for a map,
        element order for a vector. Each array is a new C-contiguous copy that owns its buffer: it
        stays valid after clear(), and writing to it does not change the results. For n results it
        costs one pass in C++ instead of one Python object per field read.
        """

    def flattenMoveResults(self, results: ContactResultVector) -> None:
        """
        Move every result into `results` (cleared first); raises ContactResultHeldError, before moving anything, while an element of `results` is held.
        """

    def __len__(self) -> int: ...

    def at(self, key: tesseract_robotics.common.LinkIdPair | tuple[str, str]) -> ContactResultVector:
        """
        Copy of the results stored under `key`; raises KeyError when it is absent.
        """

    def getContainer(self) -> dict[tesseract_robotics.common.LinkIdPair, ContactResultVector]:
        """Copy of the underlying map, keyed by LinkIdPair."""

    def __iter__(self) -> Iterator[tuple[tesseract_robotics.common.LinkIdPair, ContactResultVector]]:
        """
        Iterate over (key, ContactResultVector) pairs, like C++ begin()/end(); a dict iterates keys only. Keys kept by clear() are included with empty vectors.
        """

    @overload
    def addContactResult(self, key: tesseract_robotics.common.LinkIdPair | tuple[str, str], result: ContactResult) -> ContactResult: ...

    @overload
    def addContactResult(self, key: tesseract_robotics.common.LinkIdPair | tuple[str, str], results: ContactResultVector) -> ContactResult: ...

    @overload
    def setContactResult(self, key: tesseract_robotics.common.LinkIdPair | tuple[str, str], result: ContactResult) -> ContactResult: ...

    @overload
    def setContactResult(self, key: tesseract_robotics.common.LinkIdPair | tuple[str, str], results: ContactResultVector) -> ContactResult: ...

    def shrinkToFit(self) -> None: ...

    def filter(self, fn: Callable[[tesseract_robotics.common.LinkIdPair | tuple[str, str], ContactResultVector], None]) -> None:
        """
        Call `fn(key, results)` for every pair; what `results` holds when `fn` returns replaces the pair's results (clear it to drop them). `results` is a copy: one kept past the call no longer edits the map.
        """

    def addInterpolatedCollisionResults(self, sub_segment_results: ContactResultMap, sub_segment_index: int, sub_segment_last_index: int, active_link_ids: Set[tesseract_robotics.common.LinkId | str], segment_dt: float, discrete: bool, filter: Callable[[tesseract_robotics.common.LinkIdPair | tuple[str, str], ContactResultVector], None] | None = None) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class ContactTrajectorySubstepResults:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, substep: int, start_state: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], end_state: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]) -> None: ...

    @overload
    def __init__(self, substep: int, state: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]) -> None: ...

    def __bool__(self) -> bool: ...

    def addContact(self, substep_number: int, start_substate: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], end_substate: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], new_contacts: ContactResultMap) -> None: ...

    def numContacts(self) -> int: ...

    def worstCollision(self) -> ContactResultVector: ...

    @property
    def contacts(self) -> ContactResultMap: ...

    @contacts.setter
    def contacts(self, arg: ContactResultMap, /) -> None: ...

    @property
    def substep(self) -> int: ...

    @substep.setter
    def substep(self, arg: int, /) -> None: ...

    @property
    def state0(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @state0.setter
    def state0(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def state1(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @state1.setter
    def state1(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

class ContactTrajectoryStepResults:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, step_number: int, start_state: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], end_state: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], num_substeps: int) -> None: ...

    @overload
    def __init__(self, step_number: int, state: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float]) -> None: ...

    def __bool__(self) -> bool: ...

    def addContact(self, step_number: int, substep_number: int, num_substeps: int, start_state: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], end_state: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], start_substate: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], end_substate: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], contacts: ContactResultMap) -> None: ...

    def resize(self, num_substeps: int) -> None: ...

    def numSubsteps(self) -> int: ...

    def numContacts(self) -> int: ...

    def worstSubstep(self) -> ContactTrajectorySubstepResults: ...

    def worstCollision(self) -> ContactResultVector: ...

    def mostCollisionsSubstep(self) -> ContactTrajectorySubstepResults: ...

    @property
    def substeps(self) -> list[ContactTrajectorySubstepResults]: ...

    @substeps.setter
    def substeps(self, arg: Sequence[ContactTrajectorySubstepResults], /) -> None: ...

    @property
    def step(self) -> int: ...

    @step.setter
    def step(self, arg: int, /) -> None: ...

    @property
    def state0(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @state0.setter
    def state0(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def state1(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]: ...

    @state1.setter
    def state1(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], /) -> None: ...

    @property
    def total_substeps(self) -> int: ...

    @total_substeps.setter
    def total_substeps(self, arg: int, /) -> None: ...

class ContactTrajectoryResults:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, j_ids: Sequence[tesseract_robotics.common.JointId | str]) -> None: ...

    @overload
    def __init__(self, j_ids: Sequence[tesseract_robotics.common.JointId | str], num_steps: int) -> None: ...

    def __bool__(self) -> bool: ...

    def addContact(self, step_number: int, substep_number: int, num_substeps: int, start_state: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], end_state: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], start_substate: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], end_substate: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | Sequence[float], contacts: ContactResultMap) -> None: ...

    def resize(self, num_steps: int) -> None: ...

    def numSteps(self) -> int: ...

    def numContacts(self) -> int: ...

    def worstStep(self) -> ContactTrajectoryStepResults: ...

    def worstCollision(self) -> ContactResultVector: ...

    def mostCollisionsStep(self) -> ContactTrajectoryStepResults: ...

    def trajectoryCollisionResultsTable(self) -> str: ...

    def collisionFrequencyPerLink(self) -> str: ...

    def condensedSummary(self) -> str: ...

    @property
    def steps(self) -> list[ContactTrajectoryStepResults]: ...

    @steps.setter
    def steps(self, arg: Sequence[ContactTrajectoryStepResults], /) -> None: ...

    @property
    def joint_ids(self) -> list[tesseract_robotics.common.JointId]: ...

    @joint_ids.setter
    def joint_ids(self, arg: Sequence[tesseract_robotics.common.JointId | str], /) -> None: ...

    @property
    def total_steps(self) -> int: ...

    @total_steps.setter
    def total_steps(self, arg: int, /) -> None: ...

class ContactResultValidator:
    """
    Approves or rejects contact results: subclass and implement `__call__(result) -> bool`.
    """

    def __init__(self) -> None: ...

    def __call__(self, result: ContactResult) -> bool: ...

class ContactRequest:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, type: ContactTestType) -> None: ...

    @property
    def type(self) -> ContactTestType: ...

    @type.setter
    def type(self, arg: ContactTestType, /) -> None: ...

    @property
    def calculate_penetration(self) -> bool: ...

    @calculate_penetration.setter
    def calculate_penetration(self, arg: bool, /) -> None: ...

    @property
    def calculate_distance(self) -> bool: ...

    @calculate_distance.setter
    def calculate_distance(self, arg: bool, /) -> None: ...

    @property
    def contact_limit(self) -> int: ...

    @contact_limit.setter
    def contact_limit(self, arg: int, /) -> None: ...

    @property
    def is_valid(self) -> ContactResultValidator | None:
        """
        Validator called on each contact; return False to reject it. None disables validation.
        """

    @is_valid.setter
    def is_valid(self, value: ContactResultValidator | None) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class ContactManagerConfig:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, default_margin: float) -> None: ...

    @property
    def default_margin(self) -> float | None: ...

    @default_margin.setter
    def default_margin(self, arg: float, /) -> None: ...

    @property
    def pair_margin_override_type(self) -> tesseract_robotics.common.CollisionMarginPairOverrideType: ...

    @pair_margin_override_type.setter
    def pair_margin_override_type(self, arg: tesseract_robotics.common.CollisionMarginPairOverrideType, /) -> None: ...

    @property
    def pair_margin_data(self) -> tesseract_robotics.common.CollisionMarginPairData: ...

    @pair_margin_data.setter
    def pair_margin_data(self, arg: tesseract_robotics.common.CollisionMarginPairData, /) -> None: ...

    @property
    def acm(self) -> tesseract_robotics.common.AllowedCollisionMatrix: ...

    @acm.setter
    def acm(self, arg: tesseract_robotics.common.AllowedCollisionMatrix, /) -> None: ...

    @property
    def acm_override_type(self) -> ACMOverrideType: ...

    @acm_override_type.setter
    def acm_override_type(self, arg: ACMOverrideType, /) -> None: ...

    @property
    def modify_object_enabled(self) -> dict[str, bool]: ...

    @modify_object_enabled.setter
    def modify_object_enabled(self, arg: Mapping[tesseract_robotics.common.LinkId, bool] | Mapping[str, bool], /) -> None: ...

    def incrementMargins(self, increment: float) -> None: ...

    def scaleMargins(self, scale: float) -> None: ...

    def validate(self) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class CollisionCheckConfig:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, contact_request: ContactRequest = ..., type: CollisionEvaluatorType = CollisionEvaluatorType.DISCRETE, longest_valid_segment_length: float = 0.005, check_program_mode: CollisionCheckProgramType = CollisionCheckProgramType.ALL, exit_condition: CollisionCheckExitType = CollisionCheckExitType.FIRST) -> None: ...

    @property
    def contact_request(self) -> ContactRequest: ...

    @contact_request.setter
    def contact_request(self, arg: ContactRequest, /) -> None: ...

    @property
    def type(self) -> CollisionEvaluatorType: ...

    @type.setter
    def type(self, arg: CollisionEvaluatorType, /) -> None: ...

    @property
    def longest_valid_segment_length(self) -> float: ...

    @longest_valid_segment_length.setter
    def longest_valid_segment_length(self, arg: float, /) -> None: ...

    @property
    def check_program_mode(self) -> CollisionCheckProgramType: ...

    @check_program_mode.setter
    def check_program_mode(self, arg: CollisionCheckProgramType, /) -> None: ...

    @property
    def exit_condition(self) -> CollisionCheckExitType: ...

    @exit_condition.setter
    def exit_condition(self, arg: CollisionCheckExitType, /) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class CollisionObjectSpec:
    """A single collision object's definition, for addCollisionObjects."""

    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, id: tesseract_robotics.common.LinkId | str, mask_id: int, shapes: Sequence[tesseract_robotics.geometry.Geometry], shape_poses: Sequence[tesseract_robotics.common.Isometry3d], enabled: bool = True) -> None: ...

    @property
    def id(self) -> tesseract_robotics.common.LinkId: ...

    @id.setter
    def id(self, arg: tesseract_robotics.common.LinkId | str, /) -> None: ...

    @property
    def mask_id(self) -> int: ...

    @mask_id.setter
    def mask_id(self, arg: int, /) -> None: ...

    @property
    def shapes(self) -> list[tesseract_robotics.geometry.Geometry]: ...

    @shapes.setter
    def shapes(self, arg: Sequence[tesseract_robotics.geometry.Geometry], /) -> None: ...

    @property
    def shape_poses(self) -> list[tesseract_robotics.common.Isometry3d]: ...

    @shape_poses.setter
    def shape_poses(self, arg: Sequence[tesseract_robotics.common.Isometry3d], /) -> None: ...

    @property
    def enabled(self) -> bool: ...

    @enabled.setter
    def enabled(self, arg: bool, /) -> None: ...

class DiscreteContactManager:
    def getName(self) -> str: ...

    def hasCollisionObject(self, name: tesseract_robotics.common.LinkId | str) -> bool: ...

    def removeCollisionObject(self, name: tesseract_robotics.common.LinkId | str) -> bool: ...

    def enableCollisionObject(self, name: tesseract_robotics.common.LinkId | str) -> bool: ...

    def disableCollisionObject(self, name: tesseract_robotics.common.LinkId | str) -> bool: ...

    def isCollisionObjectEnabled(self, name: tesseract_robotics.common.LinkId | str) -> bool: ...

    @overload
    def setCollisionObjectsTransform(self, id: tesseract_robotics.common.LinkId | str, pose: tesseract_robotics.common.Isometry3d) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, ids: Sequence[tesseract_robotics.common.LinkId | str], transforms: Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C', writable=False)]) -> None:
        """
        Set the world transform of each id from a stack of homogeneous matrices.

        Equivalent to the (ids, list[Isometry3d]) overload with Isometry3d(transforms[k]) for each k,
        without building those objects. An id the manager does not hold is skipped, with no error.
        Every transform is checked before any object moves; the GIL is released while they are set.

        Args:
            ids: K object ids (LinkId or str).
            transforms: (K, 4, 4) float64 array, row k the world pose of ids[k] (translation in m).
                A C-contiguous float64 array is read in place; any other layout or dtype is converted
                first. Another shape matches no overload (TypeError).

        Raises:
            TransformCountMismatchError: len(ids) != K.
            NotRotationError: transforms[k] is not a rigid transform, as Isometry3d(matrix) refuses
                it (bottom row other than [0, 0, 0, 1], a non-finite entry, or a rotation block with
                max|RᵀR − I| above EIGEN_DEFAULT_PREC); the message names k.
        """

    @overload
    def setCollisionObjectsTransform(self, ids: Sequence[tesseract_robotics.common.LinkId | str], poses: Sequence[tesseract_robotics.common.Isometry3d]) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, transforms: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d]) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, ids: Sequence[tesseract_robotics.common.LinkId | str], state: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d]) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, ids: Set[tesseract_robotics.common.LinkId | str], state: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d]) -> None:
        """
        Set each id's transform from `state`; raises IndexError if `state` lacks an id.
        """

    def getCollisionObjects(self) -> list[tesseract_robotics.common.LinkId]: ...

    def setActiveCollisionObjects(self, ids: Sequence[tesseract_robotics.common.LinkId | str]) -> None: ...

    def getActiveCollisionObjects(self) -> set[tesseract_robotics.common.LinkId]: ...

    def setDefaultCollisionMargin(self, default_collision_margin: float) -> None: ...

    def setCollisionMarginPair(self, name1: tesseract_robotics.common.LinkId | str, name2: tesseract_robotics.common.LinkId | str, collision_margin: float) -> None: ...

    def setCollisionMarginData(self, collision_margin_data: tesseract_robotics.common.CollisionMarginData) -> None: ...

    def setCollisionMarginPairData(self, pair_margin_data: tesseract_robotics.common.CollisionMarginPairData, override_type: tesseract_robotics.common.CollisionMarginPairOverrideType = tesseract_robotics.common.CollisionMarginPairOverrideType.REPLACE) -> None: ...

    def incrementCollisionMargin(self, increment: float) -> None: ...

    def setContactAllowedValidator(self, validator: tesseract_robotics.common.ContactAllowedValidator) -> None: ...

    def getContactAllowedValidator(self) -> tesseract_robotics.common.ContactAllowedValidator: ...

    def applyContactManagerConfig(self, config: ContactManagerConfig) -> None: ...

    def getCollisionMarginData(self) -> tesseract_robotics.common.CollisionMarginData: ...

    def addCollisionObject(self, name: tesseract_robotics.common.LinkId | str, mask_id: int, shapes: Sequence[tesseract_robotics.geometry.Geometry], shape_poses: Sequence[tesseract_robotics.common.Isometry3d], enabled: bool = True) -> bool: ...

    def getCollisionObjectGeometries(self, name: tesseract_robotics.common.LinkId | str) -> list[tesseract_robotics.geometry.Geometry]: ...

    def getCollisionObjectGeometriesTransforms(self, name: tesseract_robotics.common.LinkId | str) -> list[tesseract_robotics.common.Isometry3d]: ...

    def contactTest(self, collisions: ContactResultMap, request: ContactRequest) -> None: ...

    def contactTest_each(self, ids: Sequence[tesseract_robotics.common.LinkId | str], transforms: Annotated[NDArray[numpy.float64], dict(shape=(None, None, 4, 4), order='C', writable=False)], request: ContactRequest, *, threads: int = 1, full: bool = False) -> tuple[ContactArrays, Annotated[NDArray[numpy.int64], dict(shape=(None,), order='C')]]:
        """
        Check M discrete configurations of the same scene in one call.

        For configuration m, a clone sets the K objects in `ids` to `transforms[m]` and runs
        `contactTest`. Other objects keep their poses. The original manager stays unchanged.
        Only the supplied poses are checked. For swept motion between samples, use
        `checkTrajectory` with a continuous manager.

        Slot 0 holds the link whose name sorts first. Swapping the slots also reverses the
        normal. Within a configuration, rows sort by link names, shape and subshape IDs, then
        distance (NaN last). Ties keep the manager's order. With `ALL`, the Bullet and Coal
        tests give identical rows across thread counts. FCL clones can differ slightly in
        distance, points and normals, so close distances can change the order within a pair.
        With `FIRST`, the broad phase determines which contact is reported.

        Workers claim chunks of `ContactTestEach.chunk` configurations on a shared pool.
        With one thread or fewer than `ContactTestEach.inline_below` configurations, the
        caller runs the batch inline. The GIL is released from cloning through the final
        copy. A Python validator reacquires it for each callback. To reuse clones and
        buffers between calls, keep a `ContactTestEach` handle.

        Args:
            ids: K object ids (LinkId or str). A populated manager skips unknown ids. An empty
                manager requires no ids and returns empty contacts with M + 1 zero offsets.
            transforms: (M, K, 4, 4) float64 world poses, translation in m; [m, k] is ids[k]'s pose
                in configuration m.
            request: The ContactRequest of every query.
            threads: Maximum parallelism, 1 to 1024 (default 1). The pool size and number of
                chunks also bound how many workers can run concurrently.
            full: Include all fields. By default `transform`, `cc_time`, `cc_type` and
                `cc_transform` have zero rows.

        Returns:
            A `ContactArrays` and an int64 array of M + 1 offsets starting at zero. Slice
            `arrays.distance[offsets[m]:offsets[m + 1]]` for configuration m. Equal adjacent
            offsets mean no contacts were reported. The link table spans the whole batch.

        Raises:
            TransformCountMismatchError: len(ids) is not transforms.shape[1].
            NotRotationError: transforms[m, k] is not a rigid transform (named in the message).
            UnregisteredCollisionObjectError: ids supplied to an empty manager.
            ThreadCountError: threads outside 1 to 1024.
        """

    def clone(self) -> DiscreteContactManager:
        """An independent copy; it keeps this object alive (gh-72)."""

    def addCollisionObjects(self, objects: Sequence[CollisionObjectSpec]) -> bool:
        """
        Add the objects in order, as repeated addCollisionObject calls; a repeated id: the last entry decides. False if any failed; the rest are still added.
        """

    def removeCollisionObjects(self, ids: Sequence[tesseract_robotics.common.LinkId | str]) -> bool:
        """
        Remove the objects; False if any id was absent (the present ones are still removed).
        """

    @overload
    def setCollisionObjectsEnabled(self, enabled: Mapping[tesseract_robotics.common.LinkId, bool] | Mapping[str, bool]) -> bool:
        """Enable (True) or disable (False) each id; False if any id was absent."""

    @overload
    def setCollisionObjectsEnabled(self, ids: Sequence[tesseract_robotics.common.LinkId | str], enabled: bool) -> bool:
        """Enable or disable every id; False if any id was absent."""

    def getCollisionObjectsTransform(self, id: tesseract_robotics.common.LinkId | str) -> tesseract_robotics.common.Isometry3d:
        """
        The object's world transform; raises IndexError for an id the manager does not hold.
        """

class ContactTestEach:
    """
    contactTest_each with its worker pool and manager clones kept between calls.

    Bound to one DiscreteContactManager, which it keeps alive. Owns a pool of `threads` worker
    threads (started by the first run() that needs it), one clone of the manager per worker a
    run() could give work to (built by the calling thread before the workers start), and each
    worker's buffers.
    run() gives what manager.contactTest_each gives for the same arguments.

    Every run() first compares the manager with what the clones were built from. Objects added,
    removed, enabled or disabled, their geometry or shape poses, the active set, the margins or
    the contact-allowed validator changed: the clones are rebuilt. Only object poses changed:
    they are applied to the clones. An object's type id cannot be read from the manager: one
    removed and added back with the same geometry objects but another type id is not seen.
    The manager must not be changed while a run() is under way. A worker whose query raised
    (a Python validator's error) drops its clone. The pool's threads do not survive os.fork():
    make the handle in the process that uses it.

    Calls on one handle run one at a time (several Python threads may share it); calls on
    different handles run at once. A Python validator must not call run() on the handle that
    is running it: the inner call waits for the outer one, which waits for the validator.

    A worker keeps the capacity of its buffers between calls: once warm, the per-configuration
    loop allocates nothing outside the backend's contactTest. A worker holds a whole
    ContactResult (~784 B) per row until the copy, about 5x the lean output row (up to 10x
    reserved); a worker that held more than retained_rows rows in a call frees them after it,
    and one at or below the bound keeps its capacity. For a very large batch, several run()
    calls bound the peak.

    Args:
        manager: The manager whose objects, poses and settings every run() uses.
        threads: Worker threads, 1 to 1024. None (default): the CPUs this process may run on
            (its affinity mask on Linux, else the hardware concurrency). CPU quotas (cgroup
            cpu.max, docker --cpus) are not seen: under a quota pass threads. Capped at 1024.
        retained_rows: Rows a worker may hold in one call and keep reserved for the next
            (default 65536, about 51 MB per worker); 0 frees every worker's rows after each call.

    Raises:
        ThreadCountError: threads outside 1 to 1024, or threads None and the usable CPU count
            unknown.
    """

    def __init__(self, manager: DiscreteContactManager, *, threads: int | None = None, retained_rows: int = 65536) -> None: ...

    @property
    def threads(self) -> int:
        """Worker threads of this handle."""

    @property
    def retained_rows(self) -> int:
        """Rows a worker may hold in one call and keep reserved for the next."""

    def run(self, ids: Sequence[tesseract_robotics.common.LinkId | str], transforms: Annotated[NDArray[numpy.float64], dict(shape=(None, None, 4, 4), order='C', writable=False)], request: ContactRequest, *, full: bool = False) -> tuple[ContactArrays, Annotated[NDArray[numpy.int64], dict(shape=(None,), order='C')]]:
        """
        Contact test at each of M configurations, on the kept workers and clones.

        Same arguments, result and errors as DiscreteContactManager.contactTest_each, without
        `threads` (the handle's).
        """

    chunk: int = 8

    inline_below: int = 64

class ContinuousContactManager:
    def getName(self) -> str: ...

    def hasCollisionObject(self, name: tesseract_robotics.common.LinkId | str) -> bool: ...

    def removeCollisionObject(self, name: tesseract_robotics.common.LinkId | str) -> bool: ...

    def enableCollisionObject(self, name: tesseract_robotics.common.LinkId | str) -> bool: ...

    def disableCollisionObject(self, name: tesseract_robotics.common.LinkId | str) -> bool: ...

    def isCollisionObjectEnabled(self, name: tesseract_robotics.common.LinkId | str) -> bool: ...

    def addCollisionObject(self, name: tesseract_robotics.common.LinkId | str, mask_id: int, shapes: Sequence[tesseract_robotics.geometry.Geometry], shape_poses: Sequence[tesseract_robotics.common.Isometry3d], enabled: bool = True) -> bool: ...

    def getCollisionObjectGeometries(self, name: tesseract_robotics.common.LinkId | str) -> list[tesseract_robotics.geometry.Geometry]: ...

    def getCollisionObjectGeometriesTransforms(self, name: tesseract_robotics.common.LinkId | str) -> list[tesseract_robotics.common.Isometry3d]: ...

    @overload
    def setCollisionObjectsTransform(self, id: tesseract_robotics.common.LinkId | str, pose: tesseract_robotics.common.Isometry3d) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, ids: Sequence[tesseract_robotics.common.LinkId | str], transforms: Annotated[NDArray[numpy.float64], dict(shape=(None, 4, 4), order='C', writable=False)]) -> None:
        """
        Set the world transform of each id from a stack of homogeneous matrices.

        Equivalent to the (ids, list[Isometry3d]) overload with Isometry3d(transforms[k]) for each k,
        without building those objects. An id the manager does not hold is skipped, with no error.
        Every transform is checked before any object moves; the GIL is released while they are set.

        Args:
            ids: K object ids (LinkId or str).
            transforms: (K, 4, 4) float64 array, row k the world pose of ids[k] (translation in m).
                A C-contiguous float64 array is read in place; any other layout or dtype is converted
                first. Another shape matches no overload (TypeError).

        Raises:
            TransformCountMismatchError: len(ids) != K.
            NotRotationError: transforms[k] is not a rigid transform, as Isometry3d(matrix) refuses
                it (bottom row other than [0, 0, 0, 1], a non-finite entry, or a rotation block with
                max|RᵀR − I| above EIGEN_DEFAULT_PREC); the message names k.
        """

    @overload
    def setCollisionObjectsTransform(self, ids: Sequence[tesseract_robotics.common.LinkId | str], poses: Sequence[tesseract_robotics.common.Isometry3d]) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, transforms: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d]) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, id: tesseract_robotics.common.LinkId | str, pose1: tesseract_robotics.common.Isometry3d, pose2: tesseract_robotics.common.Isometry3d) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, ids: Sequence[tesseract_robotics.common.LinkId | str], pose1: Sequence[tesseract_robotics.common.Isometry3d], pose2: Sequence[tesseract_robotics.common.Isometry3d]) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, pose1: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d], pose2: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d]) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, ids: Sequence[tesseract_robotics.common.LinkId | str], state0: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d], state1: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d]) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, ids: Set[tesseract_robotics.common.LinkId | str], state0: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d], state1: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d]) -> None:
        """
        Cast each id from `state0` to `state1`; raises IndexError, moving nothing, if either map lacks an id. An id both maps have and the manager does not hold is skipped, with no error.
        """

    @overload
    def setCollisionObjectsTransform(self, ids: Sequence[tesseract_robotics.common.LinkId | str], state: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d]) -> None: ...

    @overload
    def setCollisionObjectsTransform(self, ids: Set[tesseract_robotics.common.LinkId | str], state: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d]) -> None:
        """
        Set each id's transform from `state`; raises IndexError if `state` lacks an id.
        """

    @overload
    def setCollisionObjectsTransformCast(self, id: tesseract_robotics.common.LinkId | str, pose1: tesseract_robotics.common.Isometry3d, pose2: tesseract_robotics.common.Isometry3d) -> None: ...

    @overload
    def setCollisionObjectsTransformCast(self, ids: Sequence[tesseract_robotics.common.LinkId | str], pose1: Sequence[tesseract_robotics.common.Isometry3d], pose2: Sequence[tesseract_robotics.common.Isometry3d]) -> None: ...

    @overload
    def setCollisionObjectsTransformCast(self, pose1: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d], pose2: Mapping[tesseract_robotics.common.LinkId, tesseract_robotics.common.Isometry3d] | Mapping[str, tesseract_robotics.common.Isometry3d]) -> None: ...

    def getCollisionObjects(self) -> list[tesseract_robotics.common.LinkId]: ...

    def setActiveCollisionObjects(self, ids: Sequence[tesseract_robotics.common.LinkId | str]) -> None: ...

    def getActiveCollisionObjects(self) -> set[tesseract_robotics.common.LinkId]: ...

    def setCollisionMarginData(self, collision_margin_data: tesseract_robotics.common.CollisionMarginData) -> None: ...

    def getCollisionMarginData(self) -> tesseract_robotics.common.CollisionMarginData: ...

    def setDefaultCollisionMargin(self, default_collision_margin: float) -> None: ...

    def setCollisionMarginPair(self, name1: tesseract_robotics.common.LinkId | str, name2: tesseract_robotics.common.LinkId | str, collision_margin: float) -> None: ...

    def setCollisionMarginPairData(self, pair_margin_data: tesseract_robotics.common.CollisionMarginPairData, override_type: tesseract_robotics.common.CollisionMarginPairOverrideType = tesseract_robotics.common.CollisionMarginPairOverrideType.REPLACE) -> None: ...

    def incrementCollisionMargin(self, increment: float) -> None: ...

    def setContactAllowedValidator(self, validator: tesseract_robotics.common.ContactAllowedValidator) -> None: ...

    def getContactAllowedValidator(self) -> tesseract_robotics.common.ContactAllowedValidator: ...

    def applyContactManagerConfig(self, config: ContactManagerConfig) -> None: ...

    def contactTest(self, collisions: ContactResultMap, request: ContactRequest) -> None: ...

    def contactTest_each(self, ids: Sequence[tesseract_robotics.common.LinkId | str], starts: Annotated[NDArray[numpy.float64], dict(shape=(None, None, 4, 4), order='C', writable=False)], ends: Annotated[NDArray[numpy.float64], dict(shape=(None, None, 4, 4), order='C', writable=False)], request: ContactRequest, *, threads: int = 1) -> tuple[ContactArrays, Annotated[NDArray[numpy.int64], dict(shape=(None,), order='C')]]:
        """
        Check M independent sweeps of K collision objects in input order.

        Sweep m sets the objects to starts[m] and ends[m] with the two-pose overload of
        setCollisionObjectsTransform and calls contactTest once. No sweep joins adjacent rows.
        The manager stays unchanged. Workers use private clones and the same dynamic scheduling
        as DiscreteContactManager.contactTest_each. Keep the manager and inputs unchanged until
        the call returns. The GIL is released for the batch, except for Python callbacks.

        Args:
            ids: K moving object IDs (LinkId or str), in column order. An empty manager requires
                no ids and returns empty contacts with M + 1 zero offsets.
            starts: (M, K, 4, 4) float64 start poses in the world frame, translation in metres.
            ends: (M, K, 4, 4) float64 end poses in the same frame and order.
            request: ContactRequest used for every sweep.
            threads: Maximum workers, 1 to 1024. Defaults to 1. Small batches run inline.

        Returns:
            (arrays, offsets) with all ContactArrays fields and (M + 1,) int64 offsets. Sweep m
            occupies rows offsets[m]:offsets[m + 1]. Each pair is ordered by link name, including
            both slots of transform, cc_time, cc_type and cc_transform. The normal points from
            slot 0 to slot 1. A free sweep repeats the preceding offset.

        Raises:
            TransformCountMismatchError: The sweep counts differ or either width differs from len(ids).
            NotRotationError: A start or end pose is invalid. The message names its indices.
            UnregisteredCollisionObjectError: ids supplied to an empty manager.
            ThreadCountError: threads outside 1 to 1024.
        """

    def clone(self) -> ContinuousContactManager:
        """An independent copy; it keeps this object alive (gh-72)."""

    def addCollisionObjects(self, objects: Sequence[CollisionObjectSpec]) -> bool:
        """
        Add the objects in order, as repeated addCollisionObject calls; a repeated id: the last entry decides. False if any failed; the rest are still added.
        """

    def removeCollisionObjects(self, ids: Sequence[tesseract_robotics.common.LinkId | str]) -> bool:
        """
        Remove the objects; False if any id was absent (the present ones are still removed).
        """

    @overload
    def setCollisionObjectsEnabled(self, enabled: Mapping[tesseract_robotics.common.LinkId, bool] | Mapping[str, bool]) -> bool:
        """Enable (True) or disable (False) each id; False if any id was absent."""

    @overload
    def setCollisionObjectsEnabled(self, ids: Sequence[tesseract_robotics.common.LinkId | str], enabled: bool) -> bool:
        """Enable or disable every id; False if any id was absent."""

    def getCollisionObjectsTransform(self, id: tesseract_robotics.common.LinkId | str) -> tesseract_robotics.common.Isometry3d:
        """
        The object's world transform; raises IndexError for an id the manager does not hold.
        """

class NarrowphaseStats:
    """
    Narrowphase totals on one thread since its last resetNarrowphaseStats().
    """

    @property
    def leaf_tests(self) -> int:
        """
        Narrowphase calls on one primitive (or its cast hull) against one mesh triangle.
        """

    @property
    def primitive_tests(self) -> int:
        """Narrowphase calls on two primitives, no triangle."""

    @property
    def box_tests(self) -> int:
        """
        Bounding-volume tests inside mesh hierarchies; counted per engine, not comparable across engines.
        """

def narrowphaseStats() -> NarrowphaseStats:
    """
    A copy of the calling thread's narrowphase totals since its last resetNarrowphaseStats().
    """

def resetNarrowphaseStats() -> None:
    """
    Zero the calling thread's narrowphase totals; other threads' totals are unchanged.
    """

class ImplicitSDFShape:
    """
    Callback representation of a signed-distance shape in world coordinates.
    """

    def __init__(self) -> None: ...

    @property
    def distance(self) -> Callable[[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]], float]:
        """Signed distance at a world point (negative inside)"""

    @distance.setter
    def distance(self, arg: Callable[[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], float], /) -> None: ...

    @property
    def gradient(self) -> Callable[[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]], Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]]:
        """Gradient of `distance` at a world point"""

    @gradient.setter
    def gradient(self, arg: Callable[[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], /) -> None: ...

    @property
    def aabb(self) -> tuple[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')], Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]]:
        """
        World axis-aligned bounds of the region searched for contacts, as (min, max)
        """

    @aabb.setter
    def aabb(self, arg: tuple[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], /) -> None: ...

    def isValid(self) -> bool:
        """Whether the shape has all data the solver needs"""

class ImplicitSDFCollisionConfig:
    """Settings of the multi-start implicit SDF collision solver."""

    def __init__(self) -> None: ...

    @property
    def initial_sample_count(self) -> int: ...

    @initial_sample_count.setter
    def initial_sample_count(self, arg: int, /) -> None: ...

    @property
    def max_iterations(self) -> int: ...

    @max_iterations.setter
    def max_iterations(self, arg: int, /) -> None: ...

    @property
    def max_contacts(self) -> int: ...

    @max_contacts.setter
    def max_contacts(self, arg: int, /) -> None: ...

    @property
    def contact_margin(self) -> float: ...

    @contact_margin.setter
    def contact_margin(self, arg: float, /) -> None: ...

    @property
    def minimum_step(self) -> float: ...

    @minimum_step.setter
    def minimum_step(self, arg: float, /) -> None: ...

    @property
    def duplicate_tolerance(self) -> float: ...

    @duplicate_tolerance.setter
    def duplicate_tolerance(self, arg: float, /) -> None: ...

class ImplicitSDFContact:
    """A contact between two implicit shapes."""

    def __init__(self) -> None: ...

    @property
    def distance(self) -> float: ...

    @distance.setter
    def distance(self, arg: float, /) -> None: ...

    @property
    def point(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    @point.setter
    def point(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], /) -> None: ...

    @property
    def normal(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    @normal.setter
    def normal(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float], /) -> None: ...

    @property
    def nearest_points(self) -> list[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]]: ...

    @nearest_points.setter
    def nearest_points(self, arg: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], /) -> None: ...

def collideImplicitSDF(shape0: ImplicitSDFShape, shape1: ImplicitSDFShape, config: ImplicitSDFCollisionConfig = ...) -> list[ImplicitSDFContact]:
    """Contacts between two implicit shapes, within config.contact_margin."""

def makeImplicitSDFShape(geometry: tesseract_robotics.geometry.Geometry, pose: tesseract_robotics.common.Isometry3d) -> ImplicitSDFShape:
    """
    World-coordinate implicit shape of a box, sphere, cylinder, cone, capsule or SDF geometry; an invalid shape (isValid() False) for other geometry. The shape's callables keep the geometry alive.
    """

class ContactManagerCreationError(RuntimeError):
    """
    A configured contact manager factory was found but its create threw (including validation of the plugin config against the factory's schema). The message names the manager, the factory class and the original error. A factory that cannot be found is not this error: creation returns None.
    """

class ContactManagersPluginFactory:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, config_path: os.PathLike, locator: tesseract_robotics.common.ResourceLocator) -> None: ...

    @overload
    def __init__(self, config: str, locator: tesseract_robotics.common.ResourceLocator) -> None: ...

    def addSearchPath(self, path: str) -> None: ...

    def getSearchPaths(self) -> list[str]: ...

    def clearSearchPaths(self) -> None: ...

    def addSearchLibrary(self, library_name: str) -> None: ...

    def getSearchLibraries(self) -> list[str]: ...

    def clearSearchLibraries(self) -> None: ...

    def addDiscreteContactManagerPlugin(self, name: str, plugin_info: tesseract_robotics.common.PluginInfo) -> None: ...

    def getDiscreteContactManagerPlugins(self) -> dict[str, tesseract_robotics.common.PluginInfo]: ...

    def removeDiscreteContactManagerPlugin(self, name: str) -> None: ...

    def setDefaultDiscreteContactManagerPlugin(self, name: str) -> None: ...

    def hasDiscreteContactManagerPlugins(self) -> bool: ...

    def getDefaultDiscreteContactManagerPlugin(self) -> str: ...

    def addContinuousContactManagerPlugin(self, name: str, plugin_info: tesseract_robotics.common.PluginInfo) -> None: ...

    def getContinuousContactManagerPlugins(self) -> dict[str, tesseract_robotics.common.PluginInfo]: ...

    def removeContinuousContactManagerPlugin(self, name: str) -> None: ...

    def setDefaultContinuousContactManagerPlugin(self, name: str) -> None: ...

    def hasContinuousContactManagerPlugins(self) -> bool: ...

    def getDefaultContinuousContactManagerPlugin(self) -> str: ...

    @overload
    def createDiscreteContactManager(self, name: str) -> DiscreteContactManager: ...

    @overload
    def createDiscreteContactManager(self, name: str, plugin_info: tesseract_robotics.common.PluginInfo) -> DiscreteContactManager: ...

    @overload
    def createContinuousContactManager(self, name: str) -> ContinuousContactManager: ...

    @overload
    def createContinuousContactManager(self, name: str, plugin_info: tesseract_robotics.common.PluginInfo) -> ContinuousContactManager: ...

    def saveConfig(self, file_path: str | os.PathLike) -> None: ...

    def getConfig(self) -> str:
        """The factory configuration as a YAML document string."""

class InvalidVertexScalingError(ValueError):
    """
    A centroid needs at least one vertex. Scaling inputs and results must be finite.
    """

@overload
def scaleVertices(vertices: Annotated[NDArray[numpy.float64], dict(shape=(None, 3), device='cpu', writable=False)], scale: Annotated[NDArray[numpy.float64], dict(shape=(3), device='cpu', writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 3), order='C')]:
    """
    Scale (N, 3) float64 vertices in metres about their centroid, the arithmetic mean of the rows. The three dimensionless scale factors act along the vertex frame's axes and may be zero or negative. Strides must be whole elements. Return an independent C-contiguous float64 array of the same shape in the same frame, leaving all inputs unchanged. Raises InvalidVertexScalingError for an empty array or a non-finite input or result.
    """

@overload
def scaleVertices(vertices: Annotated[NDArray[numpy.float64], dict(shape=(None, 3), device='cpu', writable=False)], center: Annotated[NDArray[numpy.float64], dict(shape=(3), device='cpu', writable=False)] | Sequence[float], scale: Annotated[NDArray[numpy.float64], dict(shape=(3), device='cpu', writable=False)] | Sequence[float]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 3), order='C')]:
    """
    Scale (N, 3) float64 vertices about center, both in metres in the same frame. The three dimensionless scale factors act along that frame's axes and may be zero or negative. Strides must be whole elements. Empty (0, 3) arrays are valid. Return an independent C-contiguous float64 array of the same shape in the same frame, leaving all inputs unchanged. Raises InvalidVertexScalingError for a non-finite input or result.
    """

def makeConvexMesh(mesh: tesseract_robotics.geometry.Mesh) -> tesseract_robotics.geometry.ConvexMesh:
    """Create a ConvexMesh from a Mesh using bullet's convex hull algorithm."""

class ConvexHullError(RuntimeError):
    """createConvexHull failed: Bullet could not apply the requested shrink."""

def createConvexHull(input: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], shrink: float = -1.0, shrink_clamp: float = -1.0) -> tuple[int, list[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]], Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')]]:
    """
    Convex hull of a point set (Bullet). Returns (n_faces, vertices, faces); faces is a flat array of [count, i0, i1, ...] per face. shrink > 0 moves each face inwards by that amount; shrink_clamp > 0 caps it at shrink_clamp times the hull's inner radius. Raises ConvexHullError when the shrink cannot be applied.
    """

class MalformedFacesError(ValueError):
    """
    A faces array has a count running past its end or an index outside the vertices.
    """

class NonTriangleFaceError(ValueError):
    """
    ConvexDecomposition.compute got a face that is not a triangle (count != 3).
    """

class FillMode(enum.Enum):
    FLOOD_FILL = 0

    SURFACE_ONLY = 1

    RAYCAST_FILL = 2

class VHACDParameters:
    def __init__(self) -> None: ...

    @property
    def max_convex_hulls(self) -> int: ...

    @max_convex_hulls.setter
    def max_convex_hulls(self, arg: int, /) -> None: ...

    @property
    def resolution(self) -> int: ...

    @resolution.setter
    def resolution(self, arg: int, /) -> None: ...

    @property
    def minimum_volume_percent_error_allowed(self) -> float: ...

    @minimum_volume_percent_error_allowed.setter
    def minimum_volume_percent_error_allowed(self, arg: float, /) -> None: ...

    @property
    def max_recursion_depth(self) -> int: ...

    @max_recursion_depth.setter
    def max_recursion_depth(self, arg: int, /) -> None: ...

    @property
    def shrinkwrap(self) -> bool: ...

    @shrinkwrap.setter
    def shrinkwrap(self, arg: bool, /) -> None: ...

    @property
    def fill_mode(self) -> FillMode: ...

    @fill_mode.setter
    def fill_mode(self, arg: FillMode, /) -> None: ...

    @property
    def max_num_vertices_per_ch(self) -> int: ...

    @max_num_vertices_per_ch.setter
    def max_num_vertices_per_ch(self, arg: int, /) -> None: ...

    @property
    def async_ACD(self) -> bool: ...

    @async_ACD.setter
    def async_ACD(self, arg: bool, /) -> None: ...

    @property
    def min_edge_length(self) -> int: ...

    @min_edge_length.setter
    def min_edge_length(self, arg: int, /) -> None: ...

    @property
    def find_best_plane(self) -> bool: ...

    @find_best_plane.setter
    def find_best_plane(self, arg: bool, /) -> None: ...

    def print(self) -> None:
        """Print the parameters to stdout."""

class ConvexDecomposition:
    def compute(self, vertices: Sequence[Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] | Sequence[float]], faces: Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')] | Sequence[int], verbose: bool = True) -> list[tesseract_robotics.geometry.ConvexMesh]:
        """
        Split a triangle mesh into convex hulls. faces is a flat array of [3, i0, i1, i2] per triangle. Raises NonTriangleFaceError for any other count, MalformedFacesError for a count running past the end or an index outside vertices.
        """

class ConvexDecompositionVHACD(ConvexDecomposition):
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, params: VHACDParameters) -> None: ...
