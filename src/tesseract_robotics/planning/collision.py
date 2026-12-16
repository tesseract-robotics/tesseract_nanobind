"""Discrete collision queries that answer for the requested state (`Robot.contacts`).

A `DiscreteContactManager` from an environment is an independent clone: it keeps the link poses it
last received and the geometry the environment had when it was cloned, and answers from those
without error. `DiscreteContactQuery` holds one manager for speed and rebuilds it whenever the
environment's scene or active manager changes, so reuse cannot change an answer.

The key is the scene graph object, the revision and the active manager's name, all O(1) to read.
Within the life of one scene graph the environment only appends commands, and each one raises the
revision. `Environment.reset()` winds the revision back, but it, `clear()` plus `init()`, and
`clone()` each build a new graph, and holding the old one means its identity cannot be reused. The
command history cannot key this: `reset()` keeps the same command objects while it builds a new
scene. Timestamps cannot either, they move on every state change.

Edits made directly to a scene graph are not commands, so they do not change the key.
"""

from __future__ import annotations

import threading
from collections import Counter
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from typing import NewType

import numpy as np
from numpy.typing import ArrayLike, NDArray

from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    DiscreteContactManager,
)
from tesseract_robotics.common import JointId
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning.errors import (
    AmbiguousJointNamesError,
    DuplicateJointError,
    JointCountMismatchError,
    JointNamesRequiredError,
    JointNamesTypeError,
    JointNotFoundError,
    JointValueTypeError,
    NoContactManagerError,
    NonFiniteJointValueError,
    UninitializedEnvironmentError,
)
from tesseract_robotics.scene_graph import SceneGraph, SceneState

Metres = NewType("Metres", float)
# (3,) position in the world frame, m
WorldPoint = NewType("WorldPoint", np.ndarray)
# (3,) direction in the world frame: unit length, or zero where none is defined
WorldDirection = NewType("WorldDirection", np.ndarray)

# numpy dtype kinds that are real numbers: float, signed and unsigned integer. Bool is not among
# them: a flag is not a joint value, and it would silently read as 0 or 1.
REAL_DTYPE_KINDS = "fiu"


@dataclass(frozen=True, eq=False)
class Contact:
    """Two collision shapes in contact or closer than the margin, in a canonical form.

    A link with several collision shapes gives one `Contact` per pair of shapes, so a link pair can
    appear more than once. The links are ordered `link_a < link_b`, whichever way round the contact
    manager found them.

    Attributes:
        link_a: First link of the pair; sorts before `link_b`.
        link_b: Second link of the pair.
        distance: Signed distance (m); negative when the shapes overlap.
        point_a: Nearest point on `link_a` (world frame, m).
        point_b: Nearest point on `link_b` (world frame, m).
        normal: Direction from `link_a` towards `link_b` (world frame). Where none is defined, at
            coincident centres for example, it is what the contact manager reports.
    """

    link_a: str
    link_b: str
    distance: Metres
    point_a: WorldPoint
    point_b: WorldPoint
    normal: WorldDirection

    def __eq__(self, other: object) -> bool:
        """Exact equality, field by field; the array fields rule out the generated `__eq__`."""
        if not isinstance(other, Contact):
            return NotImplemented
        return (
            self.link_a == other.link_a
            and self.link_b == other.link_b
            and self.distance == other.distance
            and np.array_equal(self.point_a, other.point_a)
            and np.array_equal(self.point_b, other.point_b)
            and np.array_equal(self.normal, other.normal)
        )

    __hash__ = None  # type: ignore[assignment]


def _canonical_contacts(results: ContactResultMap) -> tuple[Contact, ...]:
    """Every result as a `Contact`, sorted by link pair and then by shape index.

    The shape indices are exact, so numeric noise cannot reorder contacts. The distance and points
    only break ties between contacts of one shape pair.
    """
    arrays = results.to_arrays()
    names = [link.name() for link in arrays.links]
    ordered: list[tuple[tuple[object, ...], Contact]] = []
    for row, link_index in enumerate(arrays.link_index.tolist()):
        a, b = (0, 1) if names[link_index[0]] < names[link_index[1]] else (1, 0)
        # copies: a view would keep every row's array alive
        point_a = arrays.nearest_points[row, a].copy()
        point_b = arrays.nearest_points[row, b].copy()
        normal = arrays.normal[row].copy()
        contact = Contact(
            link_a=names[link_index[a]],
            link_b=names[link_index[b]],
            distance=Metres(float(arrays.distance[row])),
            point_a=WorldPoint(point_a),
            point_b=WorldPoint(point_b),
            normal=WorldDirection(normal if a == 0 else -normal),
        )
        shapes = [(arrays.shape_id[row, k], arrays.subshape_id[row, k]) for k in (a, b)]
        key = (
            contact.link_a,
            contact.link_b,
            *shapes,
            contact.distance,
            point_a.tolist(),
            point_b.tolist(),
        )
        ordered.append((key, contact))
    ordered.sort(key=lambda pair: pair[0])
    return tuple(contact for _, contact in ordered)


def _joint_name(joint: object) -> str:
    if isinstance(joint, JointId):
        return joint.name()
    if isinstance(joint, str):
        return joint
    raise JointNamesTypeError(f"Joint names must be str or JointId, got {joint!r}")


def _real_values(values: object, count: int) -> NDArray[np.float64]:
    try:
        array = np.asarray(values)
    except ValueError as error:
        raise JointValueTypeError(
            f"Joint values are not an array of numbers: {values!r}"
        ) from error
    # An empty list is float64 and passes; an object, string, complex or bool array does not.
    if array.dtype.kind not in REAL_DTYPE_KINDS:
        raise JointValueTypeError(f"Joint values must be real numbers, got {values!r}")
    if array.shape != (count,):
        raise JointCountMismatchError(
            f"{count} joint names but joint_values has shape {array.shape}"
        )
    return array.astype(np.float64)


def _named_values(
    joint_values: Mapping[str, float] | ArrayLike,
    joint_names: Sequence[str] | None,
) -> tuple[list[str], NDArray[np.float64]]:
    raw_names: Iterable[object]
    raw_values: object
    if isinstance(joint_values, Mapping):
        if joint_names is not None:
            raise AmbiguousJointNamesError("joint_names given with a mapping of joint values")
        raw_names, raw_values = joint_values, list(joint_values.values())
    else:
        if joint_names is None:
            raise JointNamesRequiredError("joint_names required when joint_values is a sequence")
        if isinstance(joint_names, str | bytes) or not isinstance(joint_names, Iterable):
            raise JointNamesTypeError(f"joint_names must be a sequence, got {joint_names!r}")
        raw_names, raw_values = joint_names, joint_values
    names = [_joint_name(joint) for joint in raw_names]
    return names, _real_values(raw_values, len(names))


def _require_settable(env: Environment, names: list[str]) -> None:
    repeated = [name for name, count in Counter(names).items() if count > 1]
    if repeated:
        raise DuplicateJointError(f"Joints given more than once: {repeated}")
    active = {joint.name() for joint in env.getActiveJointIds()}
    unknown = [name for name in names if name not in active]
    if unknown:
        raise JointNotFoundError(f"Not active joints of this environment: {unknown}")


def _require_finite(state: SceneState) -> None:
    """Refuse a state with no defined pose; a manager would answer it with "no collision"."""
    bad = [name for name, value in state.joints.items() if not np.isfinite(value)]
    if bad:
        raise NonFiniteJointValueError(f"Joint values are not finite: {bad}")
    floating = state.floating_joints
    bad = [name for name, pose in floating.items() if not np.isfinite(pose.matrix).all()]
    if bad:
        raise NonFiniteJointValueError(f"Floating joint poses are not finite: {bad}")


@dataclass(frozen=True)
class _HeldManager:
    """A contact manager and the key of the scene it was cloned from."""

    manager: DiscreteContactManager
    graph: SceneGraph
    revision: int
    plugin: str

    def answers_for(self, graph: SceneGraph, revision: int, plugin: str) -> bool:
        return graph is self.graph and revision == self.revision and plugin == self.plugin


class DiscreteContactQuery:
    """Answers contact queries, holding one contact manager between them.

    Queries on one instance are serialized: the pose update and the contact test run as one step on
    the shared manager, so concurrent queries cannot see each other's poses. Commands applied to the
    environment while a query runs are not covered.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._held: _HeldManager | None = None

    def _current_manager(self, env: Environment) -> DiscreteContactManager:
        # The key is read before the clone: a command landing in between leaves a manager newer than
        # its key, which costs one extra rebuild and never a stale answer.
        graph = env.getSceneGraph()
        revision = env.getRevision()
        plugin = env.getContactManagersPluginInfo().discrete_plugin_infos.default_plugin
        if self._held is None or not self._held.answers_for(graph, revision, plugin):
            manager = env.getDiscreteContactManager()
            if manager is None:
                raise NoContactManagerError(
                    f"The environment has no discrete contact manager (active: {plugin!r}); "
                    "its SRDF configures no contact manager plugins"
                )
            manager.setActiveCollisionObjects(env.getActiveLinkIds())
            self._held = _HeldManager(manager, graph, revision, plugin)
        return self._held.manager

    def contacts(
        self,
        env: Environment,
        joint_values: Mapping[str, float] | ArrayLike | None = None,
        joint_names: Sequence[str] | None = None,
    ) -> tuple[Contact, ...]:
        """Every contact at a joint state; `Robot.contacts` documents the contract.

        Args:
            env: Environment supplying geometry, allowed collisions and margins.
            joint_values: Values by name, or paired with `joint_names`; None for the current state.
            joint_names: Names for a sequence of `joint_values`.

        Returns:
            The contacts in canonical form and order.
        """
        # First: getActiveJointIds dereferences a null state solver on an environment without one.
        if not env.isInitialized():
            raise UninitializedEnvironmentError("The environment holds no scene to check")
        if joint_values is None:
            if joint_names is not None:
                raise JointCountMismatchError("joint_names given without joint_values")
            state = env.getState()
        else:
            names, values = _named_values(joint_values, joint_names)
            _require_settable(env, names)
            state = env.getState(names, values)
        _require_finite(state)

        results = ContactResultMap()
        with self._lock:
            manager = self._current_manager(env)
            manager.setCollisionObjectsTransform(state.link_transforms)
            manager.contactTest(results, ContactRequest(ContactTestType.ALL))
        return _canonical_contacts(results)
