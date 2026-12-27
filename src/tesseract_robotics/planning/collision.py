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
from collections.abc import Collection, Iterator, Sequence
from dataclasses import dataclass
from typing import NewType

import numpy as np
from numpy.typing import ArrayLike

from tesseract_robotics.collision import (
    ContactArrays,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    DiscreteContactManager,
)
from tesseract_robotics.common import JointId
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning._joint_vectors import (
    REAL_DTYPE_KINDS as REAL_DTYPE_KINDS,
)
from tesseract_robotics.planning._joint_vectors import (
    JointValueMapping,
    named_joint_values,
)
from tesseract_robotics.planning.errors import (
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


def _ordered_contacts(
    arrays: ContactArrays, names: list[str], start: int = 0, stop: int | None = None
) -> Iterator[tuple[Contact, int, int, int]]:
    """Canonical contacts with their original row and slots for link-specific cast data.

    The shape indices are exact, so numeric noise cannot reorder contacts. The distance and points
    only break ties between contacts of one shape pair.
    """
    points, normals, distances = arrays.nearest_points, arrays.normal, arrays.distance
    shape_ids, subshape_ids = arrays.shape_id, arrays.subshape_id
    ordered: list[tuple[tuple[object, ...], Contact, int, int, int]] = []
    for row, link_index in enumerate(arrays.link_index[start:stop].tolist(), start):
        a, b = (0, 1) if names[link_index[0]] < names[link_index[1]] else (1, 0)
        # copies: a view would keep every row's array alive
        point_a = points[row, a].copy()
        point_b = points[row, b].copy()
        normal = normals[row].copy()
        contact = Contact(
            link_a=names[link_index[a]],
            link_b=names[link_index[b]],
            distance=Metres(float(distances[row])),
            point_a=WorldPoint(point_a),
            point_b=WorldPoint(point_b),
            normal=WorldDirection(normal if a == 0 else -normal),
        )
        shapes = [(shape_ids[row, k], subshape_ids[row, k]) for k in (a, b)]
        key = (
            contact.link_a,
            contact.link_b,
            *shapes,
            contact.distance,
            point_a.tolist(),
            point_b.tolist(),
        )
        ordered.append((key, contact, row, a, b))
    ordered.sort(key=lambda pair: pair[0])
    for _, contact, row, a, b in ordered:
        yield contact, row, a, b


def _canonical_contacts(
    arrays: ContactArrays, names: list[str], start: int = 0, stop: int | None = None
) -> tuple[Contact, ...]:
    return tuple(contact for contact, _, _, _ in _ordered_contacts(arrays, names, start, stop))


def _require_finite(state: SceneState, *, overridden: Collection[str] = ()) -> None:
    """Refuse a state with no defined pose; a manager would answer it with "no collision"."""
    bad = [
        name
        for name, value in state.joints.items()
        if name not in overridden and not np.isfinite(value)
    ]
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
        joint_values: JointValueMapping | ArrayLike | None = None,
        joint_names: Sequence[str | JointId] | None = None,
    ) -> tuple[Contact, ...]:
        """Every contact at a joint state; `Robot.contacts` documents the contract.

        Args:
            env: Environment supplying geometry, allowed collisions and margins.
            joint_values: Values by name, or paired with `joint_names`; None for the current state.
            joint_names: Names for a sequence of `joint_values`.

        Returns:
            The contacts in canonical form and order.
        """
        if joint_values is None and joint_names is None:
            if not env.isInitialized():
                raise UninitializedEnvironmentError("The environment holds no scene to check")
            state = env.getState()
        else:
            names, values = named_joint_values(env, joint_values, joint_names)
            state = env.getState(names, values)
        _require_finite(state)

        results = ContactResultMap()
        with self._lock:
            manager = self._current_manager(env)
            manager.setCollisionObjectsTransform(state.link_transforms)
            manager.contactTest(results, ContactRequest(ContactTestType.ALL))
        arrays = results.to_arrays()
        return _canonical_contacts(arrays, [link.name() for link in arrays.links])
