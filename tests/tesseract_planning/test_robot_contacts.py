"""`Robot.contacts` answers for the state it was asked about, and never from a stale manager.

Three independent checks: a raw-bindings-only differential, a closed-form geometric oracle, and
known-bad query implementations that the differential harness must reject. The differential and
the oracle run on every discrete contact manager the support scene offers.
"""

from __future__ import annotations

import threading
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, cast

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import (
    ContactRequest,
    ContactResult,
    ContactResultMap,
    ContactResultVector,
    ContactTestType,
)
from tesseract_robotics.common import GeneralResourceLocator, JointId, LinkId
from tesseract_robotics.environment import (
    ChangeLinkCollisionEnabledCommand,
    Environment,
)
from tesseract_robotics.planning import (
    Contact,
    Pose,
    Robot,
    create_fixed_joint,
    create_obstacle,
    sphere,
)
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

from ..contact_manager_backends import (
    BULLET_DISCRETE_BVH,
    BULLET_DISCRETE_SIMPLE,
    DISCRETE_MANAGERS,
    FCL_DISCRETE_BVH,
)

LOCATOR = GeneralResourceLocator(paths=[get_tesseract_resource_path()])

GROUP = "manipulator"
Q_HIT = np.zeros(6)
Q_FREE = np.array([np.pi / 2, 0.0, 0.0, 0.0, 0.0, 0.0])
# A pose far outside the arm's reach, so obstacles placed there add a link but no contact, in m.
FAR_XYZ = (3.0, 3.0, 3.0)
OBSTACLE_RADIUS = 0.1
# Moves an obstacle off link_6's origin, in m. On it, several directions out of the link are equally
# deep and Coal reports one or another of them for the same state.
OFF_AXIS = np.array([0.02, 0.013, 0.007])
# Wide enough to report pairs the arm clears at Q_FREE, in m.
WIDE_MARGIN = 2.0
N_THREADS = 4
N_THREAD_QUERIES = 200
N_REUSE_QUERIES = 1000
N_HISTORY_STATES = 100
HISTORY_SEED = 1
# Wide enough to report pairs that aren't touching, which GJK answers with an iterative distance, in m.
HISTORY_MARGIN = 0.5

# These answer one state the same to the last bit, whatever was asked before. FCL does since its pin
# checks a pair in the order of its links: its broad phase swaps pairs, which moved a distance by up
# to 2.4e-5 m. Coal's answers still differ in the last digits.
BIT_EXACT_MANAGERS = (BULLET_DISCRETE_BVH, BULLET_DISCRETE_SIMPLE, FCL_DISCRETE_BVH)

# Bullet stores geometry in single precision (observed: a 0.1 m sphere reports -0.0999999976).
# float32 eps is 1.2e-7; at the 1 m scale of these scenes, ten eps bounds the rounding, in m.
BULLET_DISTANCE_TOL = 1.2e-6
# Bound on Coal's history-dependent digits (below 1e-14 over 10 random walks) and on both
# backends against two spheres' closed form, in m. FCL finds the depth of overlapping spheres to
# about 1e-6 m; its distance between separated shapes is bounded in
# tests/tesseract_collision/test_distance_accuracy.py.
FCL_DISTANCE_TOL = 1e-5
# Witness points are less well conditioned than the distance: near-parallel faces have no unique
# nearest point. Worst seen on the same walk: 1.8e-3 m and 4.4e-3 on a normal's components, at
# 0.5 m margin. Wider margins move them further. Bound on either, in m or unitless.
FCL_WITNESS_TOL = 5e-2

SPHERES_URDF = """
<robot name="spheres" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="true">
  <link name="world"/>
  <link name="fixed_ball">
    <collision><geometry><sphere radius="{fixed_radius}"/></geometry></collision>
  </link>
  <link name="moving_ball">
    <collision><geometry><sphere radius="{moving_radius}"/></geometry></collision>
  </link>
  <joint name="fixed_mount" type="fixed">
    <parent link="world"/><child link="fixed_ball"/><origin xyz="{gap} 0 0"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="world"/><child link="moving_ball"/><axis xyz="1 0 0"/>
    <limit lower="-5" upper="5" effort="1" velocity="1"/>
  </joint>
</robot>
"""
SPHERES_SRDF = """
<robot name="spheres">
  <contact_managers_plugin_config
      filename="package://tesseract/support/urdf/contact_manager_plugins.yaml"/>
</robot>
"""
SRDF_WITHOUT_PLUGINS = '<robot name="spheres"/>'
FIXED_RADIUS = 0.2
MOVING_RADIUS = 0.3
SPHERE_GAP = 1.0
# FCL never returns from coincident spheres under a positive margin: its signed-distance solver
# spins in ccdGJKSignedDist, on the raw bindings too. At zero margin it answers, in m.
COINCIDENT_MARGIN = 0.0

# Two shapes on each of two links, at different distances, so ordering by distance would differ from
# ordering by shape. The link names decide which of the two links is `link_a`.
MULTI_SHAPE_URDF = """
<robot name="multi" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="true">
  <link name="world"/>
  <link name="{fixed}">
    <collision>
      <origin xyz="0 {fixed_y0} 0"/><geometry><sphere radius="{radius}"/></geometry>
    </collision>
    <collision>
      <origin xyz="0 {fixed_y1} 0"/><geometry><sphere radius="{radius}"/></geometry>
    </collision>
  </link>
  <link name="{moving}">
    <collision>
      <origin xyz="0 0 {moving_z0}"/><geometry><sphere radius="{radius}"/></geometry>
    </collision>
    <collision>
      <origin xyz="0 0 {moving_z1}"/><geometry><sphere radius="{radius}"/></geometry>
    </collision>
  </link>
  <joint name="mount" type="fixed"><parent link="world"/><child link="{fixed}"/></joint>
  <joint name="slide" type="prismatic">
    <parent link="world"/><child link="{moving}"/><axis xyz="1 0 0"/>
    <limit lower="-5" upper="5" effort="1" velocity="1"/>
  </joint>
</robot>
"""
MULTI_RADIUS = 0.2
MULTI_FIXED_Y = (0.1, 0.0)
MULTI_MOVING_Z = (0.05, 0.0)
# Keeps the closest two centers apart, away from the case FCL can't answer, in m.
MULTI_SLIDE = 0.02

# Spheres on a floating joint and on a mimic pair, all clear of each other.
JOINT_KINDS_URDF = """
<robot name="kinds" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="true">
  <link name="world"/>
  <link name="still"><collision><geometry><sphere radius="{radius}"/></geometry></collision></link>
  <link name="floater"><collision><geometry><sphere radius="{radius}"/></geometry></collision></link>
  <link name="leader"><collision><geometry><sphere radius="{radius}"/></geometry></collision></link>
  <link name="follower"><collision><geometry><sphere radius="{radius}"/></geometry></collision></link>
  <joint name="still_mount" type="fixed"><parent link="world"/><child link="still"/></joint>
  <joint name="floating" type="floating">
    <parent link="world"/><child link="floater"/><origin xyz="5 5 5"/>
  </joint>
  <joint name="lead" type="prismatic">
    <parent link="world"/><child link="leader"/><origin xyz="0 {lead_y} 0"/><axis xyz="1 0 0"/>
    <limit lower="-9" upper="9" effort="1" velocity="1"/>
  </joint>
  <joint name="follow" type="prismatic">
    <parent link="world"/><child link="follower"/><origin xyz="0 {follow_y} 0"/><axis xyz="1 0 0"/>
    <limit lower="-9" upper="9" effort="1" velocity="1"/>
    <mimic joint="lead" multiplier="1"/>
  </joint>
</robot>
"""
KINDS_RADIUS = 0.2
KINDS_LEAD_Y = -3.0
KINDS_FOLLOW_Y = -6.0
# Wide enough to report every pair of `JOINT_KINDS_URDF`, in m.
KINDS_MARGIN = 20.0

GRIPPER_URDF = """
<robot name="spheres" xmlns:tesseract="http://ros.org/wiki/tesseract" tesseract:make_convex="true">
  <link name="base_link"/>
  <link name="left_pad"><collision><geometry><sphere radius="0.01"/></geometry></collision></link>
  <link name="right_pad"><collision><geometry><sphere radius="0.01"/></geometry></collision></link>
  <joint name="drive" type="prismatic">
    <parent link="base_link"/><child link="left_pad"/><origin xyz="-0.05 0 0"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="0.04" effort="1" velocity="1"/>
  </joint>
  <joint name="follow" type="prismatic">
    <parent link="base_link"/><child link="right_pad"/><origin xyz="0.05 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-0.04" upper="0" effort="1" velocity="1"/>
    <mimic joint="drive" multiplier="-1" offset="0"/>
  </joint>
</robot>
"""

Normalized = list[tuple[Any, ...]]


class AnswerMismatch(AssertionError):
    """A query's answer differs from the raw-bindings answer for the same state."""


def canonical_row(result: ContactResult) -> tuple[Any, ...]:
    """The canonical form, written out from the raw fields and independent of the code under test."""
    link_a, link_b = result.link_ids[0].name(), result.link_ids[1].name()
    point_a = tuple(np.asarray(result.nearest_points[0]).tolist())
    point_b = tuple(np.asarray(result.nearest_points[1]).tolist())
    shape_a = (result.shape_id[0], result.subshape_id[0])
    shape_b = (result.shape_id[1], result.subshape_id[1])
    normal = tuple(np.asarray(result.normal).tolist())
    if link_a > link_b:
        link_a, link_b = link_b, link_a
        point_a, point_b = point_b, point_a
        shape_a, shape_b = shape_b, shape_a
        normal = tuple(-component for component in normal)
    return link_a, link_b, shape_a, shape_b, float(result.distance), point_a, point_b, normal


def normalize_raw(vector: ContactResultVector) -> Normalized:
    rows = sorted(canonical_row(vector[i]) for i in range(len(vector)))
    return [(a, b, distance, pa, pb, n) for a, b, _, _, distance, pa, pb, n in rows]


def normalize_high(contacts: tuple[Contact, ...]) -> Normalized:
    """Rows in the order returned, so a wrong order counts as a wrong answer."""
    return [
        (
            c.link_a,
            c.link_b,
            float(c.distance),
            tuple(np.asarray(c.point_a).tolist()),
            tuple(np.asarray(c.point_b).tolist()),
            tuple(np.asarray(c.normal).tolist()),
        )
        for c in contacts
    ]


def rows_match(got: Normalized, want: Normalized, plugin: str) -> bool:
    """Equal for a bit-exact manager. Coal gives the same pairs in the same order, within tolerance."""
    if plugin in BIT_EXACT_MANAGERS:
        return got == want
    if [row[:2] for row in got] != [row[:2] for row in want]:
        return False
    for g, w in zip(got, want, strict=True):
        if abs(g[2] - w[2]) > FCL_DISTANCE_TOL:
            return False
        for field in (3, 4, 5):
            if np.max(np.abs(np.subtract(g[field], w[field]))) > FCL_WITNESS_TOL:
                return False
    return True


def run_query(manager: Any) -> Normalized:
    result_map = ContactResultMap()
    manager.contactTest(result_map, ContactRequest(ContactTestType.ALL))
    vector = ContactResultVector()
    result_map.flattenMoveResults(vector)
    return normalize_raw(vector)


def raw_answer(env: Environment, state: Any = None) -> Normalized:
    """The reference: a manager fetched fresh from the environment, bindings only."""
    manager = env.getDiscreteContactManager()
    manager.setActiveCollisionObjects(env.getActiveLinkIds())
    manager.setCollisionObjectsTransform((state or env.getState()).link_transforms)
    return run_query(manager)


@dataclass
class HighLevel:
    """The implementation under test."""

    robot: Robot

    def __call__(self) -> Normalized:
        return normalize_high(self.robot.contacts())


@dataclass
class HeldManager:
    """Known bad: holds one manager and syncs poses, as the raw examples teach."""

    robot: Robot
    manager: Any = None

    def __call__(self) -> Normalized:
        env = self.robot.env
        if self.manager is None:
            self.manager = env.getDiscreteContactManager()
            self.manager.setActiveCollisionObjects(env.getActiveLinkIds())
        self.manager.setCollisionObjectsTransform(env.getState().link_transforms)
        return run_query(self.manager)


@dataclass
class UnsyncedManager(HeldManager):
    """Known bad: holds one manager and never syncs poses."""

    def __call__(self) -> Normalized:
        env = self.robot.env
        if self.manager is None:
            self.manager = env.getDiscreteContactManager()
            self.manager.setActiveCollisionObjects(env.getActiveLinkIds())
            self.manager.setCollisionObjectsTransform(env.getState().link_transforms)
        return run_query(self.manager)


@dataclass
class RevisionKeyed(HeldManager):
    """Known bad: rebuilds on `getRevision()`, which `reset()` winds back."""

    revision: int | None = None

    def __call__(self) -> Normalized:
        env = self.robot.env
        if env.getRevision() != self.revision:
            self.revision = env.getRevision()
            self.manager = env.getDiscreteContactManager()
            self.manager.setActiveCollisionObjects(env.getActiveLinkIds())
        self.manager.setCollisionObjectsTransform(env.getState().link_transforms)
        return run_query(self.manager)


@dataclass
class HistoryKeyed(HeldManager):
    """Known bad: rebuilds on command identity, which `reset()` keeps while the scene changes."""

    history: Any = None

    def __call__(self) -> Normalized:
        env = self.robot.env
        history = env.getCommandHistory()
        same = self.history is not None and len(history) == len(self.history)
        if not (same and all(new is held for new, held in zip(history, self.history))):
            self.history = history
            self.manager = env.getDiscreteContactManager()
            self.manager.setActiveCollisionObjects(env.getActiveLinkIds())
        self.manager.setCollisionObjectsTransform(env.getState().link_transforms)
        return run_query(self.manager)


@dataclass
class DropsContact(HighLevel):
    """Known bad: a correct query that loses one result."""

    def __call__(self) -> Normalized:
        return super().__call__()[1:]


@dataclass
class ManagerLinkOrder(HighLevel):
    """Known bad: reports each pair in the manager's own order, as the raw results give it."""

    def __call__(self) -> Normalized:
        env = self.robot.env
        manager = env.getDiscreteContactManager()
        manager.setActiveCollisionObjects(env.getActiveLinkIds())
        manager.setCollisionObjectsTransform(env.getState().link_transforms)
        result_map = ContactResultMap()
        manager.contactTest(result_map, ContactRequest(ContactTestType.ALL))
        vector = ContactResultVector()
        result_map.flattenMoveResults(vector)
        rows = (vector[i] for i in range(len(vector)))
        return [
            (
                row.link_ids[0].name(),
                row.link_ids[1].name(),
                float(row.distance),
                tuple(np.asarray(row.nearest_points[0]).tolist()),
                tuple(np.asarray(row.nearest_points[1]).tolist()),
                tuple(np.asarray(row.normal).tolist()),
            )
            for row in rows
        ]


def set_joints(robot: Robot, q: np.ndarray) -> None:
    robot.set_joints(q.tolist(), joint_names=robot.get_joint_names(GROUP))


def near_link_6_xyz(robot: Robot) -> tuple[float, float, float]:
    """A point beside link_6's origin, at the current state (m)."""
    origin = np.asarray(robot.env.getState().link_transforms[LinkId("link_6")].translation).ravel()
    x, y, z = origin + OFF_AXIS
    return float(x), float(y), float(z)


def build_robot() -> Robot:
    robot = Robot.from_tesseract_support("abb_irb2400", LOCATOR)
    set_joints(robot, Q_HIT)
    create_obstacle(
        robot,
        name="obstacle",
        geometry=sphere(OBSTACLE_RADIUS),
        transform=Pose.from_xyz(*near_link_6_xyz(robot)),
    )
    return robot


def active_plugin(env: Environment) -> str:
    return env.getContactManagersPluginInfo().discrete_plugin_infos.default_plugin


def check(name: str, query: Callable[[], Normalized], robot: Robot) -> None:
    got, want = query(), raw_answer(robot.env)
    if not rows_match(got, want, active_plugin(robot.env)):
        raise AnswerMismatch(f"{name}: got {got}, want {want}")


def add_at_tip(robot: Robot, name: str) -> None:
    create_obstacle(
        robot,
        name=name,
        geometry=sphere(OBSTACLE_RADIUS),
        transform=Pose.from_xyz(*near_link_6_xyz(robot)),
    )


def stale_scenarios(query: Callable[[], Normalized], robot: Robot) -> None:
    """Query after every kind of mutation; every answer must equal the raw reference."""
    check("initial, in collision", query, robot)
    set_joints(robot, Q_FREE)
    check("moved clear", query, robot)
    set_joints(robot, Q_HIT)
    check("moved back into collision", query, robot)

    set_joints(robot, Q_FREE)
    check("clear before adding", query, robot)
    add_at_tip(robot, "added")
    check("obstacle added at the tip", query, robot)
    robot.remove_link("added")
    check("obstacle removed", query, robot)

    set_joints(robot, Q_HIT)
    check("back at the obstacle", query, robot)
    robot.move_link(
        create_fixed_joint("moved_away", "base_link", "obstacle", Pose.from_xyz(*FAR_XYZ))
    )
    check("obstacle moved away", query, robot)
    robot.move_link(
        create_fixed_joint(
            "moved_back", "base_link", "obstacle", Pose.from_xyz(*near_link_6_xyz(robot))
        )
    )
    check("obstacle moved back", query, robot)
    robot.add_allowed_collision("link_6", "obstacle", "test")
    check("allowed collision changed", query, robot)

    robot.set_collision_margin(WIDE_MARGIN)
    check("margin widened", query, robot)


def reset_scenario(query: Callable[[], Normalized], robot: Robot) -> None:
    """`reset()` then edits landing on a revision already seen, with a different scene."""
    set_joints(robot, Q_HIT)
    add_at_tip(robot, "before_reset")
    check("before reset", query, robot)
    seen = robot.env.getRevision()

    assert robot.env.reset()
    set_joints(robot, Q_HIT)
    while robot.env.getRevision() < seen - 1:
        create_obstacle(
            robot,
            name=f"pad_{robot.env.getRevision()}",
            geometry=sphere(OBSTACLE_RADIUS),
            transform=Pose.from_xyz(*FAR_XYZ),
        )
    add_at_tip(robot, "after_reset")
    assert robot.env.getRevision() == seen
    check("same revision, different scene", query, robot)


def active_manager_scenario(query: Callable[[], Normalized], robot: Robot) -> None:
    """Selecting another manager is not a command, so it leaves no trace in the history."""
    check("default manager", query, robot)
    infos = robot.env.getContactManagersPluginInfo().discrete_plugin_infos
    current = infos.default_plugin
    other = next(name for name in infos.plugins if name != current)
    assert robot.env.setActiveDiscreteContactManager(other)
    check("manager switched", query, robot)


def edited_graph_reset_scenario(query: Callable[[], Normalized], robot: Robot) -> None:
    """Editing a scene graph directly, then `reset()`: same history, same revision, new scene."""
    assert robot.env.reset()
    set_joints(robot, Q_HIT)
    revision = robot.env.getRevision()
    check("before the direct edit", query, robot)
    robot.env.getSceneGraph().clearAllowedCollisions()
    check("allowed collisions cleared directly", query, robot)
    assert robot.env.reset()
    set_joints(robot, Q_HIT)
    assert robot.env.getRevision() == revision
    check("after reset, same history", query, robot)


def random_states(robot: Robot) -> np.ndarray:
    names = robot.get_joint_names(GROUP)
    limits = [robot.env.getJointLimits(name) for name in names]
    return np.random.default_rng(HISTORY_SEED).uniform(
        [limit.lower for limit in limits],
        [limit.upper for limit in limits],
        size=(N_HISTORY_STATES, len(names)),
    )


def random_walk_scenario(query: Callable[[], Normalized], robot: Robot) -> None:
    """Many states at a wide margin, where a manager's own link order varies the most."""
    robot.set_collision_margin(HISTORY_MARGIN)
    for q in random_states(robot):
        set_joints(robot, q)
        check("random state", query, robot)


@pytest.fixture(params=DISCRETE_MANAGERS)
def robot(request: pytest.FixtureRequest) -> Robot:
    robot = build_robot()
    assert robot.env.setActiveDiscreteContactManager(request.param)
    return robot


@pytest.fixture
def bvh_robot() -> Robot:
    return build_robot()


def spheres_environment(srdf: str = SPHERES_SRDF) -> tuple[Environment, GeneralResourceLocator]:
    urdf = SPHERES_URDF.format(
        fixed_radius=FIXED_RADIUS, moving_radius=MOVING_RADIUS, gap=SPHERE_GAP
    )
    env = Environment()
    locator = LOCATOR
    assert env.init(urdf, srdf, locator)
    return env, locator


@pytest.fixture(params=DISCRETE_MANAGERS)
def spheres(request: pytest.FixtureRequest) -> Robot:
    env, locator = spheres_environment()
    assert env.setActiveDiscreteContactManager(request.param)
    robot = Robot(env, locator)
    robot.set_collision_margin(WIDE_MARGIN)
    return robot


class TestDifferential:
    def test_no_stale_answers(self, robot: Robot) -> None:
        stale_scenarios(HighLevel(robot), robot)

    def test_no_stale_answers_across_reset(self, robot: Robot) -> None:
        reset_scenario(HighLevel(robot), robot)

    def test_no_stale_answers_across_manager_switch(self, robot: Robot) -> None:
        active_manager_scenario(HighLevel(robot), robot)

    def test_no_stale_answers_on_a_random_walk(self, robot: Robot) -> None:
        random_walk_scenario(HighLevel(robot), robot)

    def test_no_stale_answers_when_reset_drops_a_direct_graph_edit(self, robot: Robot) -> None:
        edited_graph_reset_scenario(HighLevel(robot), robot)

    def test_reset_rereads_a_graph_edited_inside_its_command(self, bvh_robot: Robot) -> None:
        robot = bvh_robot
        query = HighLevel(robot)
        assert robot.env.reset()
        set_joints(robot, Q_HIT)
        history = robot.env.getCommandHistory()
        check("before", query, robot)
        scene_graph_command: Any = history[0]
        scene_graph_command.getSceneGraph().clearAllowedCollisions()
        assert robot.env.reset()
        set_joints(robot, Q_HIT)
        assert all(new is held for new, held in zip(robot.env.getCommandHistory(), history))
        check("same commands, edited graph", query, robot)
        assert query()

    def test_raw_env_edit_is_seen(self, robot: Robot) -> None:
        query = HighLevel(robot)
        check("before", query, robot)
        robot.env.setState(robot.get_joint_names(GROUP), Q_FREE)
        check("state set directly on env", query, robot)

    def test_swapped_environment_is_seen(self, robot: Robot) -> None:
        query = HighLevel(robot)
        check("original", query, robot)
        robot.env = robot.env.clone()
        check("clone", query, robot)
        add_at_tip(robot, "on_the_clone")
        check("edit on the clone", query, robot)

    def test_clear_then_init_recovers(self, robot: Robot) -> None:
        query = HighLevel(robot)
        check("before", query, robot)
        history = robot.env.getCommandHistory()
        robot.env.clear()
        assert robot.env.init(history)
        set_joints(robot, Q_HIT)
        check("re-initialized", query, robot)

    def test_explicit_joints_match_raw_at_that_state(self, robot: Robot) -> None:
        names = robot.get_joint_names(GROUP)
        set_joints(robot, Q_FREE)
        got = normalize_high(robot.contacts(Q_HIT, joint_names=names))
        want = raw_answer(robot.env, robot.env.getState(names, Q_HIT))
        assert rows_match(got, want, active_plugin(robot.env))
        assert got

    def test_explicit_joints_do_not_move_the_environment(self, robot: Robot) -> None:
        names = robot.get_joint_names(GROUP)
        set_joints(robot, Q_FREE)
        robot.contacts(Q_HIT, joint_names=names)
        assert np.array_equal(robot.get_state(names).joint_positions, Q_FREE)
        assert normalize_high(robot.contacts()) == raw_answer(robot.env) == []

    def test_dict_joints_match_sequence_joints(self, robot: Robot) -> None:
        names = robot.get_joint_names(GROUP)
        by_name = normalize_high(robot.contacts(dict(zip(names, Q_HIT))))
        by_order = normalize_high(robot.contacts(Q_HIT, joint_names=names))
        assert rows_match(by_name, by_order, active_plugin(robot.env))

    def test_out_of_limit_value_is_legal_and_matches_raw(self, robot: Robot) -> None:
        names = robot.get_joint_names(GROUP)
        q = Q_HIT.copy()
        q[0] = robot.env.getJointLimits(names[0]).upper + 1.0
        got = normalize_high(robot.contacts(q, joint_names=names))
        want = raw_answer(robot.env, robot.env.getState(names, q))
        assert rows_match(got, want, active_plugin(robot.env))


class TestHarnessRejectsKnownBadQueries:
    """A harness that passes everything proves nothing."""

    def test_held_manager_misses_an_added_obstacle(self, robot: Robot) -> None:
        with pytest.raises(AnswerMismatch, match="obstacle added"):
            stale_scenarios(HeldManager(robot), robot)

    def test_unsynced_manager_misses_a_pose_change(self, robot: Robot) -> None:
        with pytest.raises(AnswerMismatch, match="moved clear"):
            stale_scenarios(UnsyncedManager(robot), robot)

    def test_revision_key_is_fooled_by_reset(self, robot: Robot) -> None:
        with pytest.raises(AnswerMismatch, match="same revision, different scene"):
            reset_scenario(RevisionKeyed(robot), robot)

    def test_history_key_is_fooled_by_a_reset_that_drops_a_graph_edit(self, robot: Robot) -> None:
        with pytest.raises(AnswerMismatch, match="after reset, same history"):
            edited_graph_reset_scenario(HistoryKeyed(robot), robot)

    def test_revision_key_is_fooled_by_a_reset_that_drops_a_graph_edit(self, robot: Robot) -> None:
        with pytest.raises(AnswerMismatch, match="after reset, same history"):
            edited_graph_reset_scenario(RevisionKeyed(robot), robot)

    def test_dropped_contact_is_caught(self, robot: Robot) -> None:
        with pytest.raises(AnswerMismatch, match="initial"):
            stale_scenarios(DropsContact(robot), robot)

    def test_manager_link_order_is_caught(self, robot: Robot) -> None:
        with pytest.raises(AnswerMismatch, match="random state"):
            random_walk_scenario(ManagerLinkOrder(robot), robot)


class TestClosedForm:
    """Signed distance between two spheres, known without any tesseract code."""

    @pytest.mark.parametrize("x", [-1.0, 0.0, 0.3, 0.5, 0.7, 1.5])
    def test_signed_distance(self, spheres: Robot, x: float) -> None:
        contacts = spheres.contacts({"slide": x})
        assert len(contacts) == 1
        expected = abs(SPHERE_GAP - x) - FIXED_RADIUS - MOVING_RADIUS
        assert abs(contacts[0].distance - expected) <= BULLET_DISTANCE_TOL

    def test_points_are_in_world_on_each_surface(self, spheres: Robot) -> None:
        x = 0.1
        contact = spheres.contacts({"slide": x})[0]
        centers = {"moving_ball": np.array([x, 0, 0]), "fixed_ball": np.array([SPHERE_GAP, 0, 0])}
        radii = {"moving_ball": MOVING_RADIUS, "fixed_ball": FIXED_RADIUS}
        for link, point in ((contact.link_a, contact.point_a), (contact.link_b, contact.point_b)):
            assert abs(np.linalg.norm(point - centers[link]) - radii[link]) <= BULLET_DISTANCE_TOL

    @pytest.mark.parametrize("x", [-1.0, 0.3, 0.7, 1.7])
    def test_links_are_sorted_and_the_normal_points_from_a_to_b(
        self, spheres: Robot, x: float
    ) -> None:
        contact = spheres.contacts({"slide": x})[0]
        assert (contact.link_a, contact.link_b) == ("fixed_ball", "moving_ball")
        from_a_to_b = np.array([np.sign(x - SPHERE_GAP), 0.0, 0.0])
        bullet = active_plugin(spheres.env) in (BULLET_DISCRETE_BVH, BULLET_DISCRETE_SIMPLE)
        tol = BULLET_DISTANCE_TOL if bullet else FCL_WITNESS_TOL
        assert np.max(np.abs(contact.normal - from_a_to_b)) <= tol
        assert np.linalg.norm(contact.normal) == pytest.approx(1.0, abs=BULLET_DISTANCE_TOL)

    @pytest.mark.parametrize(
        ("x", "margin"),
        [
            pytest.param(SPHERE_GAP, COINCIDENT_MARGIN, id="coincident"),
            pytest.param(SPHERE_GAP + FIXED_RADIUS + MOVING_RADIUS, WIDE_MARGIN, id="touching"),
        ],
    )
    def test_without_a_direction_the_normal_is_zero_or_an_arbitrary_unit_vector(
        self, spheres: Robot, x: float, margin: float
    ) -> None:
        spheres.set_collision_margin(margin)
        contact = spheres.contacts({"slide": x})[0]
        expected = abs(SPHERE_GAP - x) - FIXED_RADIUS - MOVING_RADIUS
        assert abs(contact.distance - expected) <= BULLET_DISTANCE_TOL
        length = np.linalg.norm(contact.normal)
        assert length == 0.0 or length == pytest.approx(1.0, abs=BULLET_DISTANCE_TOL)

    @pytest.mark.parametrize(
        ("fixed", "moving"), [("aaa_fixed", "zzz_moving"), ("zzz_fixed", "aaa_moving")]
    )
    def test_every_shape_pair_is_reported_in_shape_order(self, fixed: str, moving: str) -> None:
        urdf = MULTI_SHAPE_URDF.format(
            fixed=fixed,
            moving=moving,
            radius=MULTI_RADIUS,
            fixed_y0=MULTI_FIXED_Y[0],
            fixed_y1=MULTI_FIXED_Y[1],
            moving_z0=MULTI_MOVING_Z[0],
            moving_z1=MULTI_MOVING_Z[1],
        )
        env = Environment()
        locator = LOCATOR
        assert env.init(urdf, SPHERES_SRDF, locator)
        robot = Robot(env, locator)

        def distance(y: float, z: float) -> float:
            return float(np.linalg.norm([MULTI_SLIDE, y, z])) - 2 * MULTI_RADIUS

        by_fixed = [[distance(y, z) for z in MULTI_MOVING_Z] for y in MULTI_FIXED_Y]
        rows = by_fixed if fixed < moving else list(map(list, zip(*by_fixed, strict=True)))
        expected = [value for row in rows for value in row]
        for plugin in DISCRETE_MANAGERS:
            assert env.setActiveDiscreteContactManager(plugin)
            contacts = robot.contacts({"slide": MULTI_SLIDE})
            assert [(c.link_a, c.link_b) for c in contacts] == [tuple(sorted((fixed, moving)))] * 4
            got = [float(c.distance) for c in contacts]
            assert np.max(np.abs(np.subtract(got, expected))) <= FCL_DISTANCE_TOL, plugin

    def test_a_pair_of_fixed_links_is_not_reported(self, robot: Robot) -> None:
        first, second = "fixed_first", "fixed_second"
        x, y, z = FAR_XYZ
        for name, offset in ((first, 0.0), (second, OBSTACLE_RADIUS)):
            create_obstacle(
                robot,
                name=name,
                geometry=sphere(OBSTACLE_RADIUS),
                transform=Pose.from_xyz(x, y, z + offset),
            )
        assert not any({c.link_a, c.link_b} == {first, second} for c in robot.contacts())


class TestDisabledLink:
    """The truth is `Environment.getLinkCollisionEnabled`, and two spheres in reach of each other."""

    @staticmethod
    def disable(robot: Robot) -> None:
        assert robot.env.applyCommand(ChangeLinkCollisionEnabledCommand("moving_ball", False))
        assert not robot.env.getLinkCollisionEnabled("moving_ball")

    def test_disabled_link_reports_nothing(self, spheres: Robot) -> None:
        assert len(spheres.contacts({"slide": 0.8})) == 1
        self.disable(spheres)
        assert spheres.contacts({"slide": 0.8}) == ()

    def test_reenabled_link_reports_again(self, spheres: Robot) -> None:
        self.disable(spheres)
        assert spheres.contacts({"slide": 0.8}) == ()
        assert spheres.env.applyCommand(ChangeLinkCollisionEnabledCommand("moving_ball", True))
        assert len(spheres.contacts({"slide": 0.8})) == 1

    def test_switching_away_and_back_keeps_the_answer(self, spheres: Robot) -> None:
        """The active manager and the scene are the same again, so nothing needs rebuilding."""
        self.disable(spheres)
        assert spheres.contacts({"slide": 0.8}) == ()
        original = active_plugin(spheres.env)
        other = next(name for name in DISCRETE_MANAGERS if name != original)
        assert spheres.env.setActiveDiscreteContactManager(other)
        assert spheres.env.setActiveDiscreteContactManager(original)
        assert spheres.contacts({"slide": 0.8}) == ()

    def test_clearing_the_environments_cached_manager_keeps_the_answer(
        self, spheres: Robot
    ) -> None:
        self.disable(spheres)
        assert spheres.contacts({"slide": 0.8}) == ()
        spheres.env.clearCachedDiscreteContactManager()
        assert spheres.contacts({"slide": 0.8}) == ()

    def test_disabling_again_after_a_switch_takes_effect(self, spheres: Robot) -> None:
        self.disable(spheres)
        other = next(name for name in DISCRETE_MANAGERS if name != active_plugin(spheres.env))
        assert spheres.env.setActiveDiscreteContactManager(other)
        self.disable(spheres)
        assert spheres.contacts({"slide": 0.8}) == ()

    # A manager the environment builds from scratch must reapply the flag too: tesseract's
    # rebuild helpers didn't (fixed by the patch the tesseract-robotics feedstock carries).

    def test_raw_manager_honours_it_after_cache_clear(self, spheres: Robot) -> None:
        self.disable(spheres)
        spheres.env.clearCachedDiscreteContactManager()
        env = spheres.env
        assert raw_answer(env, env.getState(["slide"], np.array([0.8]))) == []

    def test_contacts_honours_it_after_a_real_switch(self, spheres: Robot) -> None:
        self.disable(spheres)
        assert spheres.contacts({"slide": 0.8}) == ()
        other = next(name for name in DISCRETE_MANAGERS if name != active_plugin(spheres.env))
        assert spheres.env.setActiveDiscreteContactManager(other)
        assert spheres.contacts({"slide": 0.8}) == ()

    def test_contacts_honours_it_after_cache_clear_and_edit(self, spheres: Robot) -> None:
        self.disable(spheres)
        assert spheres.contacts({"slide": 0.8}) == ()
        spheres.env.clearCachedDiscreteContactManager()
        spheres.set_collision_margin(WIDE_MARGIN + 1.0)
        assert spheres.contacts({"slide": 0.8}) == ()


class TestAnswerDoesNotDependOnHistory:
    def test_same_state_same_answer_after_a_different_walk(self, robot: Robot) -> None:
        robot.set_collision_margin(HISTORY_MARGIN)
        names = robot.get_joint_names(GROUP)
        states = random_states(robot)
        forward = [robot.contacts(q, joint_names=names) for q in states]
        backward = [robot.contacts(q, joint_names=names) for q in states[::-1]][::-1]
        assert any(forward)
        plugin = active_plugin(robot.env)
        for one, other in zip(forward, backward, strict=True):
            assert rows_match(normalize_high(one), normalize_high(other), plugin)
            assert plugin not in BIT_EXACT_MANAGERS or one == other

    def test_same_state_same_answer_from_a_new_robot(self, robot: Robot) -> None:
        robot.set_collision_margin(HISTORY_MARGIN)
        names = robot.get_joint_names(GROUP)
        plugin = active_plugin(robot.env)
        states = random_states(robot)
        held = [robot.contacts(q, joint_names=names) for q in states]
        for q, answer in zip(states, held, strict=True):
            new = Robot(robot.env, robot.locator).contacts(q, joint_names=names)
            assert rows_match(normalize_high(new), normalize_high(answer), plugin)
            assert plugin not in BIT_EXACT_MANAGERS or new == answer

    def test_every_manager_reports_the_same_pairs(self, bvh_robot: Robot) -> None:
        robot = bvh_robot
        robot.set_collision_margin(HISTORY_MARGIN)
        names = robot.get_joint_names(GROUP)
        states = random_states(robot)
        answers = {}
        for plugin in DISCRETE_MANAGERS:
            assert robot.env.setActiveDiscreteContactManager(plugin)
            answers[plugin] = [
                [(c.link_a, c.link_b) for c in robot.contacts(q, joint_names=names)] for q in states
            ]
        assert any(answers[BULLET_DISCRETE_BVH])
        for plugin in DISCRETE_MANAGERS:
            assert answers[plugin] == answers[BULLET_DISCRETE_BVH], plugin


def untyped_contacts(robot: Robot) -> Any:
    """`Robot.contacts`, for tests that pass arguments its signature rules out on purpose."""
    return robot.contacts


class TestInvalidJointValues:
    @pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
    def test_non_finite_sequence_value_raises(self, bvh_robot: Robot, bad: float) -> None:
        q = Q_HIT.copy()
        q[0] = bad
        names = bvh_robot.get_joint_names(GROUP)
        with pytest.raises(NonFiniteJointValueError, match=names[0]):
            bvh_robot.contacts(q, joint_names=names)

    @pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
    def test_non_finite_mapping_value_raises(self, bvh_robot: Robot, bad: float) -> None:
        name = bvh_robot.get_joint_names(GROUP)[2]
        with pytest.raises(NonFiniteJointValueError, match=name):
            bvh_robot.contacts({name: bad})

    def test_non_finite_current_state_raises(self, bvh_robot: Robot) -> None:
        names = bvh_robot.get_joint_names(GROUP)
        bvh_robot.env.setState(names, np.full(len(names), float("nan")))
        with pytest.raises(NonFiniteJointValueError):
            bvh_robot.contacts()

    def test_non_finite_joint_left_out_of_a_partial_query_raises(self, bvh_robot: Robot) -> None:
        names = bvh_robot.get_joint_names(GROUP)
        q = Q_HIT.copy()
        q[3] = float("nan")
        bvh_robot.env.setState(names, q)
        with pytest.raises(NonFiniteJointValueError, match=names[3]):
            bvh_robot.contacts({names[0]: 0.0})

    def test_non_finite_floating_pose_raises(self) -> None:
        env = joint_kinds_environment()
        robot = Robot(env)
        pose = Pose.from_xyz(float("nan"), 0.0, 0.0)  # Isometry3d(matrix) refuses one itself
        env.setState({JointId("floating"): pose})
        with pytest.raises(NonFiniteJointValueError, match="floating"):
            robot.contacts()

    @pytest.mark.parametrize(
        "values",
        [
            pytest.param([None] * 6, id="none"),
            pytest.param(["a"] * 6, id="string"),
            pytest.param(["1.0"] * 6, id="numeric-string"),
            pytest.param(np.zeros(6, dtype=complex), id="complex"),
            pytest.param([True] * 6, id="bool"),
            pytest.param({0.0, 1.0}, id="set"),
            pytest.param([[0.0], [0.0, 0.0]], id="ragged"),
        ],
    )
    def test_non_real_sequence_raises(self, bvh_robot: Robot, values: Any) -> None:
        with pytest.raises(JointValueTypeError):
            untyped_contacts(bvh_robot)(values, joint_names=bvh_robot.get_joint_names(GROUP))

    def test_generator_raises(self, bvh_robot: Robot) -> None:
        with pytest.raises(JointValueTypeError):
            untyped_contacts(bvh_robot)(
                (x for x in Q_HIT),
                joint_names=bvh_robot.get_joint_names(GROUP),
            )

    @pytest.mark.parametrize("value", ["1.0", "a", None, 1j, True])
    def test_non_real_mapping_value_raises(self, bvh_robot: Robot, value: Any) -> None:
        name = bvh_robot.get_joint_names(GROUP)[0]
        with pytest.raises(JointValueTypeError):
            untyped_contacts(bvh_robot)({name: value})

    def test_duplicate_names_raise(self, bvh_robot: Robot) -> None:
        names = bvh_robot.get_joint_names(GROUP)
        with pytest.raises(DuplicateJointError, match=names[0]):
            bvh_robot.contacts(
                np.r_[1.0, 0.0, Q_HIT[2:]], joint_names=[names[0], names[0], *names[2:]]
            )

    def test_same_joint_as_id_and_name_raises(self, bvh_robot: Robot) -> None:
        name = bvh_robot.get_joint_names(GROUP)[0]
        with pytest.raises(DuplicateJointError, match=name):
            untyped_contacts(bvh_robot)([0.0, 1.0], joint_names=[name, JointId(name)])

    def test_mapping_with_names_raises(self, bvh_robot: Robot) -> None:
        names = bvh_robot.get_joint_names(GROUP)
        with pytest.raises(AmbiguousJointNamesError):
            untyped_contacts(bvh_robot)(dict(zip(names, Q_HIT)), joint_names=["bogus"])

    @pytest.mark.parametrize(
        "joint_names", ["joint_1", b"joint_1", 3, [1], [["joint_1"]], [None]], ids=repr
    )
    def test_names_of_the_wrong_type_raise(self, bvh_robot: Robot, joint_names: Any) -> None:
        with pytest.raises(JointNamesTypeError):
            untyped_contacts(bvh_robot)([0.0], joint_names=joint_names)

    def test_mapping_key_of_the_wrong_type_raises(self, bvh_robot: Robot) -> None:
        with pytest.raises(JointNamesTypeError):
            untyped_contacts(bvh_robot)({1: 0.0})

    def test_joint_ids_are_accepted(self, bvh_robot: Robot) -> None:
        names = bvh_robot.get_joint_names(GROUP)
        ids = [JointId(name) for name in names]
        by_id = untyped_contacts(bvh_robot)(Q_HIT, joint_names=ids)
        assert by_id == bvh_robot.contacts(Q_HIT, joint_names=names)
        assert by_id == untyped_contacts(bvh_robot)(dict(zip(ids, Q_HIT)))
        assert by_id

    def test_integer_values_are_accepted(self, bvh_robot: Robot) -> None:
        names = bvh_robot.get_joint_names(GROUP)
        assert bvh_robot.contacts([0] * 6, joint_names=names) == bvh_robot.contacts(
            Q_HIT, joint_names=names
        )

    def test_empty_values_check_the_current_state(self, bvh_robot: Robot) -> None:
        assert bvh_robot.contacts({}) == bvh_robot.contacts()
        assert bvh_robot.contacts([], joint_names=[]) == bvh_robot.contacts()

    def test_unknown_joint_raises(self, bvh_robot: Robot) -> None:
        with pytest.raises(JointNotFoundError, match="nope"):
            bvh_robot.contacts({"nope": 0.0})

    def test_value_count_mismatch_raises(self, bvh_robot: Robot) -> None:
        with pytest.raises(JointCountMismatchError):
            bvh_robot.contacts([0.0], joint_names=bvh_robot.get_joint_names(GROUP))

    def test_names_required_with_a_sequence(self, bvh_robot: Robot) -> None:
        with pytest.raises(JointNamesRequiredError):
            untyped_contacts(bvh_robot)([0.0] * 6)

    def test_names_without_values_raise(self, bvh_robot: Robot) -> None:
        with pytest.raises(JointCountMismatchError):
            untyped_contacts(bvh_robot)(joint_names=bvh_robot.get_joint_names(GROUP))


def joint_kinds_environment() -> Environment:
    urdf = JOINT_KINDS_URDF.format(
        radius=KINDS_RADIUS, lead_y=KINDS_LEAD_Y, follow_y=KINDS_FOLLOW_Y
    )
    env = Environment()
    assert env.init(urdf, SPHERES_SRDF, LOCATOR)
    return env


class TestJointKinds:
    def test_floating_joint_cannot_be_set_through_contacts(self) -> None:
        robot = Robot(joint_kinds_environment())
        with pytest.raises(JointNotFoundError, match="floating"):
            robot.contacts({"floating": 0.0})

    def test_mimic_follower_does_not_follow_its_leader(self) -> None:
        """`Environment.getState` treats a follower as an independent joint; `contacts` is faithful."""
        robot = Robot(joint_kinds_environment())
        robot.set_collision_margin(KINDS_MARGIN)
        lead = 1.0
        contacts = {(c.link_a, c.link_b): c for c in robot.contacts({"lead": lead})}
        distance = float(contacts["follower", "still"].distance)
        expected = abs(KINDS_FOLLOW_Y) - 2 * KINDS_RADIUS
        assert abs(distance - expected) <= BULLET_DISTANCE_TOL

    def test_gripper_contact_requires_the_mimic_follower(self, discrete_manager_name: str) -> None:
        env = Environment()
        assert env.init(GRIPPER_URDF, SPHERES_SRDF, LOCATOR)
        assert env.setActiveDiscreteContactManager(discrete_manager_name)
        robot = Robot(env, LOCATOR)
        create_obstacle(robot, "workpiece", sphere(0.01), Pose.from_xyz(0.01, 0, 0))
        robot.set_collision_margin(0.0)

        # At zero travel the pads are at ±50 mm. The workpiece is 10 mm to the right.
        robot.set_joints({"drive": 0.005, "follow": -0.005})
        drive = 0.025
        assert robot.contacts({"drive": drive}) == ()
        assert robot.contacts_each([[drive]], joint_names=["drive"]) == ((),)
        robot.set_joints({"drive": drive})
        stale = {"drive": drive, "follow": -0.005}
        assert robot.get_state().as_dict() == stale
        assert robot.contacts() == ()

        # At the same drive position the right pad goes from 15 mm clear to 5 mm inside.
        mimic = robot.scene_graph.getJoint("follow").mimic
        assert mimic.joint_id.name() == "drive"
        follow = mimic.multiplier * drive + mimic.offset
        closed = {"drive": drive, "follow": follow}
        (preview,) = robot.contacts(closed)
        ((batched,),) = robot.contacts_each([[drive, follow]], joint_names=["drive", "follow"])
        assert robot.get_state().as_dict() == stale

        # Reopening just the drive in a query still leaves the stored right pad in contact.
        robot.set_joints(closed)
        (retained,) = robot.contacts({"drive": 0.005})
        for hit in (preview, batched, retained):
            assert (hit.link_a, hit.link_b) == ("right_pad", "workpiece")
            assert hit.distance < 0


class TestEnvironmentWithNoScene:
    @staticmethod
    def calls(robot: Robot) -> list[Callable[[], Any]]:
        return [
            robot.contacts,
            lambda: robot.contacts({}),
            lambda: robot.contacts({"joint_1": 0.0}),
            lambda: robot.contacts([0.0], joint_names=["joint_1"]),
        ]

    def test_never_initialized(self) -> None:
        robot = Robot(Environment(), LOCATOR)
        for call in self.calls(robot):
            with pytest.raises(UninitializedEnvironmentError):
                call()

    def test_cleared_after_a_query(self, bvh_robot: Robot) -> None:
        assert bvh_robot.contacts()
        bvh_robot.env.clear()
        for call in self.calls(bvh_robot):
            with pytest.raises(UninitializedEnvironmentError):
                call()

    def test_no_contact_manager_plugins(self) -> None:
        env, locator = spheres_environment(SRDF_WITHOUT_PLUGINS)
        assert env.isInitialized()
        with pytest.raises(NoContactManagerError):
            Robot(env, locator).contacts()


class TestCostAndConcurrency:
    def test_pose_changes_do_not_clone_a_manager(self, robot: Robot) -> None:
        names = robot.get_joint_names(GROUP)

        class CountingEnv:
            clones = 0

            def __getattr__(self, name: str) -> Any:
                return getattr(real, name)

            def getDiscreteContactManager(self) -> Any:  # noqa: N802
                type(self).clones += 1
                return real.getDiscreteContactManager()

        real = robot.env
        robot.env = cast(Environment, CountingEnv())
        for i in range(N_REUSE_QUERIES):
            robot.contacts(Q_HIT if i % 2 else Q_FREE, joint_names=names)
        assert CountingEnv.clones == 1

    def test_the_key_does_not_read_the_command_history(self, bvh_robot: Robot) -> None:
        """Reading the history costs O(commands) per query, which a long-lived scene accumulates."""
        real = bvh_robot.env

        class NoHistoryEnv:
            def __getattr__(self, name: str) -> Any:
                return getattr(real, name)

            def getCommandHistory(self) -> Any:  # noqa: N802
                raise AssertionError("the command history was read")

        bvh_robot.env = cast(Environment, NoHistoryEnv())
        bvh_robot.contacts()
        bvh_robot.contacts(Q_HIT, joint_names=bvh_robot.get_joint_names(GROUP))

    def test_concurrent_queries_each_get_their_own_state(self, robot: Robot) -> None:
        names = robot.get_joint_names(GROUP)
        plugin = active_plugin(robot.env)
        want = {
            "hit": raw_answer(robot.env, robot.env.getState(names, Q_HIT)),
            "free": raw_answer(robot.env, robot.env.getState(names, Q_FREE)),
        }
        assert want["hit"] and not want["free"]
        wrong: list[str] = []

        def worker(key: str, q: np.ndarray) -> None:
            for _ in range(N_THREAD_QUERIES):
                got = normalize_high(robot.contacts(q, joint_names=names))
                if not rows_match(got, want[key], plugin):
                    wrong.append(key)

        threads = [
            threading.Thread(target=worker, args=("hit", Q_HIT) if i % 2 else ("free", Q_FREE))
            for i in range(N_THREADS)
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        assert not wrong

    def test_explicit_query_ignores_a_concurrent_state_writer(self, robot: Robot) -> None:
        names = robot.get_joint_names(GROUP)
        plugin = active_plugin(robot.env)
        want = raw_answer(robot.env, robot.env.getState(names, Q_HIT))
        assert want
        stop = threading.Event()

        def writer() -> None:
            i = 0
            while not stop.is_set():
                robot.env.setState(names, Q_HIT if i % 2 else Q_FREE)
                i += 1

        thread = threading.Thread(target=writer)
        thread.start()
        wrong = 0
        for _ in range(N_THREAD_QUERIES):
            got = normalize_high(robot.contacts(Q_HIT, joint_names=names))
            wrong += not rows_match(got, want, plugin)
        stop.set()
        thread.join()
        assert not wrong
