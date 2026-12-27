"""The collision backends timed against each other on the same contact queries and one plan (#488).

Every manager of the test matrix (tests/contact_manager_backends.py) runs the same queries: the
same objects, the same transforms, the same margin and the same request. Before a query is timed
the test checks that the manager reports the pairs the scene is built to put in contact, and for
`CLOSEST` and `ALL` a penetration among them, so every timing is of equal work. A test asserts
only that, never a time.

Scenes:

- `robot`: the glass-upright KUKA iiwa (tests/tesseract_motion_planners/test_trajopt_backends.py)
  with its sphere obstacle, every link in the manager and the moving links active. Discrete: the
  arm halfway between the example's start and end, where links 5, 6 and 7 reach the sphere. Cast:
  the swept motion from start to end.
- `primitives`: five static primitives (box, sphere, cylinder, capsule, cone) and five moving
  ones, each moving primitive over a static one of another shape.
- `mesh`: two triangle meshes of a 0.25 m sphere, one 0.2 m into the other (upstream's
  collision_mesh_mesh_unit), at margin 0 (see `MESH_MARGIN_M`). Discrete only; the cast scenes
  sweep the convex hulls.
- `convex`: the convex hulls of those meshes, overlapping (discrete) or swept through each other
  (cast).

The timed call sets the active objects' transforms and runs `contactTest`, which is what a
collision evaluator does per state. `ALL` on the mesh scene reports a backend-specific number of
contacts per pair; each benchmark records its count in `extra_info["contacts"]`.

The planning benchmark plans the glass-upright TrajOpt problem with the `DISCRETE` evaluator on
each discrete manager and the `CONTINUOUS` evaluator on each continuous one, through one held
`TaskComposer`.

Run and write the docs tables with `pixi run python -m tests.benchmarks.collision_backend_report`;
the results are in docs/developer/collision-backend-benchmarks.md.
"""

from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import (
    CollisionEvaluatorType,
    ContactManagersPluginFactory,
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    makeConvexMesh,
)
from tesseract_robotics.common import CollisionMarginData, Isometry3d
from tesseract_robotics.examples.glass_upright_example import END_JOINTS_RAD, START_JOINTS_RAD
from tesseract_robotics.geometry import (
    Box,
    Capsule,
    Cone,
    Cylinder,
    Geometry,
    Mesh,
    Sphere,
    createMeshFromPath,
)
from tesseract_robotics.planning import Robot, TaskComposer

from ..contact_manager_backends import (
    CONTINUOUS_MANAGERS,
    ContactManager,
    activate_manager,
    create_manager,
    evaluator_cases,
)
from ..planning_validity import JointGoal, assert_trajectory_valid
from ..tesseract_motion_planners.test_trajopt_backends import (
    GROUP,
    OBSTACLE,
    PIPELINE,
    _profiles,
    _program,
    _robot,
)
from .planning_measurements import PlanningBenchmark, PlanningRound, benchmark_plans, solve_timer

# [m] Contact margin of every query but the mesh scene's: wide enough that the robot's link_5,
# which stays 2.6 mm clear of the sphere halfway through the motion, is a reported pair and not
# only penetrations.
CONTACT_MARGIN_M = 0.05
# [m] Contact margin of the mesh scene. At a positive margin FCL's manager answers with a distance
# query (fcl_utils.cpp `distanceCallback`), and FCL's mesh-mesh distance of overlapping meshes is
# 0.0, not a penetration: one contact at distance 0 where the other backends report 192
# penetrating ones. At margin 0 every backend runs its collision query and reports penetration.
MESH_MARGIN_M = 0.0
# Untimed queries before each benchmark: the first ones build bounding-volume trees and caches.
WARMUP_QUERIES = 20
# Timed plans per manager, after one untimed warm-up plan. The report takes the minimum, which a
# loaded machine reaches only if some rounds run undisturbed; a plan takes 10-50 ms, so 50 rounds
# cost at most 2.5 s per manager.
PLAN_ROUNDS = 50

# [m] Centre-to-centre spacing of the primitives along x: more than the largest pair of extents
# (0.28 m half-diagonal of the 0.4 m box, twice) plus the margin, so only stacked pairs touch.
PRIMITIVE_SPACING_M = 1.0
# [m] Height of a moving primitive over its static one: below the smallest sum of half heights
# (0.2 + 0.2 m), so every stacked pair penetrates.
PRIMITIVE_STACK_M = 0.3
# [m] Height a moving primitive sweeps from and to in the cast: clear of its static one by more
# than the margin at both ends (0.4 m tallest half height, twice, plus 0.05 m).
PRIMITIVE_SWEEP_M = 1.0
# [m] Radius and length of the primitives, and the box's edge.
PRIMITIVE_RADIUS_M = 0.2
PRIMITIVE_LENGTH_M = 0.4
# [m] Offset of the second sphere mesh: upstream's "inside" case.
MESH_OFFSET_M = 0.2
# [m] Start and end of the convex hull's sweep along x: 1 m clear of the static hull either side.
CONVEX_SWEEP_M = 1.0


def _pose(x: float = 0.0, y: float = 0.0, z: float = 0.0) -> Isometry3d:
    matrix = np.eye(4)
    matrix[:3, 3] = [x, y, z]
    return Isometry3d(matrix)


def _primitives() -> list[Geometry]:
    r, length = PRIMITIVE_RADIUS_M, PRIMITIVE_LENGTH_M
    return [
        Box(length, length, length),
        Sphere(r),
        Cylinder(r, length),
        Capsule(r, length),
        Cone(r, length),
    ]


def _sphere_mesh() -> Mesh:
    (mesh,) = createMeshFromPath(str(get_tesseract_support_path() / "meshes" / "sphere_p25m.ply"))
    return mesh


def _add(manager: ContactManager, name: str, shape: Geometry) -> None:
    assert manager.addCollisionObject(name, 0, [shape], [_pose()])


@dataclass(frozen=True)
class Scene:
    """A populated manager, the transforms each query sets, and the pairs it must report.

    Attributes:
        manager: The manager, objects added, active objects and margin set.
        move: Sets the active objects' transforms; called inside every timed query.
        pairs: The (sorted) link-name pairs every backend reports in contact.
    """

    manager: ContactManager
    move: Callable[[], None]
    pairs: frozenset[tuple[str, str]]


def _pairs(*pairs: tuple[str, str]) -> frozenset[tuple[str, str]]:
    return frozenset((min(a, b), max(a, b)) for a, b in pairs)


ROBOT_PAIRS = _pairs(*((f"link_{i}", OBSTACLE) for i in (5, 6, 7)))


def _robot_scene(manager_name: str, cast: bool) -> Scene:
    robot = _robot()
    env = robot.env
    names = robot.get_joint_names(GROUP)
    active = env.getActiveLinkIds()
    start = env.getLinkTransforms(names, np.array(START_JOINTS_RAD))
    end = env.getLinkTransforms(names, np.array(END_JOINTS_RAD))
    halfway = env.getLinkTransforms(
        names, 0.5 * (np.array(START_JOINTS_RAD) + np.array(END_JOINTS_RAD))
    )
    manager: ContactManager
    if cast:
        manager = continuous = env.getContinuousContactManager(manager_name)

        def move() -> None:
            continuous.setCollisionObjectsTransform(active, start, end)
    else:
        manager = env.getDiscreteContactManager(manager_name)

        def move() -> None:
            manager.setCollisionObjectsTransform(active, halfway)

    manager.setActiveCollisionObjects(active)
    manager.setCollisionMarginData(CollisionMarginData(CONTACT_MARGIN_M))
    return Scene(manager, move, ROBOT_PAIRS)


def _bare_scene(
    manager: ContactManager,
    static: list[Geometry],
    moving: list[Geometry],
    starts: list[Isometry3d],
    ends: list[Isometry3d] | None,
    margin: float = CONTACT_MARGIN_M,
) -> Scene:
    """`static[i]` at the origin of slot i, `moving[i]` at `starts[i]` (swept to `ends[i]`)."""
    for i, shape in enumerate(static):
        _add(manager, f"static_{i}", shape)
        manager.setCollisionObjectsTransform(f"static_{i}", _pose(x=i * PRIMITIVE_SPACING_M))
    active = [f"moving_{i}" for i in range(len(moving))]
    for name, shape in zip(active, moving, strict=True):
        _add(manager, name, shape)
    manager.setActiveCollisionObjects(active)
    manager.setCollisionMarginData(CollisionMarginData(margin))
    poses = (starts,) if ends is None else (starts, ends)

    def move() -> None:
        manager.setCollisionObjectsTransform(active, *poses)

    return Scene(manager, move, _pairs(*((f"static_{i}", a) for i, a in enumerate(active))))


def _primitive_scene(manager: ContactManager, cast: bool) -> Scene:
    static = _primitives()
    moving = static[1:] + static[:1]
    xs = [i * PRIMITIVE_SPACING_M for i in range(len(static))]
    if cast:
        starts = [_pose(x=x, z=PRIMITIVE_SWEEP_M) for x in xs]
        ends = [_pose(x=x, z=-PRIMITIVE_SWEEP_M) for x in xs]
        return _bare_scene(manager, static, moving, starts, ends)
    return _bare_scene(manager, static, moving, [_pose(x=x, z=PRIMITIVE_STACK_M) for x in xs], None)


def _mesh_scene(manager: ContactManager, cast: bool) -> Scene:
    assert not cast, "the mesh scene is discrete only"
    return _bare_scene(
        manager, [_sphere_mesh()], [_sphere_mesh()], [_pose(x=MESH_OFFSET_M)], None, MESH_MARGIN_M
    )


def _convex_scene(manager: ContactManager, cast: bool) -> Scene:
    static, moving = makeConvexMesh(_sphere_mesh()), makeConvexMesh(_sphere_mesh())
    if cast:
        return _bare_scene(
            manager, [static], [moving], [_pose(x=-CONVEX_SWEEP_M)], [_pose(x=CONVEX_SWEEP_M)]
        )
    return _bare_scene(manager, [static], [moving], [_pose(x=MESH_OFFSET_M)], None)


BARE_SCENES = {"primitives": _primitive_scene, "mesh": _mesh_scene, "convex": _convex_scene}
DISCRETE_SCENES = ("robot", "primitives", "mesh", "convex")
CONTINUOUS_SCENES = ("robot", "primitives", "convex")
TEST_TYPES = (ContactTestType.FIRST, ContactTestType.CLOSEST, ContactTestType.ALL)
# The `test_type` recorded for the timed transform update alone.
TRANSFORMS_ONLY = "transforms"


def _scene(factory: ContactManagersPluginFactory, scene: str, manager_name: str) -> Scene:
    cast = manager_name in CONTINUOUS_MANAGERS
    if scene == "robot":
        return _robot_scene(manager_name, cast)
    return BARE_SCENES[scene](create_manager(factory, manager_name), cast)


def _query(scene: Scene, results: ContactResultMap, request: ContactRequest) -> None:
    results.clear()
    scene.move()
    scene.manager.contactTest(results, request)


def _reported(results: ContactResultMap) -> frozenset[tuple[str, str]]:
    contacts = results.flattenCopyResults()
    return _pairs(
        *((a.name(), b.name()) for a, b in (contacts[i].link_ids for i in range(len(contacts))))
    )


class QueryBenchmark(Protocol):
    group: str | None
    extra_info: dict[str, object]

    def __call__(self, target: Callable[..., None], *args: object) -> object: ...


def _bench_query(
    benchmark: QueryBenchmark,
    factory: ContactManagersPluginFactory,
    scene_name: str,
    manager_name: str,
    test_type: ContactTestType,
) -> None:
    scene = _scene(factory, scene_name, manager_name)
    request = ContactRequest(test_type)
    results = ContactResultMap()
    for _ in range(WARMUP_QUERIES):
        _query(scene, results, request)
    reported = _reported(results)
    # FIRST stops at the first pair in contact, and which pair that is depends on the backend.
    if test_type == ContactTestType.FIRST:
        assert reported and reported <= scene.pairs, (manager_name, sorted(reported))
    else:
        assert reported == scene.pairs, (manager_name, sorted(reported))
        # Every scene puts a pair into penetration: a backend that reports none did less work.
        contacts = results.flattenCopyResults()
        deepest = min(contacts[i].distance for i in range(len(contacts)))
        assert deepest < 0.0, (manager_name, deepest)

    benchmark.group = f"{scene_name} {test_type.name}"
    benchmark.extra_info.update(
        kind="query",
        scene=scene_name,
        test_type=test_type.name,
        manager=manager_name,
        margin_m=scene.manager.getCollisionMarginData().getMaxCollisionMargin(),
        contacts=len(results.flattenCopyResults()),
        pairs=len(reported),
    )
    benchmark(_query, scene, results, request)


def _move(scene: Scene, results: ContactResultMap) -> None:
    results.clear()
    scene.move()


def _bench_move(
    benchmark: QueryBenchmark,
    factory: ContactManagersPluginFactory,
    scene_name: str,
    manager_name: str,
) -> None:
    """The timed query without `contactTest`: the share of each query that is not the test."""
    scene = _scene(factory, scene_name, manager_name)
    results = ContactResultMap()
    for _ in range(WARMUP_QUERIES):
        _move(scene, results)

    benchmark.group = f"{scene_name} {TRANSFORMS_ONLY}"
    benchmark.extra_info.update(
        kind="query",
        scene=scene_name,
        test_type=TRANSFORMS_ONLY,
        manager=manager_name,
        margin_m=scene.manager.getCollisionMarginData().getMaxCollisionMargin(),
        contacts=0,
        pairs=0,
    )
    benchmark(_move, scene, results)


@pytest.mark.parametrize("scene_name", DISCRETE_SCENES)
def test_discrete_move(
    benchmark: QueryBenchmark,
    contact_manager_factory: ContactManagersPluginFactory,
    scene_name: str,
    discrete_manager_name: str,
) -> None:
    _bench_move(benchmark, contact_manager_factory, scene_name, discrete_manager_name)


@pytest.mark.parametrize("scene_name", CONTINUOUS_SCENES)
def test_cast_move(
    benchmark: QueryBenchmark,
    contact_manager_factory: ContactManagersPluginFactory,
    scene_name: str,
    continuous_manager_name: str,
) -> None:
    _bench_move(benchmark, contact_manager_factory, scene_name, continuous_manager_name)


@pytest.mark.parametrize("test_type", TEST_TYPES, ids=lambda t: t.name)
@pytest.mark.parametrize("scene_name", DISCRETE_SCENES)
def test_discrete_query(
    benchmark: QueryBenchmark,
    contact_manager_factory: ContactManagersPluginFactory,
    scene_name: str,
    test_type: ContactTestType,
    discrete_manager_name: str,
) -> None:
    _bench_query(benchmark, contact_manager_factory, scene_name, discrete_manager_name, test_type)


@pytest.mark.parametrize("test_type", TEST_TYPES, ids=lambda t: t.name)
@pytest.mark.parametrize("scene_name", CONTINUOUS_SCENES)
def test_cast_query(
    benchmark: QueryBenchmark,
    contact_manager_factory: ContactManagersPluginFactory,
    scene_name: str,
    test_type: ContactTestType,
    continuous_manager_name: str,
) -> None:
    _bench_query(benchmark, contact_manager_factory, scene_name, continuous_manager_name, test_type)


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    """One composer for the module, so no round times the plugin load (#137)."""
    return TaskComposer.from_config()


@pytest.mark.parametrize(
    ("evaluator", "manager_name"),
    evaluator_cases(CollisionEvaluatorType.DISCRETE, CollisionEvaluatorType.CONTINUOUS),
)
@pytest.mark.benchmark(timer=solve_timer)
def test_glass_upright_plan(
    benchmark: PlanningBenchmark,
    composer: TaskComposer,
    evaluator: CollisionEvaluatorType,
    manager_name: str,
) -> None:
    robot = _robot()
    activate_manager(robot.env, manager_name)
    program = _program(robot)
    profiles = _profiles(evaluator)
    start = dict(zip(robot.get_joint_names(GROUP), START_JOINTS_RAD, strict=True))
    goal = JointGoal.build(END_JOINTS_RAD)

    benchmark.group = "glass-upright TrajOpt"
    benchmark.extra_info.update(kind="plan", evaluator=evaluator.name, manager=manager_name)

    def run(round_: PlanningRound) -> None:
        scene = Robot.build(robot.env.clone())
        round_.solve(
            lambda: composer.plan(robot, program, pipeline=PIPELINE, profiles=profiles),
            lambda result: assert_trajectory_valid(scene, result, goal, group=GROUP, start=start),
        )

    benchmark_plans(benchmark, run, rounds=PLAN_ROUNDS)
