"""One worker-limit contract across the Batched API (#563)."""

import ast
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_support_path
from tesseract_robotics.collision import (
    ContactRequest,
    ContactTestEach,
    ContactTestType,
    ThreadCountError,
)
from tesseract_robotics.common import (
    Isometry3d,
    apply_directions_each,
    norm_each,
    orthonormality_residual_each,
    rotation_determinant_each,
)
from tesseract_robotics.environment import Environment
from tesseract_robotics.geometry import Sphere
from tesseract_robotics.kinematics import NonFiniteJacobianError, calcManipulabilityVolume_each

from .tesseract_collision.test_contact_test_each import (
    CONFIGS,
    FIELDS_FLOAT,
    MOVING,
    _assert_matches_loop,
    _configurations,
    _loop,
    _scene,
)
from .tesseract_environment.test_tesseract_environment import _fresh_env
from .tesseract_support_resource_locator import TesseractSupportResourceLocator

# Uneven splits large enough to exercise workers on both kinematics and cheap vector rows.
THREADS = 3
ROWS = 1024 + THREADS
VECTOR_ROWS = 2 * 65536 + THREADS
TIP = "tool0"
BASE = "base_link"


def test_batch_signatures_have_one_keyword_only_limit():
    """Include new *_each and *_batch bindings and every overload as the API grows."""
    root = Path(__file__).resolve().parents[1] / "src" / "tesseract_robotics"
    checked = set()
    for path in root.rglob("*.pyi"):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for owner in [tree, *(n for n in tree.body if isinstance(n, ast.ClassDef))]:
            for fn in owner.body:
                if not isinstance(fn, ast.FunctionDef):
                    continue
                if any(
                    isinstance(decorator, ast.Name)
                    and decorator.id == "property"
                    or isinstance(decorator, ast.Attribute)
                    and decorator.attr == "setter"
                    for decorator in fn.decorator_list
                ):
                    continue
                name = fn.name
                handle = isinstance(owner, ast.ClassDef) and owner.name == "ContactTestEach"
                if not (
                    name.endswith(("_each", "_batch"))
                    or name in {"apply_points", "apply_directions"}
                    or (handle and name == "run")
                ):
                    continue
                keywords = dict(
                    zip((a.arg for a in fn.args.kwonlyargs), fn.args.kw_defaults, strict=True)
                )
                assert next(iter(keywords), None) == "threads", (path, fn.lineno, name)
                default = keywords["threads"]
                assert isinstance(default, ast.Constant) and default.value is None, (
                    path,
                    fn.lineno,
                    name,
                )
                checked.add(name)
    assert {"run", "contactTest_each", "calcJacobian_each", "norm_each"} <= checked


def test_limit_can_exceed_the_number_of_rows():
    v = np.array([[3.0, 4.0, 0.0]])
    np.testing.assert_array_equal(norm_each(v, threads=1024), [5.0])


@pytest.mark.parametrize(
    "call", [norm_each, Isometry3d().apply_points, Isometry3d().apply_directions]
)
def test_vector_limit_is_keyword_only(call: Callable[..., object]) -> None:
    vectors = np.array([[3.0, 4.0, 0.0]])
    call(vectors, threads=1)
    with pytest.raises(TypeError):
        call(vectors, 1)


def _check(call, *args):
    """The same caller works with every stateless batch function, even on zero rows."""
    expected = call(*args)
    for threads in (None, 1, THREADS):
        actual = call(*args, threads=threads)
        if isinstance(expected, tuple):
            for got, want in zip(actual, expected, strict=True):
                np.testing.assert_array_equal(got, want)
        else:
            np.testing.assert_array_equal(actual, expected)
    for invalid in (0, 1025):
        with pytest.raises(ThreadCountError, match="threads must be 1 to 1024"):
            call(*args, threads=invalid)


@pytest.mark.parametrize("rows", [0, ROWS, VECTOR_ROWS])
def test_transform_and_vector_batches(rows):
    poses = np.tile(np.eye(4), (rows, 1, 1))
    poses[:, 0, 3] = np.arange(rows)
    poses[::2, :2, :2] = [[0.0, -1.0], [1.0, 0.0]]
    iso = Isometry3d(
        np.array([[0, -1, 0, 2], [1, 0, 0, 1], [0, 0, 1, 3], [0, 0, 0, 1]], dtype=float)
    )
    vectors = np.random.default_rng(563).normal(size=(rows, 4))[:, :3]
    for call in (iso.apply_points, iso.apply_directions, norm_each):
        _check(call, vectors)
    for call in (
        iso.compose_each,
        iso.precompose_each,
        orthonormality_residual_each,
        rotation_determinant_each,
    ):
        _check(call, poses[::-1])
    _check(apply_directions_each, poses, vectors)


@pytest.fixture(scope="module")
def env():
    root = get_tesseract_support_path() / "urdf"
    environment = Environment()
    assert environment.init(
        root / "abb_irb2400.urdf", root / "abb_irb2400.srdf", TesseractSupportResourceLocator()
    )
    return environment


@pytest.mark.parametrize("rows", [0, ROWS])
def test_kinematics_pipeline_and_all_overloads(env, rows):
    group = env.getKinematicGroup("manipulator")
    limits = group.getLimits().joint_limits
    qs = np.random.default_rng(563).uniform(
        limits[:, 0], limits[:, 1], size=(rows, group.numJoints())
    )
    links = ["link_2", TIP]
    _check(group.calcFwdKin_each, qs, links)
    _check(env.link_transforms_batch, group.getJointIds(), qs, links)
    for args in [(TIP,), ("link_2", TIP)]:
        _check(group.calcJacobian_each, qs, *args)
        _check(group.calcJacobian_each, qs, *args, np.array([0.1, 0.0, 0.0]))
    _check(calcManipulabilityVolume_each, group.calcJacobian_each(qs, TIP))
    poses = group.calcFwdKin_each(qs, [TIP])[:, 0]
    poses[1::THREADS, 0, 3] = 50.0  # m, unreachable targets interleaved with reachable ones
    _check(group.calcInvKin_each, poses, BASE, TIP, np.zeros(group.numJoints()))
    _check(group.calcInvKin_each, poses, BASE, TIP, qs)


@pytest.mark.parametrize("solver", ["KDLInvKinChainLMA", "KDLInvKinChainNR"])
def test_parallel_ik_preserves_iterative_solver_results(solver):
    """Splitting a numerical solve must preserve the seed, solutions and offsets of each row."""
    scene = _fresh_env()
    group = scene.getKinematicGroup("manipulator", solver)
    limits = group.getLimits().joint_limits
    qs = np.random.default_rng(563).uniform(*limits.T, size=(ROWS, group.numJoints()))
    poses = group.calcFwdKin_each(qs, [TIP])[:, 0]
    # Start near each target but require the solver to iterate. Leave one target unreachable.
    seeds = qs * 0.9
    poses[ROWS // 2, 0, 3] = 50.0
    solutions, offsets = group.calcInvKin_each(poses, BASE, TIP, seeds, threads=1)
    assert len(solutions) > 0
    assert offsets[ROWS // 2] == offsets[ROWS // 2 + 1]
    for threads in (None, THREADS):
        threaded, indices = group.calcInvKin_each(poses, BASE, TIP, seeds, threads=threads)
        np.testing.assert_array_equal(indices, offsets)
        np.testing.assert_array_equal(threaded, solutions)


def test_parallel_link_transforms_keep_unspecified_joints_and_link_order():
    scene = _fresh_env()
    joints = scene.getActiveJointIds()
    current = np.linspace(-0.5, 0.5, len(joints))
    scene.setState(joints, current)
    moved = joints[::-2]
    values = np.random.default_rng(563).uniform(-1, 1, (ROWS, len(moved)))
    links = [TIP, BASE, "link_3", TIP]
    expected = []
    for row in values:
        transforms = scene.getState(moved, row).link_transforms
        expected.append([transforms[link].matrix for link in links])
    for threads in (1, THREADS):
        actual = scene.link_transforms_batch(moved, values, links, threads=threads)
        np.testing.assert_array_equal(actual, expected)
    np.testing.assert_array_equal(scene.getCurrentJointValues(), current)


@pytest.mark.parametrize("first", [3, ROWS // 2])
def test_first_invalid_row_reaches_the_caller(first):
    jacobians = np.tile(np.eye(6), (ROWS, 1, 1))
    jacobians[[first, -1], 0, 0] = np.nan
    with pytest.raises(NonFiniteJacobianError, match=f"jacobian {first} "):
        calcManipulabilityVolume_each(jacobians, threads=THREADS)


def test_handle_limit_applies_to_one_call(discrete_manager):
    assert discrete_manager.addCollisionObject("obstacle", 0, [Sphere(0.1)], [Isometry3d()])
    assert discrete_manager.addCollisionObject("probe", 0, [Sphere(0.1)], [Isometry3d()])
    discrete_manager.setActiveCollisionObjects(["probe"])
    handle = ContactTestEach(discrete_manager, threads=THREADS)
    stats: Callable[[], dict[str, int | list[int]]] = getattr(handle, "_stats")
    poses = np.tile(np.eye(4), (ROWS, 1, 1, 1))
    poses[:, 0, 0, 3] = np.linspace(0.1, 0.3, ROWS)
    batch = (["probe"], poses, ContactRequest(ContactTestType.ALL))
    serial, expected = handle.run(*batch, threads=1, full=True)
    assert 0 < expected[-1] < ROWS
    assert not stats()["pool_started"]
    parallel, offsets = handle.run(*batch, threads=2, full=True)
    np.testing.assert_array_equal(offsets, expected)
    np.testing.assert_array_equal(parallel.distance, serial.distance)
    np.testing.assert_array_equal(parallel.transform, serial.transform)
    assert stats()["workers_used"] == 2
    handle.run(*batch)
    assert stats()["clones_live"] == handle.threads == THREADS
    handle.run(*batch, threads=1)
    assert stats()["workers_used"] == 1
    handle.run(*batch, threads=2 * THREADS)
    assert stats()["clones_live"] == THREADS
    with pytest.raises(ThreadCountError):
        handle.run(*batch, threads=0)


@pytest.mark.parametrize("update_poses", [True, False], ids=["moving", "empty-update"])
def test_repeated_pose_is_independent_of_previous_row(discrete_manager, update_poses):
    """A lane can finish one batch on the very pose it starts on next."""
    scene = _scene(discrete_manager)
    # At configuration 2 the rotated boxes overlap. A warm GJK guess changes Coal's witness (#567).
    pose = _configurations(CONFIGS)[2:3]
    request = ContactRequest(ContactTestType.ALL)
    ids = list(MOVING)
    if not update_poses:
        # A query with no pose updates still needs a fresh guess. Reasserting the
        # enabled links must leave the disabled mover out of every clone's contacts.
        scene.setCollisionObjectsTransform(ids, pose[0])
        assert scene.disableCollisionObject("mover_b")
        ids = []
        pose = pose[:, :0]
    cold = _loop(scene.clone(), ids, pose, request)[0]
    assert ("fixed_0", "mover_a") in cold["pairs"]
    assert (("fixed_3", "mover_b") in cold["pairs"]) == update_poses
    handle = ContactTestEach(scene, threads=THREADS)
    for threads, count in [(1, 1), (1, 1), (1, CONFIGS), (THREADS, CONFIGS)]:
        rows, offsets = handle.run(
            ids, np.repeat(pose, count, axis=0), request, threads=threads, full=True
        )
        np.testing.assert_array_equal(offsets, np.arange(count + 1) * len(cold["pairs"]))
        # FCL's independent clones have a measured spread. Bullet and Coal agree exactly.
        if scene.getName().startswith("FCL"):
            _assert_matches_loop(rows, offsets, [cold] * count)
        else:
            for field in FIELDS_FLOAT:
                np.testing.assert_array_equal(
                    getattr(rows, field), np.concatenate([cold[field]] * count)
                )
    assert scene.isCollisionObjectEnabled("mover_b") == update_poses
