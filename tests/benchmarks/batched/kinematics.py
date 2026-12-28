"""Single-threaded ABB IRB 2400 comparisons against the same live C++ group."""

from collections.abc import Iterator
from functools import partial

import _batch_cpp as cpp
import numpy as np
from numpy.typing import NDArray

from tesseract_robotics.common import Isometry3d
from tesseract_robotics.kinematics import (
    KinematicGroup,
    KinGroupIKInput,
    calcManipulabilityVolume,
    calcManipulabilityVolume_each,
)
from tesseract_robotics.planning import Robot

from .timing import Calls, Case, Matrix, PointsMetres, PoseStack, dense, wall_time

type JointRowsRad = np.ndarray[tuple[int, int], np.dtype[np.float64]]

ROWS = 1_000
MILLION = 1_000_000
TWIST_ROWS = 6  # Three linear and three angular velocity components.
OPW_BRANCHES = 8  # Shoulder, elbow and wrist choices for this six-axis arm.
SEED = 2026
LIMIT_INSET = 0.1  # Sample the middle 80% of each joint's range, as in test_batched_api.
TIP = "tool0"
BASE = "base_link"
MOVING_BASE = "link_2"
POINT_IN_TOOL_M = np.array([0.01, -0.02, 0.10])


def configurations(group: KinematicGroup, count: int = ROWS) -> JointRowsRad:
    limits = group.getLimits().joint_limits
    inset = LIMIT_INSET * (limits[:, 1] - limits[:, 0])
    return np.random.default_rng(SEED).uniform(
        limits[:, 0] + inset, limits[:, 1] - inset, size=(count, group.numJoints())
    )


def inverse(group: KinematicGroup, poses: PoseStack, qs: JointRowsRad, *, per_pose: bool) -> Calls:
    seed = np.zeros(group.numJoints())
    seeds: JointRowsRad = qs if per_pose else np.broadcast_to(seed, qs.shape)
    batch = partial(group.calcInvKin_each, poses, BASE, TIP, qs if per_pose else seed)

    def loop() -> list[list[Matrix]]:
        return [
            group.calcInvKin(KinGroupIKInput(Isometry3d(pose), BASE, TIP), initial)
            for pose, initial in zip(poses, seeds, strict=True)
        ]

    solutions, offsets = batch()
    scalar = loop()
    np.testing.assert_array_equal(offsets, np.cumsum([0, *map(len, scalar)]))
    np.testing.assert_array_equal(solutions, np.vstack([q for row in scalar for q in row]))
    calls = (wall_time(loop), wall_time(batch))
    native = (
        partial(cpp.inverse_seeded, group, poses, qs)
        if per_pose
        else partial(cpp.inverse, group, poses, seed)
    )
    _, cpp_solutions, cpp_offsets = native()
    np.testing.assert_array_equal(cpp_solutions, solutions)
    np.testing.assert_array_equal(cpp_offsets, offsets)
    return *calls, lambda: native()[0]


def kinematics(robot: Robot, qs: JointRowsRad) -> Iterator[Case]:
    group = robot.env.getKinematicGroup("manipulator")
    fk = partial(group.calcFwdKin_each, qs, [TIP])
    poses = fk()[:, 0]
    yield (
        "calcFwdKin_each",
        dense(
            lambda: [[group.calcFwdKin(q)[TIP].matrix] for q in qs],
            fk,
            partial(cpp.forward, group, qs),
        ),
    )
    yield "calcInvKin_each · one seed", inverse(group, poses, qs, per_pose=False)
    jacobian = partial(group.calcJacobian_each, qs, TIP)
    yield (
        "calcJacobian_each",
        dense(
            lambda: [group.calcJacobian(q, TIP) for q in qs],
            jacobian,
            partial(cpp.jacobian, group, qs),
        ),
    )
    if len(qs) != ROWS:
        return
    yield "calcInvKin_each · seed per pose", inverse(group, poses, qs, per_pose=True)
    yield (
        "calcJacobian_each · point",
        dense(
            lambda: [group.calcJacobian(q, TIP, POINT_IN_TOOL_M) for q in qs],
            partial(group.calcJacobian_each, qs, TIP, POINT_IN_TOOL_M),
            partial(cpp.jacobian_at, group, qs, POINT_IN_TOOL_M),
        ),
    )
    yield (
        "calcJacobian_each · relative",
        dense(
            lambda: [group.calcJacobian(q, MOVING_BASE, TIP) for q in qs],
            partial(group.calcJacobian_each, qs, MOVING_BASE, TIP),
            partial(cpp.relative, group, qs),
        ),
    )
    yield (
        "calcJacobian_each · relative point",
        dense(
            lambda: [group.calcJacobian(q, MOVING_BASE, TIP, POINT_IN_TOOL_M) for q in qs],
            partial(group.calcJacobian_each, qs, MOVING_BASE, TIP, POINT_IN_TOOL_M),
            partial(cpp.relative_at, group, qs, POINT_IN_TOOL_M),
        ),
    )
    jacobians = jacobian()
    yield (
        "calcManipulabilityVolume_each",
        dense(
            lambda: [calcManipulabilityVolume(j) for j in jacobians],
            partial(calcManipulabilityVolume_each, jacobians),
            partial(cpp.volumes, jacobians),
        ),
    )
    ids = group.getJointIds()
    yield (
        "link_transforms_batch",
        dense(
            lambda: [[robot.env.getState(ids, q).link_transforms[TIP].matrix] for q in qs],
            partial(robot.env.link_transforms_batch, ids, qs, [TIP]),
            partial(cpp.environment_fk, robot.env, group, qs),
        ),
    )


def million(robot: Robot) -> Iterator[Case]:
    """One million distinct rows per call. Check every pose, matrix, solution and offset."""
    group = robot.env.getKinematicGroup("manipulator")
    qs = configurations(group, MILLION)
    forward = partial(group.calcFwdKin_each, qs, [TIP])
    poses: PoseStack = forward()[:, 0]

    # Keep one contiguous output per calculation. A million retained lists of tiny NumPy
    # objects would time allocator pressure and make the loop needlessly memory hungry.
    def forward_loop() -> Matrix:
        result = np.empty_like(poses)
        for i, row in enumerate(qs):
            result[i] = group.calcFwdKin(row)[TIP].matrix
        return result[:, None]

    def jacobian_loop() -> Matrix:
        result = np.empty((len(qs), TWIST_ROWS, group.numJoints()))
        for i, row in enumerate(qs):
            result[i] = group.calcJacobian(row, TIP)
        return result

    yield "calcFwdKin_each", dense(forward_loop, forward, partial(cpp.forward, group, qs))
    yield (
        "calcJacobian_each",
        dense(
            jacobian_loop,
            partial(group.calcJacobian_each, qs, TIP),
            partial(cpp.jacobian, group, qs),
        ),
    )

    seed = np.zeros(group.numJoints())

    def inverse_loop() -> tuple[Matrix, NDArray[np.int64]]:
        result = np.empty((len(poses) * OPW_BRANCHES, group.numJoints()))
        bounds = np.zeros(len(poses) + 1, dtype=np.int64)
        end = 0
        for i, pose in enumerate(poses):
            rows = group.calcInvKin(KinGroupIKInput(Isometry3d(pose), BASE, TIP), seed)
            for row in rows:
                result[end] = row
                end += 1
            bounds[i + 1] = end
        return result[:end], bounds

    solve = partial(group.calcInvKin_each, poses, BASE, TIP, seed)
    native = partial(cpp.inverse, group, poses, seed)
    angles, offsets = solve()
    scalar, indices = inverse_loop()
    np.testing.assert_array_equal(offsets, indices)
    np.testing.assert_array_equal(angles, scalar)
    del scalar, indices
    _, direct, bounds = native()
    np.testing.assert_array_equal(offsets, bounds)
    np.testing.assert_array_equal(angles, direct)
    print(f"{len(angles):,} IK solutions for {len(poses):,} poses", flush=True)
    del angles, offsets, direct, bounds
    yield (
        "calcInvKin_each · one seed",
        (wall_time(inverse_loop), wall_time(solve), lambda: native()[0]),
    )

    fixed = Isometry3d(poses[0])
    points: PointsMetres = np.ascontiguousarray(poses[:, :3, 3])

    def point_loop() -> Matrix:
        result = np.empty_like(points)
        for i, point in enumerate(points):
            result[i] = fixed * point
        return result

    yield (
        "Isometry3d.apply_points",
        dense(point_loop, partial(fixed.apply_points, points), partial(cpp.points, fixed, points)),
    )
