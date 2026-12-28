"""Array operations on a single rigid transform, a pose stack and XYZ rows."""

from collections.abc import Iterator
from functools import partial

import _batch_cpp as cpp
import numpy as np

from tesseract_robotics.common import (
    Isometry3d,
    apply_directions_each,
    determinant,
    norm_each,
    orthonormality_residual,
    orthonormality_residual_each,
    rotation_determinant_each,
)

from .timing import Case, PoseStack, dense, wall_time

# Three squared components, two sums and a square root in different Eigen and NumPy orders.
NORM_RTOL = 8 * np.finfo(np.float64).eps


def transforms(poses: PoseStack) -> Iterator[Case]:
    """Use the ABB tool translations as a contiguous cloud of non-unit XYZ vectors."""
    vectors = np.ascontiguousarray(poses[:, :3, 3])
    fixed = Isometry3d(poses[0])
    rotation = Isometry3d(fixed)
    rotation.pretranslate(-fixed.translation)

    yield (
        "Isometry3d.apply_points",
        dense(
            lambda: [fixed * point for point in vectors],
            partial(fixed.apply_points, vectors),
            partial(cpp.points, fixed, vectors),
        ),
    )
    yield (
        "Isometry3d.apply_directions",
        dense(
            lambda: [rotation * v for v in vectors],
            partial(fixed.apply_directions, vectors),
            partial(cpp.directions, fixed, vectors),
        ),
    )
    yield (
        "Isometry3d.compose_each",
        dense(
            lambda: [(fixed * Isometry3d(t)).matrix for t in poses],
            partial(fixed.compose_each, poses),
            partial(cpp.compose, fixed, poses),
        ),
    )
    yield (
        "Isometry3d.precompose_each",
        dense(
            lambda: [(Isometry3d(t) * fixed).matrix for t in poses],
            partial(fixed.precompose_each, poses),
            partial(cpp.precompose, fixed, poses),
        ),
    )
    yield (
        "apply_directions_each",
        dense(
            lambda: [
                Isometry3d(t).apply_directions(vectors[i : i + 1])[0] for i, t in enumerate(poses)
            ],
            partial(apply_directions_each, poses, vectors),
            partial(cpp.directions_each, poses, vectors),
        ),
    )
    yield (
        "orthonormality_residual_each",
        dense(
            lambda: [orthonormality_residual(t[:3, :3]) for t in poses],
            partial(orthonormality_residual_each, poses),
            partial(cpp.residual, poses),
        ),
    )
    yield (
        "rotation_determinant_each",
        dense(
            lambda: [determinant(t[:3, :3]) for t in poses],
            partial(rotation_determinant_each, poses),
            partial(cpp.determinant, poses),
        ),
    )

    def lengths() -> list[float]:
        return [float(np.linalg.norm(v)) for v in vectors]

    np.testing.assert_allclose(norm_each(vectors), lengths(), atol=0, rtol=NORM_RTOL)
    np.testing.assert_array_equal(norm_each(vectors), cpp.norm(vectors)[1])
    yield (
        "norm_each",
        (wall_time(lengths), wall_time(partial(norm_each, vectors)), lambda: cpp.norm(vectors)[0]),
    )
