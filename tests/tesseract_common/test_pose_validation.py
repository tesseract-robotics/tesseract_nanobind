"""A proper rotation is required wherever a matrix enters a pose (#598)."""

from collections.abc import Callable

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics.common import (
    EIGEN_DEFAULT_PREC,
    AngleAxisd,
    Isometry3d,
    NotRotationError,
    Quaterniond,
    determinant,
    nearest_rotation,
    orthonormality_residual,
)
from tesseract_robotics.planning.transforms import Pose


@pytest.mark.parametrize(
    ("axis", "value"),
    [(0, -1.0), (1, -1.0), (2, -1.0), (0, np.nan), (2, np.inf)],
    ids=["reflect_x", "reflect_y", "reflect_z", "nan", "inf"],
)
@pytest.mark.parametrize(
    "construct",
    [
        Isometry3d,
        Pose,
        lambda t: Pose.from_matrix_position(t[:3, :3], t[:3, 3]),
        lambda t: Quaterniond(t[:3, :3]),
        lambda t: AngleAxisd(t[:3, :3]),
    ],
    ids=["isometry", "pose", "matrix_position", "quaternion", "angle_axis"],
)
def test_improper_or_nonfinite_basis_is_rejected(
    axis: int, value: float, construct: Callable[[NDArray[np.float64]], object]
) -> None:
    transform = np.eye(4)
    transform[axis, axis] = value
    with pytest.raises(NotRotationError):
        construct(transform)


@pytest.mark.parametrize("axis", range(3))
@pytest.mark.parametrize("prepend", [False, True])
def test_refused_rotation_leaves_pose_unchanged(axis: int, prepend: bool) -> None:
    pose = Pose.from_xyz_rpy(0.1, 0.2, 0.3, 0.4, 0.5, 0.6)
    before = pose.matrix
    rotation = np.eye(3)
    rotation[axis, axis] = -1.0
    rotate = pose.prerotate if prepend else pose.rotate
    with pytest.raises(NotRotationError, match="determinant"):
        rotate(rotation)
    np.testing.assert_array_equal(pose.matrix, before)


@pytest.mark.parametrize("noise", [0.0, EIGEN_DEFAULT_PREC / 2, EIGEN_DEFAULT_PREC])
def test_half_turn_recovers_tool_offset(noise: float) -> None:
    transform = np.diag([-1.0, -1.0, 1.0, 1.0])
    transform[0, 1] = noise
    basis = transform[:3, :3]
    assert orthonormality_residual(basis) == noise
    np.testing.assert_array_equal(Isometry3d(transform).linear, basis)
    offset_m = np.array([0.1, 0.0, 0.0])
    # RᵀR can differ from I by EIGEN_DEFAULT_PREC on the 0.1 m lever arm.
    tolerance_m = EIGEN_DEFAULT_PREC * offset_m[0]
    for pose in (Pose(transform), Pose.from_matrix_position(basis, np.zeros(3))):
        point_m = pose * offset_m
        np.testing.assert_allclose(point_m, -offset_m, rtol=0, atol=tolerance_m)
        np.testing.assert_allclose(pose.inverse() * point_m, offset_m, rtol=0, atol=tolerance_m)


def test_determinant_sign_does_not_tighten_the_residual_bound() -> None:
    # Scaling by 1+d changes column squared norms by ~2d and the determinant by ~3d.
    basis = np.eye(3) * (1.0 + 0.4 * EIGEN_DEFAULT_PREC)
    assert orthonormality_residual(basis) <= EIGEN_DEFAULT_PREC < determinant(basis) - 1.0
    Quaterniond(basis)


def test_projection_is_explicit() -> None:
    reflection = np.diag([-1.0, 1.0, 1.0])
    assert orthonormality_residual(reflection) == 0.0
    assert determinant(reflection) == -1.0
    projected = nearest_rotation(reflection)
    assert determinant(projected) > 0.0
    Quaterniond(projected)
    with pytest.raises(NotRotationError):
        Quaterniond(reflection)
