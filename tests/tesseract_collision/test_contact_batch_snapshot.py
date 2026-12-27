"""A reentrant contact validator cannot substitute poses after batch validation."""

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics import collision
from tests.test_pose_stack_consumers import RADIUS_M, _add_probe


def _mutating_request(poses: NDArray[np.float64]) -> collision.ContactRequest:
    class MoveSecondProbe(collision.ContactResultValidator):
        def __call__(self, result: collision.ContactResult) -> bool:
            # Serial row zero reenters Python before row one reaches the manager.
            poses[1, 0, 0, 0] = -1.0
            poses[1, 0, 0, 3] = 4 * RADIUS_M
            return True

    request = collision.ContactRequest(collision.ContactTestType.FIRST)
    request.is_valid = MoveSecondProbe()
    return request


@pytest.mark.parametrize("persistent", [False, True])
def test_validator_cannot_replace_discrete_pose(
    discrete_manager: collision.DiscreteContactManager, persistent: bool
) -> None:
    _add_probe(discrete_manager)
    poses = np.tile(np.eye(4), (2, 1, 1, 1))
    poses[:, 0, 0, 3] = RADIUS_M
    request = _mutating_request(poses)
    if persistent:
        handle = collision.ContactTestEach(discrete_manager, threads=1)
        _, offsets = handle.run(["probe"], poses, request)
    else:
        _, offsets = discrete_manager.contactTest_each(["probe"], poses, request, threads=1)
    assert poses[1, 0, 0, 0] == -1.0
    np.testing.assert_array_equal(offsets, [0, 1, 2])


@pytest.mark.parametrize("mutate_start", [False, True])
def test_validator_cannot_replace_sweep_endpoint(
    continuous_manager: collision.ContinuousContactManager, mutate_start: bool
) -> None:
    _add_probe(continuous_manager)
    inside = np.tile(np.eye(4), (2, 1, 1, 1))
    inside[:, 0, 0, 3] = RADIUS_M
    outside = inside.copy()
    outside[:, 0, 0, 3] = 3 * RADIUS_M
    starts, ends = (inside, outside) if mutate_start else (outside, inside)
    _, offsets = continuous_manager.contactTest_each(
        ["probe"], starts, ends, _mutating_request(inside), threads=1
    )
    assert inside[1, 0, 0, 0] == -1.0
    np.testing.assert_array_equal(offsets, [0, 1, 2])
