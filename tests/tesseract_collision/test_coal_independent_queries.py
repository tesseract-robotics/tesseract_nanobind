"""A repeated row in a discrete Coal batch starts like a fresh scalar query (#567)."""

import numpy as np
import pytest

from tesseract_robotics.collision import ContactRequest, ContactTestEach, ContactTestType

from ..contact_manager_backends import COAL_DISCRETE_BVH, create_manager
from .test_contact_test_each import (
    CONFIGS,
    FIELDS_EXACT,
    FIELDS_FLOAT,
    MOVING,
    _configurations,
    _loop,
    _names,
    _scene,
)


@pytest.mark.parametrize("workers", [1, 4])
@pytest.mark.parametrize("move", [True, False], ids=["repeated", "empty-update"])
def test_fresh_witness_across_rows_and_calls(contact_manager_factory, workers, move):
    scene = _scene(create_manager(contact_manager_factory, COAL_DISCRETE_BVH))
    # Row 2 puts two rotated boxes in penetration. A warm start changes their witness.
    pose = _configurations(CONFIGS)[2:3]
    request = ContactRequest(ContactTestType.ALL)
    ids = list(MOVING)
    if not move:
        scene.setCollisionObjectsTransform(ids, pose[0])
        assert scene.disableCollisionObject("mover_b")
        ids = []
        pose = pose[:, :0]

    before = [scene.getCollisionObjectsTransform(name).matrix.copy() for name in MOVING]
    fresh = _loop(scene.clone(), ids, pose, request)[0]
    assert ("fixed_0", "mover_a") in fresh["pairs"]
    assert (("fixed_3", "mover_b") in fresh["pairs"]) == move

    def check(batch, count):
        rows, offsets = batch
        np.testing.assert_array_equal(offsets, np.arange(count + 1) * len(fresh["pairs"]))
        assert _names(rows, slice(None)) == fresh["pairs"] * count
        for field in (*FIELDS_FLOAT, *FIELDS_EXACT, "transform"):
            np.testing.assert_array_equal(
                getattr(rows, field), np.concatenate([fresh[field]] * count)
            )

    poses = np.repeat(pose, CONFIGS, axis=0)
    check(scene.contactTest_each(ids, poses, request, threads=workers, full=True), CONFIGS)
    handle = ContactTestEach(scene, threads=workers)
    for batch in (pose, pose, poses, poses):
        check(handle.run(ids, batch, request, full=True), len(batch))
    assert handle._stats()["clones_built"] == workers
    assert scene.isCollisionObjectEnabled("mover_b") == move
    for name, original in zip(MOVING, before, strict=True):
        np.testing.assert_array_equal(scene.getCollisionObjectsTransform(name).matrix, original)
