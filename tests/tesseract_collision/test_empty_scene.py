"""Empty collision scenes differ from checking current poses without updates (#615)."""

import subprocess
import sys

import numpy as np
import pytest
from numpy.typing import NDArray

from tesseract_robotics import collision as c
from tesseract_robotics.common import Isometry3d, NotRotationError, Translation3d
from tesseract_robotics.geometry import Sphere

from ..contact_manager_backends import (
    BACKENDS_YAML,
    CONTINUOUS_MANAGERS,
    DISCRETE_MANAGERS,
    ContactManager,
)

type Samples = NDArray[np.float64]
type Batch = tuple[c.ContactArrays, NDArray[np.int64]]


@pytest.mark.parametrize(
    ("name", "operation"),
    [
        (name, operation)
        for managers, operations in (
            (DISCRETE_MANAGERS, ("scalar", "discrete", "persistent")),
            (CONTINUOUS_MANAGERS, ("scalar", "sweep")),
        )
        for name in managers
        for operation in operations
    ],
)
def test_empty_query_exits_cleanly(name: str, operation: str) -> None:
    """Run each crashing entry point in a fresh interpreter, independent of fixture order."""
    kind = "Discrete" if name in DISCRETE_MANAGERS else "Continuous"
    script = f"""
import numpy as np
from tesseract_robotics import collision as c
from tesseract_robotics.common import GeneralResourceLocator

factory = c.ContactManagersPluginFactory({BACKENDS_YAML!r}, GeneralResourceLocator())
manager = factory.create{kind}ContactManager({name!r})
assert manager.getCollisionObjects() == []
poses = np.empty((1, 0, 4, 4))
request = c.ContactRequest()
if {operation!r} == "scalar":
    results = c.ContactResultMap()
    manager.contactTest(results, request)
    assert results.empty()
else:
    if {operation!r} == "persistent":
        rows, offsets = c.ContactTestEach(manager, threads=1).run([], poses, request)
    elif {operation!r} == "sweep":
        rows, offsets = manager.contactTest_each([], poses, poses, request)
    else:
        rows, offsets = manager.contactTest_each([], poses, request)
    np.testing.assert_array_equal(offsets, [0, 0])
    assert rows.distance.size == 0
"""
    proc = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True)
    assert proc.returncode == 0, f"exit {proc.returncode}: {proc.stderr}"


def _query(manager: ContactManager, ids: list[str], poses: Samples, *, threads: int = 2) -> Batch:
    if isinstance(manager, c.DiscreteContactManager):
        return manager.contactTest_each(ids, poses, c.ContactRequest(), threads=threads, full=True)
    return manager.contactTest_each(ids, poses, poses, c.ContactRequest(), threads=threads)


def _assert_empty(result: Batch, samples: int) -> None:
    rows, offsets = result
    assert offsets.dtype == np.int64
    np.testing.assert_array_equal(offsets, np.zeros(samples + 1, dtype=np.int64))
    assert rows.links == ()
    assert rows.link_index.shape == (0, 2)
    assert rows.distance.shape == (0,)
    assert rows.cc_transform.shape == (0, 2, 4, 4)


def test_empty_manager_emits_no_contacts(contact_manager: ContactManager) -> None:
    assert contact_manager.getCollisionObjects() == []
    results = c.ContactResultMap()
    contact_manager.contactTest(results, c.ContactRequest())
    assert results.empty()
    # Scalar contactTest appends to a caller-owned map. Prior contacts must survive.
    prior = c.ContactResult()
    prior.link_ids = ["old_a", "old_b"]
    results.addContactResult(("old_a", "old_b"), prior)
    contact_manager.contactTest(results, c.ContactRequest())
    assert results.count() == 1
    for samples in (0, 1, c.ContactTestEach.inline_below + 1):
        poses = np.empty((samples, 0, 4, 4))
        _assert_empty(_query(contact_manager, [], poses), samples)


def test_empty_manager_still_validates_requests(contact_manager: ContactManager) -> None:
    assert issubclass(c.UnregisteredCollisionObjectError, KeyError)
    poses = np.eye(4).reshape(1, 1, 4, 4)
    with pytest.raises(c.ThreadCountError):
        _query(contact_manager, [], poses[:, :0], threads=0)
    with pytest.raises(c.TransformCountMismatchError):
        _query(contact_manager, [], poses)
    if isinstance(contact_manager, c.ContinuousContactManager):
        with pytest.raises(c.TransformCountMismatchError):
            contact_manager.contactTest_each([], poses[:, :0], poses[:0, :0], c.ContactRequest())
    bad = poses.copy()
    bad[0, 0, 0, 0] = 2.0
    with pytest.raises(NotRotationError):
        _query(contact_manager, ["tool"], bad)
    for updates in (poses, poses[:0]):
        with pytest.raises(c.UnregisteredCollisionObjectError, match="tool"):
            _query(contact_manager, ["tool"], updates)


def test_handle_tracks_removal_and_repopulation(
    discrete_manager: c.DiscreteContactManager,
) -> None:
    handle = c.ContactTestEach(discrete_manager, threads=2)
    request = c.ContactRequest()
    poses = np.empty((1, 0, 4, 4))
    _assert_empty(handle.run([], poses[:0], request), 0)
    _assert_empty(handle.run([], poses, request), 1)
    with pytest.raises(c.TransformCountMismatchError):
        handle.run(["tool"], poses, request)
    update = np.eye(4).reshape(1, 1, 4, 4)
    scaled = update.copy()
    scaled[0, 0, 0, 0] = 2.0
    with pytest.raises(NotRotationError):
        handle.run(["tool"], scaled, request)
    with pytest.raises(c.UnregisteredCollisionObjectError, match="tool"):
        handle.run(["tool"], update, request)

    radius_m = 0.1
    for _ in range(2):
        for name in ("tool", "part"):
            assert discrete_manager.addCollisionObject(name, 0, [Sphere(radius_m)], [Isometry3d()])
        discrete_manager.setActiveCollisionObjects(["tool"])
        discrete_manager.setCollisionObjectsTransform(
            "tool", Isometry3d(Translation3d(radius_m, 0.0, 0.0))
        )
        # With no updates a populated scene still checks its current, overlapping poses.
        rows, offsets = handle.run([], poses, request)
        assert len(rows.distance) > 0
        np.testing.assert_array_equal(offsets, [0, len(rows.distance)])
        # A populated manager ignores an unknown update and still tests the registered pair.
        for run in (discrete_manager.contactTest_each, handle.run):
            _, implicit = run(["untracked"], update, request)
            np.testing.assert_array_equal(implicit, offsets)
        assert discrete_manager.removeCollisionObjects(["tool", "part"])
        _assert_empty(handle.run([], poses, request), 1)
