"""Cast managers must separate a stationary active plane from a swept plane."""

import numpy as np
import pytest

from tesseract_robotics.collision import (
    ContactRequest,
    ContactResultMap,
    ContactTestType,
    ContinuousContactManager,
)
from tesseract_robotics.common import Isometry3d
from tesseract_robotics.geometry import Plane, Sphere
from tesseract_robotics.planning.collision import Metres

from ..contact_manager_backends import ContactManager

STATION = Metres(1.0)
RADIUS = Metres(0.125)


def _at(z: Metres) -> Isometry3d:
    pose = np.eye(4)
    pose[2, 3] = z
    return Isometry3d(pose)


def _touching(manager: ContactManager) -> bool:
    pairs = ContactResultMap()
    manager.contactTest(pairs, ContactRequest(ContactTestType.CLOSEST))
    return bool(pairs.flattenCopyResults())


def _scene(manager: ContinuousContactManager) -> None:
    origin = Isometry3d.Identity()
    assert manager.addCollisionObject("plane", 0, [Plane(0, 0, 1, 0)], [origin])
    assert manager.addCollisionObject("tool", 0, [Sphere(RADIUS)], [origin])
    manager.setActiveCollisionObjects(["plane", "tool"])
    manager.setDefaultCollisionMargin(0.0)


def test_stationary_active_plane(continuous_manager: ContinuousContactManager) -> None:
    manager = continuous_manager
    _scene(manager)
    pose = _at(STATION)
    manager.setCollisionObjectsTransformCast("plane", pose, pose)
    manager.setCollisionObjectsTransformCast("tool", pose, pose)
    assert _touching(manager)
    origin = Isometry3d.Identity()
    manager.setCollisionObjectsTransformCast({"plane": origin}, {"plane": origin})
    assert not _touching(manager)


@pytest.mark.parametrize("plane_first", [False, True])
def test_refused_plane_sweep_keeps_all_poses(
    continuous_manager: ContinuousContactManager, plane_first: bool
) -> None:
    manager = continuous_manager
    _scene(manager)
    origin = Isometry3d.Identity()
    tool = _at(STATION)
    manager.setCollisionObjectsTransformCast("tool", tool, tool)
    names = ("plane", "tool") if plane_first else ("tool", "plane")
    # Any motion of the plane is unsupported, even one representable step.
    moved = _at(Metres(float(np.nextafter(STATION, np.inf))))
    start = {name: _at(STATION) if name == "plane" else origin for name in names}
    end = {name: moved if name == "plane" else origin for name in names}
    with pytest.raises(RuntimeError, match="plane"):
        manager.setCollisionObjectsTransformCast(start, end)
    np.testing.assert_array_equal(manager.getCollisionObjectsTransform("tool").matrix, tool.matrix)
    np.testing.assert_array_equal(
        manager.getCollisionObjectsTransform("plane").matrix, origin.matrix
    )
    assert not _touching(manager)


def test_return_to_start_clears_previous_sweep(
    continuous_manager: ContinuousContactManager,
) -> None:
    manager = continuous_manager
    _scene(manager)
    start = _at(STATION)
    manager.setCollisionObjectsTransformCast("tool", start, _at(Metres(-STATION)))
    assert _touching(manager)
    manager.setCollisionObjectsTransform("tool", start)
    assert not _touching(manager)
