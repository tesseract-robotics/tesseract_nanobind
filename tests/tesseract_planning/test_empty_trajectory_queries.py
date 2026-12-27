"""A link can move without any registered collision shapes (#585, #615)."""

import subprocess
import sys

import numpy as np
import pytest

from tesseract_robotics.collision import (
    CollisionCheckConfig,
    CollisionEvaluatorType,
    ContactRequest,
    ContinuousContactManager,
)
from tesseract_robotics.environment import (
    Environment,
    checkTrajectory,
    checkTrajectorySegment,
    checkTrajectoryState,
)
from tesseract_robotics.planning import Robot
from tesseract_robotics.planning.collision import Metres
from tesseract_robotics.planning.composer import TrajectoryPoint
from tesseract_robotics.planning.errors import NonFiniteJointValueError
from tesseract_robotics.planning.path_contacts import PathContactReport, Radians

from ..contact_manager_backends import activate_manager
from .test_empty_contact_scene import EMPTY_SLIDE
from .test_robot_contacts import LOCATOR, SPHERES_SRDF


def _check_path(robot: Robot, name: str) -> None:
    def cast(*positions: float) -> PathContactReport:
        return robot.contacts_along(
            [TrajectoryPoint(["slide"], np.array([q])) for q in positions],
            max_revolute_step=Radians(0.1),
            max_prismatic_step=Metres(0.25),
            margin=Metres(0.0),
        )

    report = cast(0.0, 0.5, 0.5, -0.25)
    assert report.manager == name
    # Two quarter-metre casts, one stationary cast, then three in reverse.
    assert report.subdivisions == (2, 1, 3)
    assert report.contacts == ()
    with pytest.raises(NonFiniteJointValueError, match="positions"):
        cast(0.0, 0.5, np.nan)
    assert robot.get_state()["slide"] == 0.0


def _check_empty_scene(name: str) -> None:
    env = Environment()
    assert env.init(EMPTY_SLIDE, SPHERES_SRDF, LOCATOR)
    manager = activate_manager(env, name)
    assert manager.getCollisionObjects() == []
    manager.setActiveCollisionObjects(env.getActiveLinkIds())
    start = env.getState().link_transforms
    request = ContactRequest()
    config = CollisionCheckConfig()
    path = [[0.0], [0.5], [-0.25]]
    if isinstance(manager, ContinuousContactManager):
        _check_path(Robot(env, LOCATOR), name)
        end = env.getState({"slide": 0.5}).link_transforms
        with pytest.raises(KeyError, match="state1 .*carriage"):
            checkTrajectorySegment(manager, start, {}, request)
        assert checkTrajectorySegment(manager, start, end, request).empty()
        config.type = CollisionEvaluatorType.CONTINUOUS
        expected_maps = len(path) - 1
    else:
        config.type = CollisionEvaluatorType.DISCRETE
        expected_maps = len(path)

    with pytest.raises(KeyError, match="state .*carriage"):
        checkTrajectoryState(manager, {}, request)
    assert checkTrajectoryState(manager, start, request).empty()
    group = env.getJointGroup("slider", ["slide"])
    for summary, maps in (
        checkTrajectory(manager, env.getStateSolver(), ["slide"], path, config),
        checkTrajectory(manager, group, path, config),
    ):
        assert summary.numSteps() == len(path)
        assert list(summary.joint_ids) == list(group.getJointIds())
        assert summary.numContacts() == 0
        assert len(maps) == expected_maps
        assert all(result.empty() for result in maps)


def test_empty_trajectory_queries(manager_name: str) -> None:
    """Contain native faults in a fresh interpreter per backend."""
    proc = subprocess.run(
        [sys.executable, "-m", __name__, manager_name], capture_output=True, text=True
    )
    assert proc.returncode == 0, f"{manager_name} exited {proc.returncode}: {proc.stderr}"


if __name__ == "__main__":
    _check_empty_scene(sys.argv[1])
