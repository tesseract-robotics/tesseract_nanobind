"""Cross the batch and connected-motion APIs with the same two clear states."""

from math import ceil

import numpy as np
import pytest

from tesseract_robotics.planning.collision import Metres
from tesseract_robotics.planning.composer import TrajectoryPoint
from tesseract_robotics.planning.path_contacts import Radians
from tests.contact_manager_backends import activate_manager
from tests.tesseract_environment.test_revolute_arc import (
    COARSE_STEP,
    DISTANCE_TOL,
    FINE_STEP,
    HALF_SWING,
    _arm,
)


def test_same_two_rows_answer_different_questions(continuous_manager_name: str) -> None:
    overlap = Metres(0.0005)
    robot = _arm(Metres(1.0), Metres(-overlap))
    activate_manager(robot.env, continuous_manager_name)
    names = ["pivot"]
    rows = np.array([[-HALF_SWING], [HALF_SWING]])
    original = rows.copy()
    samples = [TrajectoryPoint(names, row) for row in rows]
    assert robot.contacts_each(rows, joint_names=names) == ((), ())

    coarse = robot.contacts_along(
        samples,
        max_revolute_step=Radians(COARSE_STEP),
        max_prismatic_step=Metres(0.01),
        margin=Metres(0.0),
    )
    assert coarse.manager == continuous_manager_name
    assert coarse.subdivisions == (1,)
    assert coarse.contacts == ()

    fine = robot.contacts_along(
        samples,
        max_revolute_step=Radians(FINE_STEP),
        max_prismatic_step=Metres(0.01),
        margin=Metres(0.0),
    )
    count = ceil(2 * HALF_SWING / FINE_STEP)
    assert fine.subdivisions == (count,)
    assert fine.contacts
    deepest = min(fine.contacts, key=lambda hit: hit.contact.distance)
    assert (deepest.contact.link_a, deepest.contact.link_b) == ("ball", "stop")
    assert deepest.segment == 0
    assert deepest.begin <= 0.5 <= deepest.end
    assert deepest.contact.distance == pytest.approx(-overlap, rel=0, abs=DISTANCE_TOL)
    np.testing.assert_array_equal(rows, original)
