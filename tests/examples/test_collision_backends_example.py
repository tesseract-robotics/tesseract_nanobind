"""collision_backends_example plans one problem on each collision backend (#481).

The expectations come from the example's own `BACKENDS` table, so the test names no manager.
"""

import importlib

import numpy as np
import pytest

from ..planning_validity import JointGoal, assert_trajectory_valid

EXAMPLE = importlib.import_module("tesseract_robotics.examples.collision_backends_example")


@pytest.fixture(scope="module")
def outcome():
    return EXAMPLE.run()


@pytest.mark.planning
def test_each_backend_plans_on_its_own_managers(outcome):
    _, default_continuous = EXAMPLE.BACKENDS[EXAMPLE.REFERENCE_BACKEND]
    for backend, (discrete, continuous) in EXAMPLE.BACKENDS.items():
        # A backend without a continuous manager leaves the default one active.
        assert outcome["active"][backend] == (discrete, continuous or default_continuous)
        robot = outcome["robots"][backend]
        assert robot.env.getDiscreteContactManager().getName() == discrete


@pytest.mark.planning
def test_each_backends_plan_is_a_valid_trajectory(outcome):
    """Valid as judged on the robot it was planned on, so by that backend's active managers."""
    goal = JointGoal(np.array(EXAMPLE.END_JOINTS_RAD))
    assert set(outcome["results"]) == set(EXAMPLE.BACKENDS)
    for backend, result in outcome["results"].items():
        assert_trajectory_valid(outcome["robots"][backend], result, goal, group=EXAMPLE.GROUP)


@pytest.mark.planning
def test_every_backend_clears_every_path(outcome):
    managers = [name for pair in EXAMPLE.BACKENDS.values() for name in pair if name is not None]
    assert set(outcome["collides"]) == {
        (backend, manager) for backend in EXAMPLE.BACKENDS for manager in managers
    }
    hits = [key for key, collides in outcome["collides"].items() if collides]
    assert not hits


@pytest.mark.planning
def test_paths_are_compared_with_the_reference_backend(outcome):
    reference = outcome["paths"][EXAMPLE.REFERENCE_BACKEND]
    assert outcome["difference_rad"][EXAMPLE.REFERENCE_BACKEND] == 0.0
    for backend, path in outcome["paths"].items():
        assert path.shape == reference.shape
        assert outcome["difference_rad"][backend] == np.abs(path - reference).max()
