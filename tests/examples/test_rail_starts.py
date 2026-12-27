"""Both rail examples request the first hard state at the lower travel limit."""

from collections.abc import Callable, Mapping

import pytest

from tesseract_robotics.environment import Environment
from tesseract_robotics.examples.car_seat_example import POSITIONS
from tesseract_robotics.examples.car_seat_example import run as car_seat_example
from tesseract_robotics.examples.lowlevel.car_seat_c_api_example import (
    run as car_seat_c_api_example,
)
from tesseract_robotics.examples.lowlevel.example_support import PipelineResult
from tesseract_robotics.examples.online_planning_example import run as online_planning_example
from tesseract_robotics.examples.online_planning_scene import START_JOINTS
from tesseract_robotics.planning import PlanningResult, Robot

pytestmark = pytest.mark.planning

# The same 0.1 mm endpoint budget as test_example_parity, measured on the rail itself.
START_TOL_M = 1e-4


def _check_start(result: PlanningResult | PipelineResult, joint: str, requested_m: float) -> None:
    assert result.successful, result.message
    assert requested_m == 0.0
    start = result.trajectory[0]
    actual_m = start.positions[start.joint_names.index(joint)]
    assert actual_m == pytest.approx(requested_m, rel=0, abs=START_TOL_M)


def _check_travel(robot: Robot, joint: str, travel_m: float) -> None:
    limits = robot.get_joint_limits("manipulator")[joint]
    assert (limits["lower"], limits["upper"]) == (0.0, travel_m)


@pytest.mark.parametrize(
    ("run", "scene_key"), [(car_seat_c_api_example, "env"), (car_seat_example, "pick_env")]
)
def test_car_seat_pick_starts_at_home(
    run: Callable[[], Mapping[str, object]], scene_key: str
) -> None:
    outcome = run()
    scene = outcome[scene_key]
    pick = outcome["pick_result"]
    assert isinstance(scene, Environment)
    assert isinstance(pick, PlanningResult | PipelineResult)
    robot = Robot.build(scene)
    _check_travel(robot, "carriage_rail", 5.0)
    _check_start(pick, "carriage_rail", POSITIONS["Home"]["carriage_rail"])


def test_online_replans_start_at_the_measured_gantry_position() -> None:
    outcome = online_planning_example()
    joint = "gantry_axis_1"
    _check_travel(outcome["robot"], joint, 6.2)
    requested_m = START_JOINTS[outcome["joint_names"].index(joint)]
    assert outcome["trajectories"]
    for result in outcome["trajectories"]:
        _check_start(result, joint, requested_m)
