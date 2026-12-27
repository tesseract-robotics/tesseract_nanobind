"""Exercise the scalar benchmark consumers in ordinary CI without a benchmark fixture."""

import numpy as np
import pytest

from tesseract_robotics.examples import online_planning_scene
from tesseract_robotics.examples.car_seat_example import POSITIONS
from tesseract_robotics.examples.glass_upright_example import START_JOINTS_RAD as SWING_RAD
from tesseract_robotics.examples.pick_and_place_example import START_JOINTS_RAD as PICK_RAD
from tesseract_robotics.planning import PlanningResult, Robot, TaskComposer

from .benchmarks import planning_requests
from .benchmarks.planning_measurements import PlanningRound, SolveTotals
from .benchmarks.test_planning_benchmarks import EXAMPLES
from .planning_validity import CartesianGoal, JointGoal, assert_trajectory_valid

IIWA_START = {f"joint_a{i}": angle for i, angle in enumerate(SWING_RAD, start=1)}
PICK_START = {f"iiwa_joint_a{i}": angle for i, angle in enumerate(PICK_RAD, start=1)}
ABB_HOME = {f"joint_{i}": 0.0 for i in range(1, 7)}
ONLINE_HOME = dict(
    zip(
        ("gantry_axis_1", "gantry_axis_2", *ABB_HOME),
        online_planning_scene.START_JOINTS,
        strict=True,
    )
)
ONLINE_ITERATIONS = 5  # The example's default number of independent replans.


@pytest.fixture(scope="module")
def composer() -> TaskComposer:
    return TaskComposer.from_config(num_threads=2)


@pytest.mark.planning
@pytest.mark.parametrize(
    ("name", "expected", "solves"),
    [
        ("pick_and_place_example", PICK_START, 2),
        ("car_seat_example", POSITIONS["Home"], 2),
        ("online_planning_example", ONLINE_HOME, ONLINE_ITERATIONS),
        ("chain_example", ABB_HOME, 1),
        ("raster_example", ABB_HOME, 1),
        ("basic_cartesian_example", IIWA_START, 1),
        ("glass_upright_example", IIWA_START, 1),
        pytest.param("freespace_ompl_example", IIWA_START, 1, marks=pytest.mark.ompl),
        pytest.param("freespace_hybrid_example", IIWA_START, 1, marks=pytest.mark.ompl),
    ],
)
def test_example_checks_each_requested_start(
    name: str,
    expected: dict[str, float],
    solves: int,
    composer: TaskComposer,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    case = next(case for case in EXAMPLES if str(case) == name)
    phases = 0

    def check(
        scene: Robot,
        result: PlanningResult,
        goal: JointGoal | CartesianGoal | None,
        *,
        group: str,
        check_collision: bool,
        start: dict[str, float] | None,
    ) -> None:
        nonlocal phases, expected
        assert start == expected
        assert check_collision == (
            name not in {"pick_and_place_example", "car_seat_example"} or phases > 0
        )
        assert goal is not None
        if name == "online_planning_example":
            # The person moves between requests. A final-scene validation would fail this check.
            tick = round(phases * online_planning_scene.ticks_per_run() / ONLINE_ITERATIONS)
            np.testing.assert_array_equal(
                scene.env.getCurrentJointValues(online_planning_scene.HUMAN_JOINTS),
                online_planning_scene.human_joint_values(tick),
            )
        assert_trajectory_valid(
            scene, result, goal, group=group, check_collision=check_collision, start=expected
        )
        phases += 1
        if name == "car_seat_example":
            expected = POSITIONS["Pick1"]
        elif name == "pick_and_place_example":
            # This place request starts at the accepted pick pose, before the next solve.
            expected = result.trajectory[-1].as_dict()

    def run(round_: PlanningRound) -> None:
        with planning_requests.check_plans(composer, round_, pick_contact=case.pick_contact):
            case.run(composer=composer)

    monkeypatch.setattr(planning_requests, "assert_trajectory_valid", check)
    totals = SolveTotals()
    totals.measure(name, run)
    totals.require_valid()
    assert phases == totals.valid_plans == solves
    assert totals.unchecked == (
        {"solve 1: collision check omitted for intended pick contact"}
        if case.pick_contact
        else set()
    )
