"""scripts/ompl_cost_distribution.py: the threshold rule, its acceptance checks and the pricer (#362).

The rule and acceptance tests run on canned rows and plan nothing; each acceptance is shown able to
fail. `test_threshold_is_strict` and `test_path_cost_matches_cpp` plan. The latter's bracket rests on
a seeded stream: one planner reproduces on a seed. Where the seed would not reach the planner
(`example.OMPL_SEED_REACHES_PLANNER` false, #103), its three children would plan three different first
paths: there only each child's own price sanity runs, and the paired batches X and V1 refuse to run.
"""

import json
import math
import sys
from pathlib import Path

import pytest

from tesseract_robotics.motion_planners_ompl import (
    Cost,
    OMPLMotionPlanner,
    RRTConnectConfigurator,
)
from tests.tesseract_motion_planners.ompl_helpers import (
    OMPL_NAMESPACE,
    PLANNER_RANGE,
    UNREACHABLE_MAX_SOLUTIONS,
    _request,
    sphere_scene,
)

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts"))

import ompl_cost_distribution as dist  # noqa: E402

pytestmark = pytest.mark.ompl

example = dist.example

OBJECTIVE_SATISFIED = ["OBJECTIVE_SATISFIED"]
TIME_LIMIT = ["TIME_LIMIT"]
FIRST_SOLUTION = ["FIRST_SOLUTION"]
# rad: a canned threshold; every canned cost below is placed against it
T = 3.5
# rad: a cost apart from `T`, on either side of it
COST_OFFSET = 0.1
BELOW_T = T - COST_OFFSET
ABOVE_T = T + COST_OFFSET
FIRST_DIGEST = "first-path"
OTHER_DIGEST = "another-path"
SEEDS = (1, 2, 3)
CHILD_EXIT_CODE = 3
CHILD_STDERR = "planning failed in the child"
CHILD_STDOUT = "printed before the hang"
# s: longer than `CHILD_TIMEOUT_S`, so only the bound can end the child.
CHILD_HANG_SLEEP_S = 600
# s: 10 x interpreter startup (0.25 to 0.5 s here); the canned child prints right after it.
CHILD_TIMEOUT_S = 5
# s: the strictness check's solve; it ends at the first solution, this only bounds a failure.
STRICTNESS_PLANNING_TIME_S = 30.0
# The cross-check's seed: any seed works, the check pairs each threshold run with its own first path.
CROSS_CHECK_SEED = 1


def _row(**fields) -> dist.CostRow:
    values = {
        "batch": "F2",
        "seed": 1,
        "planners": 2,
        "mode": dist.FIRST_MODE,
        "threshold": math.inf,
        "clearance_distance_m": example.CLEARANCE_DISTANCE_M,
        "reason": FIRST_SOLUTION,
        "ompl_s": 1.0,
        "price_s": 1.0,
        "length_rad": 3.0,
        "motions": 300,
        "mean_clearance_m": 0.05,
        "min_clearance_m": 0.001,
        "saturated_share": 0.1,
        "non_cube_share": 0.0,
        "cost": 3.0,
        "path_digest": FIRST_DIGEST,
        "build": "test",
    }
    values.update(fields)
    return dist.CostRow(**values)


# --- the rule -----------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("costs", "threshold"),
    [
        # B2's measured maximum, seed 7.
        ((3.2, 3.4814550117520278, 3.0), 3.482),
        # A maximum on the 3-decimal grid: T must be strictly above it.
        ((3.0, 3.481), 3.482),
        ((1.2, 2.0001), 2.001),
        # Just under a grid value: that grid value, not the next.
        ((math.nextafter(2.5, 0.0),), 2.5),
    ],
)
def test_cost_distribution_threshold_is_the_smallest_3_decimal_value_above_max_b2(costs, threshold):
    assert dist.derive_threshold(costs) == threshold
    assert threshold > max(costs)


@pytest.mark.parametrize("costs", [(), (3.0, math.nan), (3.0, math.inf)])
def test_cost_distribution_rule_refuses_an_empty_or_non_finite_sample(costs):
    with pytest.raises(dist.ThresholdRuleError):
        dist.derive_threshold(costs)


# --- A1: the pricer is the C++ cost -------------------------------------------------------------


def _cross_check_rows(above=None, below=None):
    first = [_row(batch="X", planners=1, seed=s, cost=T) for s in SEEDS]
    above_rows = [
        _row(
            batch="X",
            planners=1,
            seed=s,
            mode=dist.THRESHOLD_MODE,
            threshold=T * (1 + dist.PRICE_CHECK_RELATIVE),
            **{
                "reason": OBJECTIVE_SATISFIED,
                "path_digest": FIRST_DIGEST,
                "cost": T,
                **(above or {}),
            },
        )
        for s in SEEDS
    ]
    below_rows = [
        _row(
            batch="X",
            planners=1,
            seed=s,
            mode=dist.THRESHOLD_MODE,
            threshold=T * (1 - dist.PRICE_CHECK_RELATIVE),
            **{
                "reason": OBJECTIVE_SATISFIED,
                "path_digest": OTHER_DIGEST,
                "cost": BELOW_T,
                **(below or {}),
            },
        )
        for s in SEEDS
    ]
    return first, above_rows + below_rows


def test_cost_distribution_a1_passes_when_the_flip_brackets_the_price():
    dist.check_price_cross_check(*_cross_check_rows())


def test_cost_distribution_a1_passes_a_below_run_that_ran_out_of_time_on_the_first_path():
    dist.check_price_cross_check(
        *_cross_check_rows(below={"reason": TIME_LIMIT, "path_digest": FIRST_DIGEST})
    )


@pytest.mark.parametrize(
    ("above", "below"),
    [
        ({"reason": TIME_LIMIT}, None),
        ({"path_digest": OTHER_DIGEST}, None),
        (None, {"path_digest": FIRST_DIGEST}),
    ],
    ids=["above-not-satisfied", "above-another-path", "below-satisfied-on-the-first-path"],
)
def test_cost_distribution_a1_fails_when_the_flip_disagrees_with_the_price(above, below):
    with pytest.raises(dist.PriceCrossCheckError):
        dist.check_price_cross_check(*_cross_check_rows(above, below))


@pytest.mark.parametrize("dropped", ["above", "below"])
def test_cost_distribution_a1_fails_when_a_seed_lacks_a_side(dropped):
    first, threshold_rows = _cross_check_rows()
    kept = [
        row
        for row in threshold_rows
        if not (row.seed == SEEDS[0] and (row.threshold > T) == (dropped == "above"))
    ]
    with pytest.raises(dist.PriceCrossCheckError, match=f"seed {SEEDS[0]}"):
        dist.check_price_cross_check(first, kept)


# --- A2: the term reorders paths ----------------------------------------------------------------


def test_cost_distribution_a2_passes_when_cost_reorders_two_paths():
    rows = [_row(length_rad=3.0, cost=2.9), _row(length_rad=3.1, cost=2.8)]
    dist.check_order_differs(rows)


def test_cost_distribution_a2_fails_when_cost_orders_as_length():
    rows = [_row(length_rad=3.0 + i / 10, cost=2.0 + i / 10) for i in range(5)]
    with pytest.raises(dist.ThresholdRuleError, match="A2"):
        dist.check_order_differs(rows)


# --- A3: every cost positive --------------------------------------------------------------------


def test_cost_distribution_a3_passes_positive_costs():
    dist.check_costs_positive([_row(cost=0.1), _row(cost=3.0)])


@pytest.mark.parametrize("cost", [0.0, -0.1])
def test_cost_distribution_a3_fails_on_a_cost_at_or_below_zero(cost):
    with pytest.raises(dist.ThresholdRuleError, match="A3"):
        dist.check_costs_positive([_row(cost=3.0), _row(cost=cost)])


# --- A4: the cap reaches the threshold ----------------------------------------------------------


def test_cost_distribution_a4_passes_when_every_b2_cost_is_below_the_threshold():
    dist.check_reach([_row(cost=BELOW_T), _row(cost=BELOW_T)], T)


@pytest.mark.parametrize("b2", [T, ABOVE_T], ids=["at", "above"])
def test_cost_distribution_a4_fails_when_a_b2_cost_is_not_below_the_threshold(b2):
    with pytest.raises(dist.ThresholdRuleError, match="A4"):
        dist.check_reach([_row(cost=BELOW_T), _row(cost=b2)], T)


# --- A5: every validation run meets it ----------------------------------------------------------


def _validation(n=len(SEEDS), **fields):
    return [
        _row(batch="V", seed=s, mode=dist.THRESHOLD_MODE, reason=OBJECTIVE_SATISFIED, **fields)
        for s in range(1, n + 1)
    ]


def test_cost_distribution_a5_passes_when_every_run_meets_the_threshold():
    dist.check_validation(_validation(), expected_runs=len(SEEDS))


def test_cost_distribution_a5_fails_on_one_run_that_did_not():
    rows = _validation()
    rows[1] = _row(batch="V", seed=2, mode=dist.THRESHOLD_MODE, reason=TIME_LIMIT)
    with pytest.raises(dist.ThresholdRuleError, match="A5"):
        dist.check_validation(rows, expected_runs=len(SEEDS))


def test_cost_distribution_a5_fails_on_a_missing_run():
    with pytest.raises(dist.ThresholdRuleError, match="A5"):
        dist.check_validation(_validation(n=len(SEEDS) - 1), expected_runs=len(SEEDS))


# --- A6: the loop is shown improving ------------------------------------------------------------


def _improvement(first_cost=ABOVE_T, threshold_cost=BELOW_T, digest=OTHER_DIGEST):
    first = [_row(batch="F1", planners=1, seed=s, cost=BELOW_T) for s in SEEDS]
    first[1] = _row(batch="F1", planners=1, seed=SEEDS[1], cost=first_cost)
    v1 = [
        _row(
            batch="V1",
            planners=1,
            seed=s,
            mode=dist.THRESHOLD_MODE,
            reason=OBJECTIVE_SATISFIED,
            cost=BELOW_T,
        )
        for s in SEEDS
    ]
    v1[1] = _row(
        batch="V1",
        planners=1,
        seed=SEEDS[1],
        mode=dist.THRESHOLD_MODE,
        reason=OBJECTIVE_SATISFIED,
        cost=threshold_cost,
        path_digest=digest,
    )
    return v1, first


def test_cost_distribution_a6_passes_on_a_seed_that_improved():
    assert dist.check_improvement(*_improvement(), T) == [SEEDS[1]]


def test_cost_distribution_a6_counts_a_first_path_at_the_threshold_as_a_miss():
    assert dist.check_improvement(*_improvement(first_cost=T), T) == [SEEDS[1]]


@pytest.mark.parametrize(
    "fields",
    [
        {"first_cost": BELOW_T},
        {"digest": FIRST_DIGEST},
        {"threshold_cost": T},
        {"threshold_cost": ABOVE_T},
    ],
    ids=["no-first-path-misses", "same-path", "threshold-cost-at", "threshold-cost-above"],
)
def test_cost_distribution_a6_fails_when_no_seed_shows_improvement(fields):
    with pytest.raises(dist.ThresholdRuleError, match="A6"):
        dist.check_improvement(*_improvement(**fields), T)


def test_cost_distribution_a6_fails_on_a_seed_without_a_first_path():
    v1, first = _improvement()
    with pytest.raises(dist.ThresholdRuleError, match="A6"):
        dist.check_improvement(v1, first[:1], T)


# --- paired batches, where the seed cannot reach the planner (#103) ----------------------------


def _no_child(spec):
    raise AssertionError(f"a paired batch started a child off the seed gate: {spec}")


@pytest.mark.parametrize("name", sorted(dist.PAIRED_BATCHES))
def test_a_paired_batch_refuses_to_run_where_the_seed_cannot_reach_the_planner(
    monkeypatch, tmp_path, name
):
    """X and V1 compare two processes on one seed; unpaired they would write unrelated rows."""
    monkeypatch.setattr(dist.example, "OMPL_SEED_REACHES_PLANNER", False)
    monkeypatch.setattr(dist, "run_in_subprocess", _no_child)
    with pytest.raises(dist.UnpairedSeedError, match=name):
        dist.run_batch(name, tmp_path)
    assert not list(tmp_path.iterdir())


def test_a6_refuses_to_compare_v1_with_f1_where_the_seed_cannot_reach_the_planner(monkeypatch):
    monkeypatch.setattr(dist.example, "OMPL_SEED_REACHES_PLANNER", False)
    with pytest.raises(dist.UnpairedSeedError, match="A6"):
        dist.check_improvement(*_improvement(), T)


# --- the child's own price sanity ----------------------------------------------------------------


def _price(**fields) -> dist.PathPrice:
    values = {
        "length_rad": 3.0,
        "motions": 299,
        "mean_clearance_m": 0.05,
        "min_clearance_m": 0.001,
        "saturated_share": 0.1,
        "non_cube_share": 0.0,
        "cost": 3.0,
    }
    values.update(fields)
    return dist.PathPrice(**values)


def test_price_sanity_passes_a_positive_finite_price_with_one_motion_per_state_pair():
    dist.check_price_sane(_price(), states=300)


@pytest.mark.parametrize(
    ("price", "states"),
    [
        pytest.param(_price(cost=0.0), 300, id="cost at zero"),
        pytest.param(_price(cost=-1.0), 300, id="cost below zero"),
        pytest.param(_price(cost=math.nan), 300, id="cost nan"),
        pytest.param(_price(cost=math.inf), 300, id="cost inf"),
        pytest.param(_price(length_rad=math.nan), 300, id="length nan"),
        pytest.param(_price(), 299, id="motions == states"),
        pytest.param(_price(), 302, id="motions == states - 3"),
    ],
)
def test_price_sanity_refuses(price, states):
    with pytest.raises(dist.PriceSanityError):
        dist.check_price_sane(price, states=states)


# --- the children -------------------------------------------------------------------------------


def _child(monkeypatch, tmp_path, source):
    """Make `run_in_subprocess` run `source` as its child, a real process that plans nothing."""
    script = tmp_path / "child.py"
    script.write_text(source, encoding="utf-8")
    monkeypatch.setattr(dist, "__file__", str(script))


SPEC = dist.RunSpec(
    batch="F1",
    seed=2,
    planners=1,
    mode=dist.FIRST_MODE,
    threshold=math.inf,
    clearance_distance_m=example.CLEARANCE_DISTANCE_M,
)


def test_a_failed_cost_child_raises_with_its_stderr(monkeypatch, tmp_path):
    _child(
        monkeypatch,
        tmp_path,
        f"import sys\nsys.stderr.write({CHILD_STDERR!r})\nsys.exit({CHILD_EXIT_CODE})\n",
    )
    with pytest.raises(dist.report.SeedRunError) as error:
        dist.run_in_subprocess(SPEC)
    message = str(error.value)
    assert CHILD_STDERR in message
    assert str(CHILD_EXIT_CODE) in message
    assert "seed 2" in message


def test_a_hung_cost_child_raises_with_what_it_printed(monkeypatch, tmp_path):
    """The print is unflushed; `CHILD_HANG_SLEEP_S` is longer than the bound that ends the child."""
    _child(
        monkeypatch,
        tmp_path,
        "import sys, time\n"
        f"print({CHILD_STDOUT!r})\n"
        f"sys.stderr.write({CHILD_STDERR!r})\n"
        f"time.sleep({CHILD_HANG_SLEEP_S})\n",
    )
    with pytest.raises(dist.report.SeedHungError) as hung:
        dist.run_in_subprocess(SPEC, timeout_s=CHILD_TIMEOUT_S)
    assert CHILD_STDOUT in hung.value.stdout
    assert CHILD_STDERR in hung.value.stderr


def test_a_cost_child_returns_its_last_line_as_the_row(monkeypatch, tmp_path):
    line = json.dumps(dist.dataclasses.asdict(_row()))
    _child(monkeypatch, tmp_path, f"print('a plugin chatters')\nprint({line!r})\n")
    assert dist.run_in_subprocess(SPEC) == _row()


# --- against the C++ objective ------------------------------------------------------------------


class StrictnessProbe(example.LengthAndClearanceProfile):
    """The example's objective, asked inside `createOptimizationObjective` whether `T` meets it."""

    def __init__(self, cost_threshold: float) -> None:
        super().__init__(cost_threshold)
        self.at_threshold: bool | None = None
        self.just_below: bool | None = None

    def createOptimizationObjective(self, si, env, manip):
        objective = super().createOptimizationObjective(si, env, manip)
        self.at_threshold = objective.isSatisfied(Cost(self.cost_threshold))
        self.just_below = objective.isSatisfied(
            Cost(math.nextafter(self.cost_threshold, -math.inf))
        )
        return objective


@pytest.mark.planning
def test_threshold_is_strict():
    """OMPL's `isSatisfied` is `cost < threshold`: a path costing exactly `COST_THRESHOLD` misses it."""
    robot, joint_names = sphere_scene()
    profile = StrictnessProbe(example.COST_THRESHOLD)
    rrt = RRTConnectConfigurator()
    rrt.range = PLANNER_RANGE
    profile.solver_config.planners = [rrt]
    profile.solver_config.planning_time = STRICTNESS_PLANNING_TIME_S
    profile.solver_config.optimize = True  # without the loop the objective is never built
    profile.solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS
    profile.contact_manager_config.default_margin = example.OMPL_CONTACT_MARGIN_M
    response = OMPLMotionPlanner(OMPL_NAMESPACE).solve(_request(robot.env, joint_names, profile))
    assert response.successful, response.message
    assert profile.objective_calls == 1
    assert profile.at_threshold is False
    assert profile.just_below is True


@pytest.mark.planning
def test_path_cost_matches_cpp():
    """A threshold just above the Python price ends the loop on the first path; just below, it doesn't.

    Three fresh processes on one seed and one planner. Everywhere, each child prices its own path
    sanely (`check_price_sane` in `run_one`: finite, C > 0, states - 1 motions; a failure exits the
    child non-zero) and the rows say so. The bracket pairs the three on one stream, so it runs only
    where the seed reaches the planner (`example.OMPL_SEED_REACHES_PLANNER`, #103).
    """
    first, threshold_rows = dist.run_cross_check(CROSS_CHECK_SEED)
    for row in (first, *threshold_rows):
        assert math.isfinite(row.cost) and row.cost > 0, row
        assert row.motions > 0, row
    if dist.example.OMPL_SEED_REACHES_PLANNER:
        dist.check_price_cross_check([first], threshold_rows)
