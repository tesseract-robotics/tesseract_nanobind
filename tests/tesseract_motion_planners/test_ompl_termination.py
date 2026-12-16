"""Why an OMPL solve ends, from Python: reasons, cost options, clearance, EIT*'s guard (#362).

`OMPLMotionPlanner` directly on the sphere scene of `ompl_helpers`, unless a test says
otherwise. A seeded plan runs in a fresh process (`run_child`): `RNG_setSeed` must run before
planning starts in that process.
"""

import itertools
import math
import time

import numpy as np
import pytest

from tesseract_robotics import get_tesseract_resource_path
from tesseract_robotics.collision import CollisionEvaluatorType
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.common import GeneralResourceLocator
from tesseract_robotics.examples.freespace_clearance_objective_example import (
    OMPL_SEED_REACHES_PLANNER,
)
from tesseract_robotics.motion_planners_ompl import (
    ClearanceCollisionTypeError,
    ClearanceDistanceOutOfRangeError,
    Cost,
    EITstarConfigurator,
    MaximizeMinClearanceObjective,
    MultiOptimizationObjective,
    OMPLCostConvergence,
    OMPLMotionPlanner,
    OMPLRealVectorMoveProfile,
    OMPLSolverConfig,
    OMPLStateCostError,
    OMPLTerminationReason,
    PathLengthOptimizationObjective,
    PlannerValidatorIncompatibleError,
    RNG_setSeed,
    RRTConnectConfigurator,
    RRTstarConfigurator,
    StateCostIntegralObjective,
    terminationReasonFromString,
    toString,
)
from tesseract_robotics.motion_planners_ompl.termination import (
    DeadlineReachedFieldError,
    SegmentTermination,
    TerminationEntryMalformedError,
    TerminationReasonMissingError,
    TerminationReasonUnknownError,
    TimeLimitWithoutDeadlineError,
    parse_segment_terminations,
    parse_termination_reasons,
)
from tesseract_robotics.planning import (
    MotionProgram,
    Pose,
    Robot,
    StateTarget,
    TaskComposer,
    box,
    create_obstacle,
)

from .ompl_helpers import (
    JOINT_END,
    JOINT_START,
    OMPL_NAMESPACE,
    PLANNER_RANGE,
    PROFILE,
    UNREACHABLE_MAX_SOLUTIONS,
    ChildProcessHungError,
    _request,
    iiwa_sphere_env,  # noqa: F401  (pytest fixture)
    run_child,
    sphere_scene,
)

pytestmark = pytest.mark.ompl

# s; as the upstream gtest: time can't be the reason the solve ended.
GENEROUS_PLANNING_TIME_S = 30.0
# s; as the upstream gtest: the optimize loop runs out.
SHORT_PLANNING_TIME_S = 1.0
# rad; cost_threshold must be finite. 100000 steps at PLANNER_RANGE, the range its test plans at:
# no first path is that long.
REACHABLE_COST_THRESHOLD = 1000.0
# Any seed: no assertion depends on the stream.
TEST_SEED = 1
# Solutions; OMPLCostConvergence's default window, spelled out for the Python monitor's use.
CONVERGENCE_WINDOW = 10
# Dimensionless; OMPLCostConvergence's default, OMPL 2.0.3 CostConvergenceTerminationCondition.h:59.
DEFAULT_CONVERGENCE_EPSILON = 0.1
# A config's values in the round trip: any window (solutions) and epsilon (dimensionless) that
# differ from the defaults and from each other.
ASSIGNED_WINDOW = 5
ASSIGNED_EPSILON = 0.2
REASSIGNED_WINDOW = 8
REASSIGNED_EPSILON = 0.6
# What the writes that must raise try to store; the values themselves are never accepted.
ATTEMPTED_WINDOW = 6
ATTEMPTED_EPSILON = 0.3
# Solve-time checks: the window must be at least 1, epsilon positive (ompl_motion_planner.cpp).
INVALID_WINDOW = 0
INVALID_EPSILON = 0.0
# Solutions; a first approximate solution reaches it, so the check ends a failing solve.
FIRST_SOLUTION_MAX_SOLUTIONS = 1
# Dimensionless; window x epsilon = 0.01 < 1, so the convergence condition can fail.
DISCRIMINATING_EPSILON = 0.001
# Walked in order until one seed's priced solves equal the window and another's exceed it. On
# libc++, seeds 1, 6 and 7 of the first 8 exceeded it and the rest equalled it; another standard
# library's stream is unmeasured, and a miss fails loud.
CONVERGENCE_SEARCH_SEEDS = tuple(range(1, 21))
# m; beyond this scene's distances, so clearance() is computed and positive on every state.
LIVE_CLEARANCE_DISTANCE_M = 0.3
# m; clearance() not computed, the option's default: every state reports OMPL's base clearance, 0.
NO_CLEARANCE_DISTANCE_M = 0.0
# m; out of range: clearance_distance must be >= 0.
NEGATIVE_CLEARANCE_DISTANCE_M = -1.0
# m; isSatisfied is `cost > threshold`: the base clearance 0 misses it, a validated state beats it.
CLEARANCE_THRESHOLD_M = 0.0
# Per-motion clearance is negated in the cost: more clearance is cheaper. The two thresholds of
# its test (+inf, -inf) decide the outcome whatever this magnitude is (rad/m).
NEGATIVE_CLEARANCE_WEIGHT = -1.0
# Rad per rad: path length counts as itself in a Multi.
LENGTH_WEIGHT = 1.0
# The recorder's cost must not move the Multi's cost away from the path length.
RECORDER_WEIGHT = 0.0
# Any constant: the recorder only observes states.
RECORDER_STATE_COST = 1.0
# s; the C++ default planning_time. EIT* optimizes for it, whatever the first path's time.
EIT_PLANNING_TIME_S = 5.0
# ompl::geometric::EITstar's planner name, which upstream's refusal message names.
EIT_PLANNER_NAME = "EIT*"

# The upstream gtest's problem: a thin box between two states 1 rad apart in joint_a1. With the
# box, RRT* holds only an approximate solution within any time the gtest gave it.
BOX_EDGES_M = (0.4, 0.001, 0.4)
BOX_CENTER = (0.5, 0.0, 0.55)
BOX_JOINT_START = np.array([-0.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0])
BOX_JOINT_END = np.array([0.5, 0.5, 0.0, -1.3348, 0.0, 1.4959, 0.0])

# s; short of the C++ default 5 s. EIT* found a path on the box problem within 1 s on seeds 1-5
# (load 70, .superpowers-logs/fixwave/probe-eit.log); twice that leaves room for load.
EIT_DEADLINE_PLANNING_TIME_S = 2.0
# Before the deadline gate, EIT*'s solve on this seed filed the default 10 solutions by 1 s and
# 2 s and was labelled MAX_SOLUTIONS (seed 1 was not; same probe log). The assertion holds for
# every seed: the seed only makes the old mislabel reproducible where it reaches the planner.
EIT_MISLABEL_SEED = 2

# The upstream gtest's anytime convergence (ompl_termination_tests.cpp, ANYTIME_SOLUTIONS_WINDOW and
# ANYTIME_EPSILON): on the box problem EIT* and AIT* report path lengths 6.22, 4.72, 3.32, 2.07,
# 2.01 rad within the first 0.7 s of the solve, then rarely (EIT*'s 10th at 24 s), so the default
# window of 10 can't show the in-solve feed. A window of 5 fills at the 5th report; that report
# moves the average from 4.08 to 3.67 rad, 10.2 %, so epsilon 0.2 converges there with a factor
# of ~2 to spare. Solutions; dimensionless.
ANYTIME_SOLUTIONS_WINDOW = 5
ANYTIME_EPSILON = 0.2

R = OMPLTerminationReason
SEGMENT = SegmentTermination
# Every (reason, deadline_reached) pair the planner can write: TIME_LIMIT only with the deadline.
VALID_ENTRIES = [
    (reason, deadline_reached)
    for reason in OMPLTerminationReason
    for deadline_reached in (True, False)
    if (reason, deadline_reached) != (R.TIME_LIMIT, False)
]


def _box_scene():
    robot = Robot.from_tesseract_support(
        "lbr_iiwa_14_r820", GeneralResourceLocator(paths=[get_tesseract_resource_path()])
    )
    create_obstacle(robot, "box_attached", box(*BOX_EDGES_M), Pose.from_xyz(*BOX_CENTER))
    return robot.env, robot.get_joint_names("manipulator")


@pytest.fixture(scope="module")
def iiwa_box_env():
    return _box_scene()


def _one_planner(profile, planning_time_s, *, configurator=None):
    """One planner that optimizes until `planning_time_s` or a cost exit.

    By default RRTConnect with its default range, as the upstream gtest's profile.
    """
    profile.solver_config.planners = [configurator or RRTConnectConfigurator()]
    profile.solver_config.planning_time = planning_time_s
    profile.solver_config.optimize = True
    profile.solver_config.max_solutions = UNREACHABLE_MAX_SOLUTIONS
    return profile


def _solve(scene, profile, **request_kwargs):
    env, joint_names = scene
    request = _request(env, joint_names, profile, **request_kwargs)
    return OMPLMotionPlanner(OMPL_NAMESPACE).solve(request)


def _segments(response) -> list[SegmentTermination]:
    assert response.successful, response.message
    return parse_segment_terminations(response.message)


class ThresholdedLength(OMPLRealVectorMoveProfile):
    """Path length with an objective-side cost threshold."""

    def __init__(self, threshold: float):
        super().__init__()
        self.threshold = threshold

    def createOptimizationObjective(self, si, env, manip):
        objective = PathLengthOptimizationObjective(si)
        objective.setCostThreshold(Cost(self.threshold))
        return objective


class ThresholdedLengthAndClearance(OMPLRealVectorMoveProfile):
    """Path length + w x the sum over motions of that motion's minimum clearance, w negative."""

    def __init__(self, threshold: float):
        super().__init__()
        self.threshold = threshold
        self.clearance_distance = LIVE_CLEARANCE_DISTANCE_M

    def createOptimizationObjective(self, si, env, manip):
        multi = MultiOptimizationObjective(si)
        multi.addObjective(PathLengthOptimizationObjective(si), LENGTH_WEIGHT)
        multi.addObjective(MaximizeMinClearanceObjective(si), NEGATIVE_CLEARANCE_WEIGHT)
        multi.setCostThreshold(Cost(self.threshold))
        return multi


class ThresholdedClearance(OMPLRealVectorMoveProfile):
    """Stand-alone max-min clearance. Its constructor's +inf threshold would never be satisfied."""

    def __init__(self, threshold: float, clearance_distance: float):
        super().__init__()
        self.threshold = threshold
        self.clearance_distance = clearance_distance

    def createOptimizationObjective(self, si, env, manip):
        objective = MaximizeMinClearanceObjective(si)
        objective.setCostThreshold(Cost(self.threshold))
        return objective


class NoObjective(OMPLRealVectorMoveProfile):
    def createOptimizationObjective(self, si, env, manip):
        return None


class StateCostIs(OMPLRealVectorMoveProfile):
    """Optimizes the integral of `state_cost`, a callable of the state's joint values."""

    def __init__(self, state_cost):
        super().__init__()
        self.state_cost = state_cost

    def createOptimizationObjective(self, si, env, manip):
        state_cost = self.state_cost

        class Objective(StateCostIntegralObjective):
            def stateCost(self, values):
                return state_cost(values)

        return Objective(si)


# ---- parser ----


@pytest.mark.parametrize(
    ("message", "expected"),
    [
        (
            "Found valid solution (termination: MAX_SOLUTIONS deadline_reached=false)",
            [SEGMENT(R.MAX_SOLUTIONS, deadline_reached=False)],
        ),
        (
            "Found valid solution (termination: TIME_LIMIT deadline_reached=true, "
            "FIRST_SOLUTION deadline_reached=false)",
            [
                SEGMENT(R.TIME_LIMIT, deadline_reached=True),
                SEGMENT(R.FIRST_SOLUTION, deadline_reached=False),
            ],
        ),
        # A threshold met only at the deadline names the threshold; the deadline is beside it.
        (
            "Found valid solution (termination: COST_THRESHOLD deadline_reached=true)",
            [SEGMENT(R.COST_THRESHOLD, deadline_reached=True)],
        ),
        (
            "Found valid solution (termination: COST_CONVERGED deadline_reached=true)",
            [SEGMENT(R.COST_CONVERGED, deadline_reached=True)],
        ),
        (
            "Found valid solution (termination: COST_CONVERGED deadline_reached=false)",
            [SEGMENT(R.COST_CONVERGED, deadline_reached=False)],
        ),
    ],
    ids=[
        "one_segment",
        "two_segments",
        "threshold_at_deadline",
        "converged_at_deadline",
        "converged_early",
    ],
)
def test_parse_success_forms(message, expected):
    assert parse_segment_terminations(message) == expected
    assert parse_termination_reasons(message) == [segment.reason for segment in expected]


@pytest.mark.parametrize(("reason", "deadline_reached"), VALID_ENTRIES)
def test_entry_round_trip(reason, deadline_reached):
    entry = f"{toString(reason)} deadline_reached={str(deadline_reached).lower()}"
    assert SegmentTermination.build(entry) == SEGMENT(reason, deadline_reached=deadline_reached)


@pytest.mark.parametrize("reason", list(OMPLTerminationReason))
def test_token_round_trip(reason):
    assert terminationReasonFromString(toString(reason)) == reason
    assert toString(reason) == reason.name


@pytest.mark.parametrize(
    ("entry", "error"),
    [
        ("", TerminationEntryMalformedError),
        (" ", TerminationEntryMalformedError),
        ("TIME_LIMIT  deadline_reached=true", TerminationEntryMalformedError),
        ("TIME_LIMIT deadline_reached=true extra", TerminationEntryMalformedError),
        ("TIME_LIMIT ", TerminationEntryMalformedError),
        ("NOPE deadline_reached=true", TerminationReasonUnknownError),
        ("time_limit deadline_reached=true", TerminationReasonUnknownError),
        ("TIME_LIMIT", DeadlineReachedFieldError),
        ("TIME_LIMIT deadline_reached=", DeadlineReachedFieldError),
        ("TIME_LIMIT deadline_reached=True", DeadlineReachedFieldError),
        ("TIME_LIMIT deadline_reached=1", DeadlineReachedFieldError),
        ("TIME_LIMIT deadline=true", DeadlineReachedFieldError),
    ],
)
def test_entry_failure_modes_raise_their_own_error(entry, error):
    with pytest.raises(error) as excinfo:
        SegmentTermination.build(entry)
    assert excinfo.type is error
    assert repr(entry) in str(excinfo.value)


def test_entry_errors_are_distinct():
    errors = [
        TerminationReasonMissingError,
        TerminationEntryMalformedError,
        TerminationReasonUnknownError,
        DeadlineReachedFieldError,
    ]
    for error in errors:
        for other in errors:
            assert error is other or not issubclass(error, other)


# TIME_LIMIT names no criterion met, so the solve ran to the deadline: the planner never writes
# it with deadline_reached=false.
TIME_LIMIT_WITHOUT_DEADLINE = "TIME_LIMIT deadline_reached=false"


def test_build_refuses_time_limit_without_deadline():
    with pytest.raises(TimeLimitWithoutDeadlineError) as excinfo:
        SegmentTermination.build(TIME_LIMIT_WITHOUT_DEADLINE)
    assert excinfo.type is TimeLimitWithoutDeadlineError
    assert repr(TIME_LIMIT_WITHOUT_DEADLINE) in str(excinfo.value)


@pytest.mark.parametrize(
    "message",
    [
        f"Found valid solution (termination: {TIME_LIMIT_WITHOUT_DEADLINE})",
        "Found valid solution (termination: FIRST_SOLUTION deadline_reached=false, "
        f"{TIME_LIMIT_WITHOUT_DEADLINE})",
    ],
    ids=["only_segment", "second_segment"],
)
@pytest.mark.parametrize("parse", [parse_segment_terminations, parse_termination_reasons])
def test_parsers_refuse_time_limit_without_deadline(parse, message):
    with pytest.raises(TimeLimitWithoutDeadlineError) as excinfo:
        parse(message)
    assert excinfo.type is TimeLimitWithoutDeadlineError


def test_parsers_accept_every_valid_entry():
    entries = ", ".join(
        f"{toString(reason)} deadline_reached={str(deadline_reached).lower()}"
        for reason, deadline_reached in VALID_ENTRIES
    )
    message = f"Found valid solution (termination: {entries})"
    expected = [SEGMENT(reason, deadline_reached=flag) for reason, flag in VALID_ENTRIES]
    assert parse_segment_terminations(message) == expected
    assert parse_termination_reasons(message) == [reason for reason, _ in VALID_ENTRIES]


def test_time_limit_without_deadline_error_is_its_own():
    others = [
        TerminationReasonMissingError,
        TerminationEntryMalformedError,
        TerminationReasonUnknownError,
        DeadlineReachedFieldError,
    ]
    for other in others:
        assert not issubclass(TimeLimitWithoutDeadlineError, other)
        assert not issubclass(other, TimeLimitWithoutDeadlineError)


def test_segment_termination_is_frozen():
    segment = SEGMENT(R.TIME_LIMIT, deadline_reached=True)
    with pytest.raises(AttributeError):
        segment.deadline_reached = False  # type: ignore[misc]


@pytest.mark.parametrize(
    ("message", "form"),
    [
        ("Found valid solution", "success form without a reason"),
        ("Planning successful", "not a message of OMPLMotionPlanner.solve"),
        ("", "not a message of OMPLMotionPlanner.solve"),
    ],
)
def test_parse_rejects_message_without_reason(message, form):
    with pytest.raises(TerminationReasonMissingError, match=form) as excinfo:
        parse_segment_terminations(message)
    assert "failure form" not in str(excinfo.value)


@pytest.mark.parametrize(
    "message",
    [
        "Failed to find valid solution: termination: TIME_LIMIT deadline_reached=true",
        "Failed to find valid solution: termination: OBJECTIVE_SATISFIED deadline_reached=false",
        "Failed to find valid solution: ",
        "Failed invalid input: x",
    ],
)
def test_parse_rejects_failure_form(message):
    with pytest.raises(TerminationReasonMissingError, match="failure form"):
        parse_segment_terminations(message)


@pytest.mark.parametrize(
    ("message", "error"),
    [
        (
            "Found valid solution (termination: NOPE deadline_reached=false)",
            TerminationReasonUnknownError,
        ),
        # The form before deadline_reached was reported, a bare token, is refused.
        ("Found valid solution (termination: TIME_LIMIT)", DeadlineReachedFieldError),
        (
            "Found valid solution (termination: TIME_LIMIT deadline_reached=true,FIRST_SOLUTION "
            "deadline_reached=false)",
            TerminationEntryMalformedError,
        ),
    ],
    ids=["unknown_token", "bare_token", "bad_separator"],
)
def test_parse_raises_on_a_bad_entry(message, error):
    with pytest.raises(error):
        parse_segment_terminations(message)


# ---- the entry of a failed solve ----


# The whole message of a failed solve here: no exact solution, so no criterion is met.
APPROXIMATE_ONLY_FAILURE = (
    "Failed to find valid solution: termination: TIME_LIMIT deadline_reached=true"
)


@pytest.mark.parametrize(
    ("make_profile", "max_solutions"),
    [
        (lambda: ThresholdedLength(math.inf), UNREACHABLE_MAX_SOLUTIONS),
        (OMPLRealVectorMoveProfile, FIRST_SOLUTION_MAX_SOLUTIONS),
    ],
    ids=["objective_threshold", "max_solutions_at_deadline"],
)
def test_approximate_solution_meets_no_criterion(iiwa_box_env, make_profile, max_solutions):
    """RRT* holds only an approximate solution here, so no criterion holds: TIME_LIMIT.

    Its cost satisfies the +inf objective threshold, and with max_solutions = 1 it fills the
    count, but only an exact solution meets a criterion, so the loop runs to the deadline.
    """
    profile = _one_planner(
        make_profile(), SHORT_PLANNING_TIME_S, configurator=RRTstarConfigurator()
    )
    profile.solver_config.max_solutions = max_solutions

    response = _solve(iiwa_box_env, profile, waypoints=(BOX_JOINT_START, BOX_JOINT_END))

    assert not response.successful, response.message
    assert response.message == APPROXIMATE_ONLY_FAILURE
    with pytest.raises(TerminationReasonMissingError):
        parse_segment_terminations(response.message)


# ---- each reason, from a real solve ----


def test_threshold_reason_names_objective_satisfied(iiwa_sphere_env):  # noqa: F811
    profile = _one_planner(ThresholdedLengthAndClearance(math.inf), GENEROUS_PLANNING_TIME_S)
    assert _segments(_solve(iiwa_sphere_env, profile)) == [
        SEGMENT(R.OBJECTIVE_SATISFIED, deadline_reached=False)
    ]

    # Control: nothing is below -inf, so no criterion holds and the budget ends the loop.
    control = _one_planner(ThresholdedLengthAndClearance(-math.inf), SHORT_PLANNING_TIME_S)
    assert _segments(_solve(iiwa_sphere_env, control)) == [
        SEGMENT(R.TIME_LIMIT, deadline_reached=True)
    ]


def test_cost_threshold_reports_cost_threshold(iiwa_sphere_env):  # noqa: F811
    rrt = RRTConnectConfigurator()
    rrt.range = PLANNER_RANGE
    profile = _one_planner(OMPLRealVectorMoveProfile(), GENEROUS_PLANNING_TIME_S, configurator=rrt)
    profile.solver_config.cost_threshold = REACHABLE_COST_THRESHOLD
    assert _segments(_solve(iiwa_sphere_env, profile)) == [
        SEGMENT(R.COST_THRESHOLD, deadline_reached=False)
    ]


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("cost_threshold", REACHABLE_COST_THRESHOLD),
        ("cost_convergence", OMPLCostConvergence()),
    ],
    ids=["cost_threshold", "cost_convergence"],
)
def test_cost_options_require_optimize(iiwa_sphere_env, field, value):  # noqa: F811
    profile = _one_planner(OMPLRealVectorMoveProfile(), GENEROUS_PLANNING_TIME_S)
    profile.solver_config.optimize = False
    setattr(profile.solver_config, field, value)

    response = _solve(iiwa_sphere_env, profile)

    assert not response.successful
    assert response.message == (
        "Failed invalid input: cost_threshold/cost_convergence require optimize = true"
    )
    with pytest.raises(TerminationReasonMissingError, match="failure form"):
        parse_termination_reasons(response.message)


@pytest.mark.parametrize(
    ("field", "value", "message"),
    [
        ("cost_threshold", math.inf, "Failed invalid input: cost_threshold must be finite"),
        (
            "cost_convergence",
            OMPLCostConvergence(solutions_window=INVALID_WINDOW),
            "Failed invalid input: cost_convergence.solutions_window must be at least 1",
        ),
        (
            "cost_convergence",
            OMPLCostConvergence(epsilon=INVALID_EPSILON),
            "Failed invalid input: cost_convergence.epsilon must be positive and finite",
        ),
    ],
    ids=["infinite_threshold", "zero_window", "zero_epsilon"],
)
def test_invalid_cost_options_fail_at_solve(iiwa_sphere_env, field, value, message):  # noqa: F811
    profile = _one_planner(OMPLRealVectorMoveProfile(), GENEROUS_PLANNING_TIME_S)
    setattr(profile.solver_config, field, value)

    response = _solve(iiwa_sphere_env, profile)

    assert not response.successful
    assert response.message == message


def test_cost_options_round_trip():
    default = OMPLSolverConfig()
    assert default.cost_threshold is None
    assert default.cost_convergence is None
    assert OMPLRealVectorMoveProfile().clearance_distance == NO_CLEARANCE_DISTANCE_M

    convergence = OMPLCostConvergence()
    assert (convergence.solutions_window, convergence.epsilon) == (
        CONVERGENCE_WINDOW,
        DEFAULT_CONVERGENCE_EPSILON,
    )
    assert convergence != OMPLCostConvergence(solutions_window=CONVERGENCE_WINDOW + 1)
    assert convergence != OMPLCostConvergence(epsilon=convergence.epsilon * 2.0)

    threshold_set = OMPLSolverConfig()
    threshold_set.cost_threshold = REACHABLE_COST_THRESHOLD
    assert threshold_set.cost_threshold == REACHABLE_COST_THRESHOLD
    assert threshold_set != default

    convergence_set = OMPLSolverConfig()
    assigned = OMPLCostConvergence(solutions_window=ASSIGNED_WINDOW, epsilon=ASSIGNED_EPSILON)
    convergence_set.cost_convergence = assigned
    assert convergence_set.cost_convergence == assigned
    assert convergence_set != default

    # Fields are read-only: a write fails loud, set or unset, and leaves the config as it was.
    with pytest.raises(AttributeError):
        convergence_set.cost_convergence.epsilon = ATTEMPTED_EPSILON
    with pytest.raises(AttributeError):
        convergence_set.cost_convergence.solutions_window = ATTEMPTED_WINDOW
    assert convergence_set.cost_convergence == assigned
    with pytest.raises(AttributeError):
        default.cost_convergence.epsilon = ATTEMPTED_EPSILON
    assert default.cost_convergence is None
    with pytest.raises(AttributeError):
        assigned.epsilon = ATTEMPTED_EPSILON

    # The getter returns a value: what it returned keeps its own values, whatever the config does.
    held = convergence_set.cost_convergence
    convergence_set.cost_convergence = OMPLCostConvergence(
        solutions_window=REASSIGNED_WINDOW, epsilon=REASSIGNED_EPSILON
    )
    assert (held.solutions_window, held.epsilon) == (ASSIGNED_WINDOW, ASSIGNED_EPSILON)
    held_across_none = convergence_set.cost_convergence
    convergence_set.cost_convergence = None
    assert (held_across_none.solutions_window, held_across_none.epsilon) == (
        REASSIGNED_WINDOW,
        REASSIGNED_EPSILON,
    )
    assert convergence_set == default

    threshold_set.cost_threshold = None
    assert threshold_set == default


def _child_cost_convergence(seed: int) -> dict:
    RNG_setSeed(seed)
    robot, joint_names = sphere_scene()
    profile = _one_planner(OMPLRealVectorMoveProfile(), GENEROUS_PLANNING_TIME_S)
    profile.solver_config.cost_convergence = OMPLCostConvergence()
    start = time.perf_counter()
    response = _solve((robot.env, joint_names), profile)
    return {"message": response.message, "elapsed_s": time.perf_counter() - start}


def test_cost_convergence_ends_before_planning_time():
    """The default fires at the tenth solve: it shows the option ends the loop, not a stall.

    With window x epsilon = 1 the condition holds whenever the tenth cost is positive and under
    twice the average of the first nine, so `test_cost_convergence_discriminates` is what shows
    the condition working on costs.
    """
    child = run_child(__name__, "_child_cost_convergence", TEST_SEED)
    print(f"elapsed {child['elapsed_s']:.3f} s of {GENEROUS_PLANNING_TIME_S} s")
    assert parse_segment_terminations(child["message"]) == [
        SEGMENT(R.COST_CONVERGED, deadline_reached=False)
    ]


def _child_eit_converges(seed: int) -> dict:
    RNG_setSeed(seed)
    profile = _one_planner(
        OMPLRealVectorMoveProfile(), GENEROUS_PLANNING_TIME_S, configurator=EITstarConfigurator()
    )
    profile.solver_config.cost_convergence = OMPLCostConvergence(
        solutions_window=ANYTIME_SOLUTIONS_WINDOW, epsilon=ANYTIME_EPSILON
    )
    profile.collision_check_config.type = CollisionEvaluatorType.LVS_DISCRETE
    start = time.perf_counter()
    response = _solve(_box_scene(), profile, waypoints=(BOX_JOINT_START, BOX_JOINT_END))
    return {
        "successful": response.successful,
        "message": response.message,
        "elapsed_s": time.perf_counter() - start,
    }


def test_cost_convergence_ends_eit_solve():
    """EIT* spends the planning time in one solve; convergence fed in-solve must end it early.

    EIT* reports each improvement through OMPL's intermediate-solution callback, which feeds
    cost_convergence during the solve (upstream `CostConvergenceEndsEITstarSolve`). Without that
    feed the solve runs to GENEROUS_PLANNING_TIME_S, the deadline, whatever the costs.
    """
    child = run_child(__name__, "_child_eit_converges", TEST_SEED)
    print(f"elapsed {child['elapsed_s']:.3f} s of {GENEROUS_PLANNING_TIME_S} s")
    assert child["successful"], child["message"]
    assert parse_segment_terminations(child["message"]) == [
        SEGMENT(R.COST_CONVERGED, deadline_reached=False)
    ]


class Recorder(StateCostIntegralObjective):
    """Keeps every state the planner prices: path length is then computable outside the planner."""

    def __init__(self, si):
        super().__init__(si)
        self.states: list[np.ndarray] = []

    def stateCost(self, values):
        self.states.append(values.copy())
        return RECORDER_STATE_COST


class RecordedLength(OMPLRealVectorMoveProfile):
    """Multi(length x 1, recorder x 0): the cost is the path length, and each pricing is seen."""

    def __init__(self):
        super().__init__()
        self.recorder = None

    def createOptimizationObjective(self, si, env, manip):
        self.recorder = Recorder(si)
        multi = MultiOptimizationObjective(si)
        multi.addObjective(PathLengthOptimizationObjective(si), LENGTH_WEIGHT)
        multi.addObjective(self.recorder, RECORDER_WEIGHT)
        return multi


def _lengths_of_pricings(states: list[np.ndarray], start: np.ndarray) -> list[float]:
    """The path length of each pricing, from the states the recorder saw.

    One RRTConnect prices on one thread. Each motion gives two states in unspecified order:
    group by two, chain on the shared state, start a new pricing when the group holds the start
    state.
    """
    assert len(states) % 2 == 0, "a motion prices two states"
    lengths: list[float] = []
    tip = None
    for a, b in zip(states[0::2], states[1::2]):
        if np.array_equal(a, start) or np.array_equal(b, start):
            lengths.append(0.0)
            tip = start
        assert tip is not None, "the first motion priced does not hold the start state"
        assert np.array_equal(a, tip) or np.array_equal(b, tip), "motions do not chain"
        lengths[-1] += float(np.linalg.norm(a - b))
        tip = b if np.array_equal(a, tip) else a
    return lengths


def _solves_until_converged(lengths: list[float], window: int, epsilon: float) -> int | None:
    """A copy of upstream's CostConvergenceMonitor: at which feed it fires, or None."""
    average = 0.0
    for fed, cost in enumerate(lengths, start=1):
        solutions = min(fed, window)
        new_average = ((solutions - 1.0) * average + cost) / solutions
        lower = (1.0 - epsilon) * average
        upper = (1.0 + epsilon) * average
        average = new_average
        if solutions == window and lower < average < upper:
            return fed
    return None


def _judged_by_the_loop(lengths: list[float]) -> list[float]:
    """The pricings the optimize loop made, which are what feeds the monitor.

    Since 2.0.2 OMPL also prices each path when the planner files it. With one planner the two
    alternate: the path just filed, then the loop's price of the shortest one filed so far.
    """
    filed, judged = lengths[0::2], lengths[1::2]
    assert len(filed) == len(judged), f"a path was filed and not judged: {lengths}"
    shortest = list(itertools.accumulate(filed, min))
    assert judged == shortest, f"the loop judged {judged}, the shortest filed were {shortest}"
    return judged


def _child_recorded_convergence(seed: int) -> dict:
    RNG_setSeed(seed)
    robot, joint_names = sphere_scene()
    profile = _one_planner(RecordedLength(), GENEROUS_PLANNING_TIME_S)
    profile.solver_config.cost_convergence = OMPLCostConvergence(
        solutions_window=CONVERGENCE_WINDOW, epsilon=DISCRIMINATING_EPSILON
    )
    response = _solve((robot.env, joint_names), profile)
    return {
        "message": response.message,
        "lengths": _lengths_of_pricings(profile.recorder.states, JOINT_START),
    }


def test_cost_convergence_discriminates():
    """The monitor fires on the costs: a Python copy, fed the recorded lengths, agrees on when.

    Both outcomes are compared: a seed that fires at the window and one that fires past it.
    """
    # Default range: at 0.01 rad seeds 1-3 priced 10/10/10, so the window is most of what it would
    # show. A seed search, so no stream is pinned: the monitor copy must agree on every seed
    # visited, and the list must hold both outcomes.
    solves = {}
    for seed in CONVERGENCE_SEARCH_SEEDS:
        child = run_child(__name__, "_child_recorded_convergence", seed)
        assert parse_segment_terminations(child["message"]) == [
            SEGMENT(R.COST_CONVERGED, deadline_reached=False)
        ]
        lengths = _judged_by_the_loop(child["lengths"])
        assert _solves_until_converged(lengths, CONVERGENCE_WINDOW, DISCRIMINATING_EPSILON) == len(
            lengths
        ), f"seed {seed}: priced {len(lengths)} solves of lengths {lengths}"
        solves[seed] = len(lengths)
        fired_at_window = CONVERGENCE_WINDOW in solves.values()
        fired_past_window = max(solves.values()) > CONVERGENCE_WINDOW
        if fired_at_window and fired_past_window:
            print(f"priced solves per seed: {solves}")
            return
    pytest.fail(
        f"the seeds don't hold both a firing at the window of {CONVERGENCE_WINDOW} and one past "
        f"it: {solves}"
    )


def _program_positions_hex(program) -> list[list[str]]:
    positions = []
    for instruction in program.flatten():
        if not instruction.isMoveInstruction():
            continue
        waypoint = instruction.asMoveInstruction().getWaypoint()
        values = (
            waypoint.asStateWaypoint().getPosition()
            if waypoint.isStateWaypoint()
            else waypoint.asJointWaypoint().getPosition()
        )
        positions.append([float(value).hex() for value in values])
    return positions


def _child_default_plan(seed: int) -> dict:
    RNG_setSeed(seed)
    robot, joint_names = sphere_scene()
    profile = OMPLRealVectorMoveProfile()
    profile.solver_config.planners = [RRTConnectConfigurator()]
    response = _solve((robot.env, joint_names), profile)
    assert response.successful, response.message
    return {"message": response.message, "positions": _program_positions_hex(response.results)}


def test_default_profile_reports_max_solutions(iiwa_sphere_env):  # noqa: F811
    """Default profile: the plan ends on max_solutions, and reproduces on a seed in one planner.

    The reasons are asserted on every platform; the positions only where the seed reaches the
    planner (`OMPL_SEED_REACHES_PLANNER`, #103).

    This isn't the proof that defaults are unchanged: it compares the patched code with itself.
    The gtest `DefaultsUnchanged` and a run across environments are.
    """
    assert _segments(_solve(iiwa_sphere_env, OMPLRealVectorMoveProfile())) == [
        SEGMENT(R.MAX_SOLUTIONS, deadline_reached=False)
    ]

    first = run_child(__name__, "_child_default_plan", TEST_SEED)
    second = run_child(__name__, "_child_default_plan", TEST_SEED)
    for child in (first, second):
        assert parse_segment_terminations(child["message"]) == [
            SEGMENT(R.MAX_SOLUTIONS, deadline_reached=False)
        ]
    assert first["positions"], "the plan holds no states, so comparing them would prove nothing"
    if OMPL_SEED_REACHES_PLANNER:
        assert first["positions"] == second["positions"]


def test_time_limit_reported(iiwa_sphere_env):  # noqa: F811
    profile = _one_planner(OMPLRealVectorMoveProfile(), SHORT_PLANNING_TIME_S)
    assert _segments(_solve(iiwa_sphere_env, profile)) == [
        SEGMENT(R.TIME_LIMIT, deadline_reached=True)
    ]


def _child_eit_to_deadline(seed: int, max_solutions: int | None) -> dict:
    RNG_setSeed(seed)
    profile = OMPLRealVectorMoveProfile()
    profile.solver_config.planners = [EITstarConfigurator()]
    profile.solver_config.planning_time = EIT_DEADLINE_PLANNING_TIME_S
    profile.solver_config.optimize = True
    if max_solutions is not None:
        profile.solver_config.max_solutions = max_solutions
    profile.collision_check_config.type = CollisionEvaluatorType.LVS_DISCRETE
    start = time.perf_counter()
    response = _solve(_box_scene(), profile, waypoints=(BOX_JOINT_START, BOX_JOINT_END))
    return {
        "successful": response.successful,
        "message": response.message,
        "elapsed_s": time.perf_counter() - start,
    }


@pytest.mark.parametrize(
    "max_solutions",
    [None, FIRST_SOLUTION_MAX_SOLUTIONS],
    ids=["default_max_solutions", "first_solution_max_solutions"],
)
def test_solve_run_to_deadline_reports_time_limit(max_solutions):
    """EIT* solves once, until the deadline, and files solutions into the problem as it improves.

    Its solution count can reach max_solutions inside that one solve, but MAX_SOLUTIONS is
    reported only when the loop stops on the count between solves, and no other criterion is
    set: the report is TIME_LIMIT, deadline reached. EIT* returns early only on a satisfied objective or a provably
    optimal path, neither possible here (length objective, box between start and goal). The
    success assertion needs EIT* to find a path within EIT_DEADLINE_PLANNING_TIME_S: on a heavily
    loaded runner that, not the reason, is what can fail.
    """
    child = run_child(__name__, "_child_eit_to_deadline", EIT_MISLABEL_SEED, max_solutions)
    print(f"elapsed {child['elapsed_s']:.3f} s of {EIT_DEADLINE_PLANNING_TIME_S} s")
    assert child["successful"], child["message"]
    assert parse_segment_terminations(child["message"]) == [
        SEGMENT(R.TIME_LIMIT, deadline_reached=True)
    ]


def test_first_solution_when_not_optimizing(iiwa_sphere_env):  # noqa: F811
    profile = _one_planner(OMPLRealVectorMoveProfile(), GENEROUS_PLANNING_TIME_S)
    profile.solver_config.optimize = False
    assert _segments(_solve(iiwa_sphere_env, profile)) == [
        SEGMENT(R.FIRST_SOLUTION, deadline_reached=False)
    ]


def test_no_objective_reported(iiwa_sphere_env):  # noqa: F811
    profile = _one_planner(NoObjective(), GENEROUS_PLANNING_TIME_S)
    assert _segments(_solve(iiwa_sphere_env, profile)) == [
        SEGMENT(R.NO_OBJECTIVE, deadline_reached=False)
    ]


def test_one_reason_per_segment(iiwa_sphere_env):  # noqa: F811
    profile = _one_planner(OMPLRealVectorMoveProfile(), GENEROUS_PLANNING_TIME_S)
    profile.solver_config.optimize = False
    response = _solve(iiwa_sphere_env, profile, waypoints=(JOINT_START, JOINT_END, JOINT_START))
    assert _segments(response) == [SEGMENT(R.FIRST_SOLUTION, deadline_reached=False)] * 2


# ---- clearance_distance ----


def test_clearance_distance_makes_clearance_term_live(iiwa_sphere_env):  # noqa: F811
    """Through a reason flip: isSatisfied is `cost > threshold`, and the threshold is 0.

    At distance 0 every state reports OMPL's base clearance, 0, and 0 > 0 is false, so only the
    deadline ends the loop, on no criterion. At a live distance a validated state's clearance is
    positive.
    """
    dead = _one_planner(
        ThresholdedClearance(CLEARANCE_THRESHOLD_M, NO_CLEARANCE_DISTANCE_M), SHORT_PLANNING_TIME_S
    )
    assert _segments(_solve(iiwa_sphere_env, dead)) == [
        SEGMENT(R.TIME_LIMIT, deadline_reached=True)
    ]

    live = _one_planner(
        ThresholdedClearance(CLEARANCE_THRESHOLD_M, LIVE_CLEARANCE_DISTANCE_M),
        GENEROUS_PLANNING_TIME_S,
    )
    assert _segments(_solve(iiwa_sphere_env, live)) == [
        SEGMENT(R.OBJECTIVE_SATISFIED, deadline_reached=False)
    ]


@pytest.mark.parametrize(
    ("distance", "collision_type", "error"),
    [
        (NEGATIVE_CLEARANCE_DISTANCE_M, None, ClearanceDistanceOutOfRangeError),
        (math.inf, None, ClearanceDistanceOutOfRangeError),
        (math.nan, None, ClearanceDistanceOutOfRangeError),
        (
            LIVE_CLEARANCE_DISTANCE_M,
            CollisionEvaluatorType.LVS_CONTINUOUS,
            ClearanceCollisionTypeError,
        ),
        (LIVE_CLEARANCE_DISTANCE_M, CollisionEvaluatorType.CONTINUOUS, ClearanceCollisionTypeError),
        (LIVE_CLEARANCE_DISTANCE_M, CollisionEvaluatorType.NONE, ClearanceCollisionTypeError),
    ],
    ids=["negative", "inf", "nan", "lvs_continuous", "continuous", "none"],
)
def test_clearance_distance_rejected(iiwa_sphere_env, distance, collision_type, error):  # noqa: F811
    """Each way of refusing a clearance_distance reaches solve as its own named ValueError."""
    profile = _one_planner(OMPLRealVectorMoveProfile(), SHORT_PLANNING_TIME_S)
    profile.clearance_distance = distance
    if collision_type is not None:
        profile.collision_check_config.type = collision_type

    with pytest.raises(ValueError, match="clearance_distance") as excinfo:
        _solve(iiwa_sphere_env, profile)

    assert excinfo.type is error
    assert issubclass(error, ValueError)
    assert not issubclass(ClearanceDistanceOutOfRangeError, ClearanceCollisionTypeError)
    assert not issubclass(ClearanceCollisionTypeError, ClearanceDistanceOutOfRangeError)


# ---- errors raised while planning ----


@pytest.mark.parametrize(
    ("state_cost", "error"),
    [
        (lambda values: 1.0 / 0.0, ZeroDivisionError),
        (lambda values: "not a float", OMPLStateCostError),
    ],
    ids=["raises", "non_float"],
)
def test_raising_state_cost_on_rrtstar(iiwa_sphere_env, state_cost, error):  # noqa: F811
    """RRT* prices motions on its planner threads: the error reaches solve, and the process lives."""
    profile = StateCostIs(state_cost)
    _one_planner(profile, GENEROUS_PLANNING_TIME_S)
    profile.solver_config.planners = [RRTstarConfigurator(), RRTstarConfigurator()]

    with pytest.raises(error):
        _solve(iiwa_sphere_env, profile)

    plain = _one_planner(OMPLRealVectorMoveProfile(), SHORT_PLANNING_TIME_S)
    assert _solve(iiwa_sphere_env, plain).successful


# ---- EIT*'s guard ----

REFUSED_COLLISION_TYPES = [CollisionEvaluatorType.CONTINUOUS, CollisionEvaluatorType.LVS_CONTINUOUS]


def _eit_profile(collision_type) -> OMPLRealVectorMoveProfile:
    profile = _one_planner(
        OMPLRealVectorMoveProfile(), EIT_PLANNING_TIME_S, configurator=EITstarConfigurator()
    )
    profile.collision_check_config.type = collision_type
    return profile


@pytest.mark.parametrize("collision_type", REFUSED_COLLISION_TYPES)
def test_planner_validator_error_caught_by_type(iiwa_sphere_env, collision_type):  # noqa: F811
    with pytest.raises(PlannerValidatorIncompatibleError) as excinfo:
        _solve(iiwa_sphere_env, _eit_profile(collision_type))

    assert excinfo.type is PlannerValidatorIncompatibleError
    assert issubclass(PlannerValidatorIncompatibleError, RuntimeError)


@pytest.mark.parametrize("collision_type", REFUSED_COLLISION_TYPES)
def test_eit_refused_through_composer(collision_type):
    robot, joint_names = sphere_scene()
    program = (
        MotionProgram("manipulator", tcp_frame="tool0", working_frame="base_link", profile=PROFILE)
        .set_joint_names(joint_names)
        .move_to(StateTarget(JOINT_START, names=joint_names, profile=PROFILE))
        .move_to(StateTarget(JOINT_END, names=joint_names, profile=PROFILE))
    )
    profiles = ProfileDictionary()
    profiles.addProfile(OMPL_NAMESPACE, PROFILE, _eit_profile(collision_type))

    result = TaskComposer.from_config().plan(
        robot, program, pipeline="OMPLPipeline", profiles=profiles
    )

    assert not result.successful
    (node,) = [info for info in result.task_infos if info.name == OMPL_NAMESPACE]
    assert node.status_message.startswith("Exception thrown"), node.status_message
    assert EIT_PLANNER_NAME in node.status_message


def test_eit_accepted_with_discrete(iiwa_sphere_env):  # noqa: F811
    """The guard refuses only what it should."""
    profile = _eit_profile(CollisionEvaluatorType.LVS_DISCRETE)
    response = _solve(iiwa_sphere_env, profile)
    assert response.successful, response.message


# ---- run_child's hang guard ----

# s; the watchdog under test. Short, as the child never ends, and long enough to start Python.
WATCHDOG_TEST_TIMEOUT_S = 5.0
# s; 12x the watchdog, so only the watchdog can end the child, and short enough that a broken
# watchdog fails the test in a minute rather than holding a worker for an hour. Keep it far past
# WATCHDOG_TEST_TIMEOUT_S.
SLEEPING_CHILD_S = 60.0


def test_run_child_watchdog_reports_a_hung_child():
    code = (
        "import sys, time; print('partial stdout', flush=True); "
        f"print('partial stderr', file=sys.stderr, flush=True); time.sleep({SLEEPING_CHILD_S})"
    )
    with pytest.raises(ChildProcessHungError) as excinfo:
        run_child("builtins", "exec", code, timeout_s=WATCHDOG_TEST_TIMEOUT_S)

    assert "partial stdout" in excinfo.value.stdout
    assert "partial stderr" in excinfo.value.stderr
    assert "partial stdout" in str(excinfo.value)
    assert "partial stderr" in str(excinfo.value)


def test_run_child_failure_shows_stdout_and_stderr():
    code = "import sys; print('out text', flush=True); sys.exit('err text')"
    with pytest.raises(AssertionError) as excinfo:
        run_child("builtins", "exec", code)

    assert "out text" in str(excinfo.value)
    assert "err text" in str(excinfo.value)
