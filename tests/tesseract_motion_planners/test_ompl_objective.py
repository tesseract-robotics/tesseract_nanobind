"""OMPL optimization objectives from Python (#362, the binding half).

A Python `OMPLRealVectorMoveProfile` subclass overrides `createOptimizationObjective`
and returns an `ompl::base` objective; the planner's `optimize` loop then ends when
that objective's cost threshold is met instead of when `planning_time` runs out.
Scene: the KUKA IIWA sweep around the sphere of `freespace_hybrid_example.py`.
"""

import math
import threading
import time

import pytest

from tesseract_robotics.motion_planners_ompl import (
    Cost,
    MaximizeMinClearanceObjective,
    MechanicalWorkOptimizationObjective,
    MultiOptimizationObjective,
    OMPLIsSatisfiedReturnTypeError,
    OMPLMotionPlanner,
    OMPLObjectiveReturnTypeError,
    OMPLRealVectorMoveProfile,
    OMPLSolverConfig,
    OMPLStateCostError,
    OMPLTerminationReason,
    OptimizationObjective,
    PathLengthOptimizationObjective,
    RRTConnectConfigurator,
    SpaceInformation,
    StateCostIntegralObjective,
)
from tesseract_robotics.motion_planners_ompl.termination import (
    SegmentTermination,
    parse_segment_terminations,
)

from .ompl_helpers import (
    OMPL_NAMESPACE,
    _configure,
    _request,
    iiwa_sphere_env,  # noqa: F401  (pytest fixture)
)

pytestmark = pytest.mark.ompl

# Long enough that a solve running to `planning_time` cannot pass the wall-time bound.
LONG_PLANNING_TIME_S = 10.0
# A threshold-satisfied solve on this scene takes well under 1 s; 2 s is the bound.
THRESHOLD_SOLVE_BOUND_S = 2.0
# How long the first thread stays inside `threshold_for`, so an unguarded second one gets in.
SECOND_THREAD_WINDOW_S = 1.0
CLEARANCE_WEIGHT = 0.5
# Joint count of the IIWA's manipulator group: the length of every state stateCost sees.
IIWA_DOF = 7


class LengthAndClearance(OMPLRealVectorMoveProfile):
    """Path length x 1 + w x the sum over motions of that motion's minimum clearance.

    Inside a Multi the clearance term is not a max-min. Here `clearance_distance` stays 0, so
    every state reports 0 and the term adds nothing. With an optional cost threshold.
    """

    def __init__(self, threshold: float | None = None):
        super().__init__()
        self.threshold = threshold
        self.calls = 0
        self.seen: dict = {}

    def createOptimizationObjective(self, si, env, manip):
        self.calls += 1
        self.seen.update(si=si, env=env, manip=manip)
        multi = MultiOptimizationObjective(si)
        multi.addObjective(PathLengthOptimizationObjective(si), 1.0)
        multi.addObjective(MaximizeMinClearanceObjective(si), CLEARANCE_WEIGHT)
        if self.threshold is not None:
            multi.setCostThreshold(Cost(self.threshold))
        self.seen["objective_count"] = multi.getObjectiveCount()
        return multi


def test_python_objective_is_used(iiwa_sphere_env):  # noqa: F811
    env, joint_names = iiwa_sphere_env
    profile = LengthAndClearance(threshold=math.inf)
    _configure(profile, LONG_PLANNING_TIME_S)

    response = OMPLMotionPlanner(OMPL_NAMESPACE).solve(_request(env, joint_names, profile))

    assert response.successful, response.message
    assert profile.calls == 1
    assert isinstance(profile.seen["si"], SpaceInformation)
    assert profile.seen["manip"].getJointIds() == joint_names
    assert profile.seen["objective_count"] == 2


def test_threshold_ends_optimize_loop(iiwa_sphere_env):  # noqa: F811
    env, joint_names = iiwa_sphere_env
    profile = LengthAndClearance(threshold=math.inf)
    _configure(profile, LONG_PLANNING_TIME_S)
    request = _request(env, joint_names, profile)

    start = time.perf_counter()
    response = OMPLMotionPlanner(OMPL_NAMESPACE).solve(request)
    elapsed = time.perf_counter() - start

    assert response.successful, response.message
    assert elapsed < THRESHOLD_SOLVE_BOUND_S, (
        f"solve took {elapsed:.2f} s; the threshold should end the optimize loop at the "
        f"first solution, not at planning_time = {LONG_PLANNING_TIME_S} s"
    )


def test_objective_api(iiwa_sphere_env):  # noqa: F811
    """Cost, thresholds and the concrete objectives, built where an si exists."""
    env, joint_names = iiwa_sphere_env
    checks: dict = {}

    class Probe(OMPLRealVectorMoveProfile):
        def createOptimizationObjective(self, si, env, manip):
            length = PathLengthOptimizationObjective(si)
            length.setCostThreshold(Cost(2.0))
            checks["threshold"] = length.getCostThreshold().value()
            checks["below"] = length.isSatisfied(Cost(1.0))
            checks["above"] = length.isSatisfied(Cost(3.0))
            work = MechanicalWorkOptimizationObjective(si)
            checks["work_is_objective"] = isinstance(work, OptimizationObjective)
            return length

    profile = Probe()
    _configure(profile, LONG_PLANNING_TIME_S)
    OMPLMotionPlanner(OMPL_NAMESPACE).solve(_request(env, joint_names, profile))

    assert checks == {"threshold": 2.0, "below": True, "above": False, "work_is_objective": True}
    assert Cost(1.5).value() == 1.5


def test_override_must_return_an_objective(iiwa_sphere_env):  # noqa: F811
    env, joint_names = iiwa_sphere_env

    class Wrong(OMPLRealVectorMoveProfile):
        def createOptimizationObjective(self, si, env, manip):
            return "path length"

    profile = Wrong()
    _configure(profile, LONG_PLANNING_TIME_S)
    with pytest.raises(OMPLObjectiveReturnTypeError, match="createOptimizationObjective"):
        OMPLMotionPlanner(OMPL_NAMESPACE).solve(_request(env, joint_names, profile))


class StateCostProfile(OMPLRealVectorMoveProfile):
    """Returns `make_objective(si)` with a cost threshold every path meets.

    The infinite threshold ends the optimize loop at the first solution, after the
    planner has priced it with the objective (so `stateCost` runs).
    """

    def __init__(self, make_objective):
        super().__init__()
        self.make_objective = make_objective
        self.objective = None

    def createOptimizationObjective(self, si, env, manip):
        self.objective = self.make_objective(si)
        self.objective.setCostThreshold(Cost(math.inf))
        return self.objective


def _solve_state_cost(iiwa_sphere_env, make_objective):  # noqa: F811
    env, joint_names = iiwa_sphere_env
    profile = StateCostProfile(make_objective)
    _configure(profile, LONG_PLANNING_TIME_S)
    response = OMPLMotionPlanner(OMPL_NAMESPACE).solve(_request(env, joint_names, profile))
    return profile, response


def test_state_cost_integral_default_is_path_length(iiwa_sphere_env):  # noqa: F811
    """Without an override the C++ stateCost (Cost(1)) applies: the integral is path length."""
    profile, response = _solve_state_cost(iiwa_sphere_env, StateCostIntegralObjective)

    assert response.successful, response.message
    assert isinstance(profile.objective, OptimizationObjective)
    assert profile.objective.isMotionCostInterpolationEnabled() is False


class CountingStateCost(StateCostIntegralObjective):
    """stateCost = 1 + joint_a1^2, recording every state it is handed."""

    def __init__(self, si):
        super().__init__(si)
        self.calls = 0
        self.lengths: set[int] = set()

    def stateCost(self, values):
        self.calls += 1
        self.lengths.add(len(values))
        return 1.0 + values[0] ** 2


def test_python_state_cost_is_called(iiwa_sphere_env):  # noqa: F811
    profile, response = _solve_state_cost(iiwa_sphere_env, CountingStateCost)

    assert response.successful, response.message
    assert profile.objective.calls > 0
    assert profile.objective.lengths == {IIWA_DOF}


def test_state_cost_wrong_return_raises(iiwa_sphere_env):  # noqa: F811
    class WrongReturn(StateCostIntegralObjective):
        def stateCost(self, values):
            return "x"

    with pytest.raises(OMPLStateCostError, match="stateCost"):
        _solve_state_cost(iiwa_sphere_env, WrongReturn)


def test_state_cost_exception_propagates(iiwa_sphere_env):  # noqa: F811
    """A Python error in stateCost, raised on a planner thread, surfaces from solve (no crash)."""

    class Raises(StateCostIntegralObjective):
        def stateCost(self, values):
            raise ZeroDivisionError("state cost")

    with pytest.raises(ZeroDivisionError, match="state cost"):
        _solve_state_cost(iiwa_sphere_env, Raises)


def test_objective_override_exception_propagates(iiwa_sphere_env):  # noqa: F811
    """A Python error in createOptimizationObjective surfaces as itself, not as RuntimeError."""
    env, joint_names = iiwa_sphere_env

    class Raises(OMPLRealVectorMoveProfile):
        def createOptimizationObjective(self, si, env, manip):
            raise ZeroDivisionError("objective")

    profile = Raises()
    _configure(profile, LONG_PLANNING_TIME_S)
    with pytest.raises(ZeroDivisionError, match="objective"):
        OMPLMotionPlanner(OMPL_NAMESPACE).solve(_request(env, joint_names, profile))


# OMPLSolverConfig.max_solutions default: a never-satisfied objective runs to this many solutions.
DEFAULT_MAX_SOLUTIONS = OMPLSolverConfig().max_solutions
# The strict compare's test cost: any finite positive path length (rad) does.
STRICT_COMPARE_COST = 2.0


class FixedVerdict(MultiOptimizationObjective):
    """Path length x 1, judged by a Python isSatisfied that returns `verdict` and records costs."""

    verdict: object = True

    def __init__(self, si):
        super().__init__(si)
        self.addObjective(PathLengthOptimizationObjective(si), 1.0)
        self.costs: list[float] = []

    def isSatisfied(self, cost):
        self.costs.append(cost.value())
        return self.verdict


class JudgedProfile(OMPLRealVectorMoveProfile):
    """One RRTConnect, optimize, the default max_solutions; the objective is `objective_class(si)`."""

    def __init__(self, objective_class):
        super().__init__()
        self.objective_class = objective_class
        self.objective = None
        self.solver_config.planners = [RRTConnectConfigurator()]
        self.solver_config.planning_time = LONG_PLANNING_TIME_S
        self.solver_config.optimize = True

    def createOptimizationObjective(self, si, env, manip):
        self.objective = self.objective_class(si)
        return self.objective


def _solve_judged(iiwa_sphere_env, objective_class):  # noqa: F811
    env, joint_names = iiwa_sphere_env
    profile = JudgedProfile(objective_class)
    response = OMPLMotionPlanner(OMPL_NAMESPACE).solve(_request(env, joint_names, profile))
    return profile, response


def test_python_is_satisfied_ends_the_loop(iiwa_sphere_env):  # noqa: F811
    profile, response = _solve_judged(iiwa_sphere_env, FixedVerdict)

    assert response.successful, response.message
    assert parse_segment_terminations(response.message) == [
        SegmentTermination(OMPLTerminationReason.OBJECTIVE_SATISFIED, deadline_reached=False)
    ]
    # One planner and one solution: one cost, however often OMPL asks about it.
    (cost,) = set(profile.objective.costs)
    assert math.isfinite(cost)
    assert cost > 0


def test_python_is_satisfied_false_runs_to_the_count(iiwa_sphere_env):  # noqa: F811
    class NeverSatisfied(FixedVerdict):
        verdict = False

    profile, response = _solve_judged(iiwa_sphere_env, NeverSatisfied)

    assert response.successful, response.message
    assert parse_segment_terminations(response.message) == [
        SegmentTermination(OMPLTerminationReason.MAX_SOLUTIONS, deadline_reached=False)
    ]
    # Every solution was judged; since 2.0.2 OMPL asks more than once about each.
    assert len(profile.objective.costs) >= DEFAULT_MAX_SOLUTIONS


def test_python_is_satisfied_wrong_type(iiwa_sphere_env):  # noqa: F811
    class WrongType(FixedVerdict):
        verdict = 1

    with pytest.raises(OMPLIsSatisfiedReturnTypeError, match="isSatisfied"):
        _solve_judged(iiwa_sphere_env, WrongType)


def test_python_is_satisfied_exception_propagates(iiwa_sphere_env):  # noqa: F811
    class Raises(FixedVerdict):
        def isSatisfied(self, cost):
            raise ZeroDivisionError("is satisfied")

    with pytest.raises(ZeroDivisionError, match="is satisfied"):
        _solve_judged(iiwa_sphere_env, Raises)


def test_python_is_satisfied_without_override_is_ompls(iiwa_sphere_env):  # noqa: F811
    """super().isSatisfied is OMPL's strict cost < threshold."""
    checks: dict = {}

    class Delegates(MultiOptimizationObjective):
        def __init__(self, si):
            super().__init__(si)
            self.addObjective(PathLengthOptimizationObjective(si), 1.0)
            self.setCostThreshold(Cost(STRICT_COMPARE_COST))
            above = math.nextafter(STRICT_COMPARE_COST, math.inf)
            checks["at"] = super().isSatisfied(Cost(STRICT_COMPARE_COST))
            checks["one_double_above"] = self.isSatisfied(Cost(above))
            checks["one_double_below"] = self.isSatisfied(
                Cost(math.nextafter(STRICT_COMPARE_COST, -math.inf))
            )

    _solve_judged(iiwa_sphere_env, Delegates)

    assert checks == {"at": False, "one_double_above": False, "one_double_below": True}


def _probe(iiwa_sphere_env, check):  # noqa: F811
    """Run `check(si)` inside createOptimizationObjective, where an si exists; return its result."""
    seen: dict = {}

    class Probe(OMPLRealVectorMoveProfile):
        def createOptimizationObjective(self, si, env, manip):
            seen["result"] = check(si)
            return PathLengthOptimizationObjective(si)

    profile = Probe()
    _configure(profile, LONG_PLANNING_TIME_S)
    env, joint_names = iiwa_sphere_env
    OMPLMotionPlanner(OMPL_NAMESPACE).solve(_request(env, joint_names, profile))
    return seen["result"]


def test_python_is_satisfied_called_from_python_runs_once(iiwa_sphere_env):  # noqa: F811
    """An override calling super() runs once per call from Python, not again through the trampoline."""

    class Counting(MultiOptimizationObjective):
        def __init__(self, si):
            super().__init__(si)
            self.calls = 0

        def isSatisfied(self, cost):
            self.calls += 1
            return super().isSatisfied(cost)

    def check(si):
        objective = Counting(si)
        objective.isSatisfied(Cost(STRICT_COMPARE_COST))
        return objective.calls

    assert _probe(iiwa_sphere_env, check) == 1


def test_first_path_threshold_skips_costs_before_a_path(iiwa_sphere_env):  # noqa: F811
    """An anytime planner asks at +inf before it holds a path; the threshold comes from the first finite cost."""
    from tesseract_robotics.examples.freespace_clearance_objective_example import (
        FirstPathThreshold,
    )

    def check(si):
        objective = FirstPathThreshold(si)
        objective.addObjective(PathLengthOptimizationObjective(si), 1.0)
        before_a_path = objective.isSatisfied(Cost(math.inf))
        at_the_path = objective.isSatisfied(Cost(STRICT_COMPARE_COST))
        return {
            "verdicts": [before_a_path, at_the_path],
            "first_path_cost_rad": objective.first_path_cost_rad,
            "threshold": objective.getCostThreshold().value(),
        }

    assert _probe(iiwa_sphere_env, check) == {
        "verdicts": [False, True],
        "first_path_cost_rad": STRICT_COMPARE_COST,
        "threshold": math.nextafter(STRICT_COMPARE_COST, math.inf),
    }


def test_first_path_threshold_is_set_once_by_two_planner_threads(iiwa_sphere_env):  # noqa: F811
    """Planner threads judge at once (OMPL 2 prices each path they file): one cost sets the threshold.

    The first thread is held while it computes the threshold, and the second judges its own cost
    meanwhile: it must wait, not set the threshold again.
    """
    from tesseract_robotics.examples.freespace_clearance_objective_example import (
        FirstPathThreshold,
    )

    first_cost, second_cost = STRICT_COMPARE_COST, 2.0 * STRICT_COMPARE_COST

    class HeldThreshold(FirstPathThreshold):
        def __init__(self, si):
            super().__init__(si)
            self.set_from: list[float] = []
            self.computing = threading.Event()
            self.second_judged = threading.Event()

        def threshold_for(self, first_cost_rad):
            self.set_from.append(first_cost_rad)
            self.computing.set()
            self.second_judged.wait(SECOND_THREAD_WINDOW_S)
            return super().threshold_for(first_cost_rad)

    def check(si):
        objective = HeldThreshold(si)
        objective.addObjective(PathLengthOptimizationObjective(si), 1.0)

        def second():
            objective.computing.wait()
            objective.isSatisfied(Cost(second_cost))
            objective.second_judged.set()

        thread = threading.Thread(target=second)
        thread.start()
        objective.isSatisfied(Cost(first_cost))
        thread.join()
        return {
            "set_from": objective.set_from,
            "verdicts": objective.verdicts,
            "threshold": objective.getCostThreshold().value(),
        }

    assert _probe(iiwa_sphere_env, check) == {
        "set_from": [first_cost],
        "verdicts": [(first_cost, True), (second_cost, False)],
        "threshold": math.nextafter(first_cost, math.inf),
    }
