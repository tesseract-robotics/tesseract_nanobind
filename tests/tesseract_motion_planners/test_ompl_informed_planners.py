"""BIT*, AIT* and EIT* from Python: enum values, configurator fields, a real plan (#362)."""

import math

import pytest

from tesseract_robotics.collision import CollisionEvaluatorType
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.examples.freespace_clearance_objective_example import (
    OMPL_NODE,
    PROFILE,
    _scene,
    measured_approaches,
    node_info,
)
from tesseract_robotics.motion_planners_ompl import (
    AITstarConfigurator,
    BITstarConfigurator,
    EITstarConfigurator,
    MultiOptimizationObjective,
    OMPLPlannerType,
    OMPLRealVectorMoveProfile,
    OMPLTerminationReason,
    PathLengthOptimizationObjective,
    RNG_setSeed,
    terminationReasonFromString,
    toString,
)
from tesseract_robotics.motion_planners_ompl.termination import parse_segment_terminations
from tesseract_robotics.planning import TaskComposer
from tesseract_robotics.planning.profiles import (
    OMPL_CONTACT_MARGIN_M,
    OMPL_DEFAULT_NAMESPACE,
    create_ompl_planner_configurators,
)

from .ompl_helpers import run_child

pytestmark = pytest.mark.ompl

# Any seed: it makes a run repeatable within one build only (the draw differs across standard
# libraries); nothing asserts what it draws. The oracle is the plan's own clearance and verdicts.
TEST_SEED = 1
R = OMPLTerminationReason
# s; the clearance example's planning_time on this scene. These planners optimize until it ends.
SWEEP_PLANNING_TIME_S = 10.0
# The sweep plans one segment, and the profile builds one objective per segment.
SWEEP_OBJECTIVE_BUILDS = 1

# Defaults of ompl_planner_configurator.h.
BIT_FIELDS = {
    "rewire_factor": 1.1,
    "average_num_of_allowed_failed_attempts_when_sampling": 2,
    "samples_per_batch": 100,
    "use_k_nearest": True,
    "pruning": True,
    "prune_threshold_fraction": 0.05,
    "just_in_time_sampling": False,
    "drop_samples_on_prune": False,
    "stop_on_soln_improvement": False,
    "consider_approximate_solutions": False,
}
AIT_FIELDS = {
    "batch_size": 100,
    "rewire_factor": 1.0,
    "track_approximate_solutions": True,
    "enable_pruning": True,
    "use_k_nearest": True,
    "max_number_of_goals": 10,
}
EIT_FIELDS = {
    "batch_size": 100,
    "initial_number_of_sparse_collision_checks": 1,
    "radius_factor": 1.001,
    "suboptimality_factor": float("inf"),
    "enable_pruning": True,
    "track_approximate_solutions": True,
    "use_k_nearest": True,
    "max_number_of_goals": 1,
}
INFORMED = [
    (BITstarConfigurator, OMPLPlannerType.BITstar, BIT_FIELDS),
    (AITstarConfigurator, OMPLPlannerType.AITstar, AIT_FIELDS),
    (EITstarConfigurator, OMPLPlannerType.EITstar, EIT_FIELDS),
]
# A value that differs from `default` and fits the field's type.
_FLOAT_FIELD_VALUE = 0.25
_INT_FIELD_INCREMENT = 3


def _other_value(default):
    if isinstance(default, bool):
        return not default
    if isinstance(default, int):
        return default + _INT_FIELD_INCREMENT
    return _FLOAT_FIELD_VALUE


@pytest.mark.parametrize(
    ("planner_type", "value"),
    [
        (OMPLPlannerType.BITstar, 14),
        (OMPLPlannerType.AITstar, 15),
        (OMPLPlannerType.EITstar, 16),
    ],
    ids=["BITstar", "AITstar", "EITstar"],
)
def test_planner_type_values(planner_type, value):
    assert planner_type.value == value


@pytest.mark.parametrize(
    ("cls", "planner_type", "fields"), INFORMED, ids=["BITstar", "AITstar", "EITstar"]
)
def test_configurator_fields(cls, planner_type, fields):
    configurator = cls()
    assert configurator.getType() == planner_type
    for name, default in fields.items():
        assert getattr(configurator, name) == default, name
        value = _other_value(default)
        setattr(configurator, name, value)
        assert getattr(configurator, name) == value, name


def test_configurators_by_name():
    configurators = create_ompl_planner_configurators(planners=["BITstar", "AITstar", "EITstar"])
    assert [type(configurator) for configurator in configurators] == [
        BITstarConfigurator,
        AITstarConfigurator,
        EITstarConfigurator,
    ]


class VerdictRecordingObjective(MultiOptimizationObjective):
    """Path length x 1, recording the planner's verdicts: (cost, OMPL's own verdict).

    An anytime planner asks inside its solve on every iteration; a call is recorded only when it
    differs from the last one recorded, so the list stays small.
    """

    def __init__(self, si):
        super().__init__(si)
        self.addObjective(PathLengthOptimizationObjective(si), 1.0)
        self.verdicts: list[tuple[float, bool]] = []

    def isSatisfied(self, cost):
        verdict = super().isSatisfied(cost)
        entry = (cost.value(), verdict)
        if not self.verdicts or self.verdicts[-1] != entry:
            self.verdicts.append(entry)
        return verdict


class ObservedProfile(OMPLRealVectorMoveProfile):
    """A recording length objective, counting its builds: a build shows the planner used this profile.

    A profile key that doesn't match would plan with the default profile's RRTConnect instead,
    and the plan would still succeed.
    """

    def __init__(self):
        super().__init__()
        self.objective_builds = 0
        self.objective: VerdictRecordingObjective | None = None

    def createOptimizationObjective(self, si, env, manip):
        self.objective_builds += 1
        self.objective = VerdictRecordingObjective(si)
        return self.objective


def _child_six_cube_sweep(planner: str, seed: int, profile_key: str = PROFILE) -> dict:
    RNG_setSeed(seed)
    robot, program = _scene()
    profile = ObservedProfile()
    profile.solver_config.planners = create_ompl_planner_configurators(planners=[planner])
    profile.solver_config.planning_time = SWEEP_PLANNING_TIME_S
    profile.contact_manager_config.default_margin = OMPL_CONTACT_MARGIN_M
    # EIT* requires a discrete motion validator; the other two plan under the same check.
    profile.collision_check_config.type = CollisionEvaluatorType.LVS_DISCRETE
    profiles = ProfileDictionary()
    profiles.addProfile(OMPL_DEFAULT_NAMESPACE, profile_key, profile)

    result = TaskComposer.from_config().plan(
        robot, program, pipeline="OMPLPipeline", profiles=profiles
    )
    if not result.successful:
        return {"successful": False, "message": result.message}
    segments = parse_segment_terminations(node_info(result, OMPL_NODE).status_message)
    return {
        "successful": True,
        "message": result.message,
        "objective_builds": profile.objective_builds,
        "planners": [c.getType().name for c in profile.solver_config.planners],
        "segments": [[toString(s.reason), s.deadline_reached] for s in segments],
        "verdicts": profile.objective.verdicts,
        "distances_m": [c.distance_m for c in measured_approaches(robot, result)],
    }


@pytest.mark.planning
@pytest.mark.parametrize("planner", ["BITstar", "AITstar", "EITstar"])
def test_plans_six_cube_sweep(planner):
    """A false green about the path is what this catches: the path's clearance is measured.

    Nothing bound reports the planner a solve created. What shows the planner ran is that the
    solve used this profile, whose only planner is the requested one. Which cubes the path passes
    is the draw's, so the oracle is the contract: every cube in reach is clear, and the reason
    follows the planner's own verdicts.
    """
    child = run_child(__name__, "_child_six_cube_sweep", planner, TEST_SEED)
    assert child["successful"], child["message"]
    assert child["objective_builds"] == SWEEP_OBJECTIVE_BUILDS, "another profile planned"
    assert child["planners"] == [planner]
    print(f"{planner}: closest approach per cube in reach (m): {child['distances_m']}")
    assert child["distances_m"], "no cube within reach of the path"
    assert all(distance > 0.0 for distance in child["distances_m"]), child["distances_m"]

    verdicts = child["verdicts"]
    assert verdicts, "the planner judged no cost"
    # An anytime planner asks before it holds a path, at +inf; once it has one, every cost is finite.
    costs = [cost for cost, _verdict in verdicts]
    first_finite = next((i for i, cost in enumerate(costs) if math.isfinite(cost)), len(costs))
    assert first_finite < len(costs), verdicts
    assert all(math.isinf(cost) for cost in costs[:first_finite]), verdicts
    assert all(math.isfinite(cost) and cost > 0.0 for cost in costs[first_finite:]), verdicts
    ((token, deadline_reached),) = child["segments"]
    reason = terminationReasonFromString(token)
    if verdicts[-1][1]:
        assert reason == R.OBJECTIVE_SATISFIED, (token, verdicts)
    else:
        assert reason in (R.MAX_SOLUTIONS, R.TIME_LIMIT), (token, verdicts)
        if reason == R.TIME_LIMIT:
            assert deadline_reached, child["segments"]
