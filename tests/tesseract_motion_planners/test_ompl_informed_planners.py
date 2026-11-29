"""BIT*, AIT* and EIT* from Python: enum values, configurator fields, a real plan (#362)."""

import pytest

from tesseract_robotics.collision import CollisionEvaluatorType
from tesseract_robotics.command_language import ProfileDictionary
from tesseract_robotics.examples.freespace_clearance_objective_example import (
    CUBES,
    PROFILE,
    _scene,
    closest_approaches,
)
from tesseract_robotics.motion_planners_ompl import (
    AITstarConfigurator,
    BITstarConfigurator,
    EITstarConfigurator,
    OMPLPlannerType,
    OMPLRealVectorMoveProfile,
    PathLengthOptimizationObjective,
    RNG_setSeed,
)
from tesseract_robotics.planning import TaskComposer
from tesseract_robotics.planning.profiles import (
    OMPL_CONTACT_MARGIN_M,
    OMPL_DEFAULT_NAMESPACE,
    create_ompl_planner_configurators,
)

from .ompl_helpers import run_child

pytestmark = pytest.mark.ompl

# Any seed: the oracle is the plan's own clearance, not a stream.
TEST_SEED = 1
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


class ObservedProfile(OMPLRealVectorMoveProfile):
    """The default objective, counting its builds: a build shows the planner used this profile.

    A profile key that doesn't match would plan with the default profile's RRTConnect instead,
    and the plan would still succeed.
    """

    def __init__(self):
        super().__init__()
        self.objective_builds = 0

    def createOptimizationObjective(self, si, env, manip):
        self.objective_builds += 1
        return PathLengthOptimizationObjective(si)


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

    return {
        "successful": result.successful,
        "message": result.message,
        "objective_builds": profile.objective_builds,
        "planners": [c.getType().name for c in profile.solver_config.planners],
        "distances_m": (
            [c.distance_m for c in closest_approaches(robot, result)] if result.successful else []
        ),
    }


@pytest.mark.planning
@pytest.mark.parametrize("planner", ["BITstar", "AITstar", "EITstar"])
def test_plans_six_cube_sweep(planner):
    """A false green about the path is what this catches: the path's clearance is measured.

    Nothing bound reports the planner a solve created. What shows the planner ran is that the
    solve used this profile, whose only planner is the requested one.
    """
    child = run_child(__name__, "_child_six_cube_sweep", planner, TEST_SEED)
    assert child["successful"], child["message"]
    assert child["objective_builds"] == SWEEP_OBJECTIVE_BUILDS, "another profile planned"
    assert child["planners"] == [planner]
    print(f"{planner}: closest approach per cube (m): {child['distances_m']}")
    assert len(child["distances_m"]) == len(CUBES)
    assert all(distance > 0.0 for distance in child["distances_m"]), child["distances_m"]
