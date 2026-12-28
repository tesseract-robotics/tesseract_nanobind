"""tesseract_motion_planners_ompl Python bindings"""

from collections.abc import Sequence
import enum

import tesseract_robotics.collision
import tesseract_robotics.command_language
import tesseract_robotics.motion_planners


def isObjectiveCallbackFor(executor: object) -> bool:
    """
    Whether this OMPL objective callback is running for the given Taskflow executor.
    """

class OMPLObjectiveReturnTypeError(TypeError):
    pass

class OMPLStateCostError(TypeError):
    pass

class OMPLStateSpaceTypeError(TypeError):
    pass

class OMPLIsSatisfiedReturnTypeError(TypeError):
    pass

class PlannerValidatorIncompatibleError(RuntimeError):
    pass

class ClearanceDistanceOutOfRangeError(ValueError):
    pass

class ClearanceCollisionTypeError(ValueError):
    pass

class SpaceInformation:
    """
    The planning problem's OMPL space information (opaque). The objectives are built on it.
    """

class Cost:
    """An OMPL cost value"""

    def __init__(self, value: float = 0.0) -> None: ...

    def value(self) -> float: ...

    def __float__(self) -> float: ...

    def __repr__(self) -> str: ...

class OptimizationObjective:
    """
    Base of the OMPL optimization objectives. The planner's optimize loop ends once the best exact solution meets one of: isSatisfied(its cost); OMPLSolverConfig.cost_threshold; OMPLSolverConfig.cost_convergence; OMPLSolverConfig.max_solutions; or at OMPLSolverConfig.planning_time. OMPLTerminationReason names the criterion met.
    """

    def isSatisfied(self, cost: Cost) -> bool:
        """True if cost is better than the cost threshold"""

    def getCostThreshold(self) -> Cost: ...

    def setCostThreshold(self, cost: Cost) -> None: ...

    def getDescription(self) -> str: ...

class PathLengthOptimizationObjective(OptimizationObjective):
    """Joint-space path length (the planner's default objective)"""

    def __init__(self, si: SpaceInformation) -> None: ...

class MaximizeMinClearanceObjective(OptimizationObjective):
    """
    Stand-alone, a max-min: a path's cost is the smallest clearance the state validity checker reports along it, and a larger cost is better. Inside a MultiOptimizationObjective it isn't one: each motion contributes that motion's minimum, and the Multi sums them over the path. With RRTConnect the term decides when the optimize loop stops, never which path returns. Needs clearance_distance > 0 on the profile: at 0 every state reports 0. The constructor's cost threshold, +inf, is never satisfied; set one with setCostThreshold.
    """

    def __init__(self, si: SpaceInformation) -> None: ...

class MechanicalWorkOptimizationObjective(OptimizationObjective):
    """Mechanical work along the path, plus a small path-length term"""

    def __init__(self, si: SpaceInformation, path_length_weight: float = 1e-05) -> None: ...

class StateCostIntegralObjective(OptimizationObjective):
    """
    Integral of a per-state cost along the path. Subclass it and override stateCost(self, values) -> float, where values holds the state's joint positions (rad or m per joint); the planner's thread takes the GIL for every call. Without an override the cost of every state is 1, so the integral is path length.
    """

    def __init__(self, si: SpaceInformation, enable_motion_cost_interpolation: bool = False) -> None: ...

    def isMotionCostInterpolationEnabled(self) -> bool: ...

class MultiOptimizationObjective(OptimizationObjective):
    """
    Weighted sum of objectives. Subclass it and override isSatisfied(self, cost) -> bool to judge the planner's own price of a path; the planner's thread takes the GIL for every call, and a non-bool result raises OMPLIsSatisfiedReturnTypeError. Without an override, or through super(), OMPL's strict cost < threshold applies.
    """

    def __init__(self, si: SpaceInformation) -> None: ...

    def isSatisfied(self, cost: Cost) -> bool:
        """OMPL's strict test: cost is better than the cost threshold"""

    def addObjective(self, objective: OptimizationObjective, weight: float) -> None: ...

    def getObjectiveCount(self) -> int: ...

    def getObjectiveWeight(self, index: int) -> float: ...

    def setObjectiveWeight(self, index: int, weight: float) -> None: ...

class OMPLTerminationReason(enum.Enum):
    """
    Which criterion the solution returned for a planned segment satisfies; its token is the member's name. With optimize, the strongest that holds for the returned exact solution, in the order OBJECTIVE_SATISFIED, COST_THRESHOLD, COST_CONVERGED, MAX_SOLUTIONS, whether or not the solve ran to planning_time; TIME_LIMIT when none holds. Only an exact solution meets a criterion. FIRST_SOLUTION without optimize; NO_OBJECTIVE when the problem has no objective. Whether the deadline was reached is a separate fact: each entry of the response message is '<TOKEN> deadline_reached=<true|false>'.
    """

    FIRST_SOLUTION = 0

    NO_OBJECTIVE = 1

    OBJECTIVE_SATISFIED = 2

    COST_THRESHOLD = 3

    COST_CONVERGED = 4

    MAX_SOLUTIONS = 5

    TIME_LIMIT = 6

def toString(reason: OMPLTerminationReason) -> str:
    """The token of a termination reason: its member name"""

def terminationReasonFromString(token: str) -> OMPLTerminationReason:
    """
    The termination reason a token names. Raises ValueError if it names none.
    """

class OMPLCostConvergence:
    """
    End the optimize loop once the moving average of the best path cost stops changing. Fed every exact solution a planner reports through OMPL's intermediate-solution callback (RRTstar, BITstar, AITstar, EITstar), and the solve ends as soon as it converges; a planner that reports nothing is fed its best exact cost once per solve. Checked at solve, not at assignment. With r the new cost over the moving average so far, a positive average fires on a full window exactly when 1 - window x epsilon < r < 1 + window x epsilon: the default's window x epsilon = 1 lets it fire at the tenth solve, without a stall, and a smaller epsilon is what discriminates. A non-positive average never fires, so an objective with non-positive costs doesn't converge this way. Fields are read-only: construct a new OMPLCostConvergence and assign it.
    """

    def __init__(self, solutions_window: int = 10, epsilon: float = 0.1) -> None: ...

    @property
    def solutions_window(self) -> int:
        """
        Solutions the moving average spans, and the minimum before convergence can be declared. Must be at least 1.
        """

    @property
    def epsilon(self) -> float:
        """
        Relative change of the moving average below which the cost has converged (dimensionless). Must be positive and finite.
        """

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

class OMPLSolverConfig:
    def __init__(self) -> None: ...

    @property
    def planning_time(self) -> float:
        """Max planning time allowed in seconds (default: 5.0)"""

    @planning_time.setter
    def planning_time(self, arg: float, /) -> None: ...

    @property
    def max_solutions(self) -> int:
        """
        With optimize, the loop stops between solves once the problem holds this many solutions, an exact one among them, after a solve that returned before planning_time, and reports MAX_SOLUTIONS (default: 10). A solve that ran to the deadline never reports it, whatever the count.
        """

    @max_solutions.setter
    def max_solutions(self, arg: int, /) -> None: ...

    @property
    def simplify(self) -> bool:
        """Simplify trajectory (default: false). Ignores n_output_states if true."""

    @simplify.setter
    def simplify(self, arg: bool, /) -> None: ...

    @property
    def simplify_time(self) -> float:
        """
        Max time in seconds to spend simplifying when simplify is true (default: 0.0). <= 0 runs simplification to completion (unbounded); > 0 time-bounds it.
        """

    @simplify_time.setter
    def simplify_time(self, arg: float, /) -> None: ...

    @property
    def optimize(self) -> bool:
        """Use all planning time to optimize trajectory (default: true)"""

    @optimize.setter
    def optimize(self, arg: bool, /) -> None: ...

    @property
    def cost_threshold(self) -> float | None:
        """
        End the solve once the best exact solution's cost is at least as good as this value (objective cost units), reporting COST_THRESHOLD whether or not the solve ran to planning_time (default: None). Requires optimize and must be finite; both are checked at solve.
        """

    @cost_threshold.setter
    def cost_threshold(self, arg: float | None, /) -> None: ...

    @property
    def cost_convergence(self) -> OMPLCostConvergence | None:
        """
        End the optimize loop once the best path cost converges, reporting COST_CONVERGED whether convergence cut the solve short or the deadline ended it (default: None). Requires optimize; checked at solve. The getter returns a value and the fields are read-only, so cfg.cost_convergence.epsilon = x raises AttributeError, set or unset: construct a new OMPLCostConvergence and assign it, or assign None.
        """

    @cost_convergence.setter
    def cost_convergence(self, arg: OMPLCostConvergence | None, /) -> None: ...

    def addPlanner(self, planner: OMPLPlannerConfigurator) -> None:
        """Add a planner configurator (each runs in parallel)"""

    def clearPlanners(self) -> None:
        """Clear all planners"""

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

    @property
    def planners(self) -> list[OMPLPlannerConfigurator]:
        """
        Planner configurators, one parallel planner each. The list is copied on access; its configurators are shared with the config, so editing one edits the config. Assign a new list (or use addPlanner/clearPlanners) to change which planners it holds.
        """

    @planners.setter
    def planners(self, arg: Sequence[OMPLPlannerConfigurator], /) -> None: ...

class OMPLPlannerType(enum.Enum):
    SBL = 0

    EST = 1

    LBKPIECE1 = 2

    BKPIECE1 = 3

    KPIECE1 = 4

    BiTRRT = 5

    RRT = 6

    RRTConnect = 7

    RRTstar = 8

    TRRT = 9

    PRM = 10

    PRMstar = 11

    LazyPRMstar = 12

    SPARS = 13

    BITstar = 14

    AITstar = 15

    EITstar = 16

class OMPLPlannerConfigurator:
    def getType(self) -> OMPLPlannerType: ...

class SBLConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def range(self) -> float: ...

    @range.setter
    def range(self, arg: float, /) -> None: ...

class ESTConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def range(self) -> float: ...

    @range.setter
    def range(self, arg: float, /) -> None: ...

    @property
    def goal_bias(self) -> float: ...

    @goal_bias.setter
    def goal_bias(self, arg: float, /) -> None: ...

class LBKPIECE1Configurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def range(self) -> float: ...

    @range.setter
    def range(self, arg: float, /) -> None: ...

    @property
    def border_fraction(self) -> float: ...

    @border_fraction.setter
    def border_fraction(self, arg: float, /) -> None: ...

    @property
    def min_valid_path_fraction(self) -> float: ...

    @min_valid_path_fraction.setter
    def min_valid_path_fraction(self, arg: float, /) -> None: ...

class BKPIECE1Configurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def range(self) -> float: ...

    @range.setter
    def range(self, arg: float, /) -> None: ...

    @property
    def border_fraction(self) -> float: ...

    @border_fraction.setter
    def border_fraction(self, arg: float, /) -> None: ...

    @property
    def failed_expansion_score_factor(self) -> float: ...

    @failed_expansion_score_factor.setter
    def failed_expansion_score_factor(self, arg: float, /) -> None: ...

    @property
    def min_valid_path_fraction(self) -> float: ...

    @min_valid_path_fraction.setter
    def min_valid_path_fraction(self, arg: float, /) -> None: ...

class KPIECE1Configurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def range(self) -> float: ...

    @range.setter
    def range(self, arg: float, /) -> None: ...

    @property
    def goal_bias(self) -> float: ...

    @goal_bias.setter
    def goal_bias(self, arg: float, /) -> None: ...

    @property
    def border_fraction(self) -> float: ...

    @border_fraction.setter
    def border_fraction(self, arg: float, /) -> None: ...

    @property
    def failed_expansion_score_factor(self) -> float: ...

    @failed_expansion_score_factor.setter
    def failed_expansion_score_factor(self, arg: float, /) -> None: ...

    @property
    def min_valid_path_fraction(self) -> float: ...

    @min_valid_path_fraction.setter
    def min_valid_path_fraction(self, arg: float, /) -> None: ...

class BiTRRTConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def range(self) -> float: ...

    @range.setter
    def range(self, arg: float, /) -> None: ...

    @property
    def temp_change_factor(self) -> float: ...

    @temp_change_factor.setter
    def temp_change_factor(self, arg: float, /) -> None: ...

    @property
    def cost_threshold(self) -> float: ...

    @cost_threshold.setter
    def cost_threshold(self, arg: float, /) -> None: ...

    @property
    def init_temperature(self) -> float: ...

    @init_temperature.setter
    def init_temperature(self, arg: float, /) -> None: ...

    @property
    def frontier_threshold(self) -> float: ...

    @frontier_threshold.setter
    def frontier_threshold(self, arg: float, /) -> None: ...

    @property
    def frontier_node_ratio(self) -> float: ...

    @frontier_node_ratio.setter
    def frontier_node_ratio(self, arg: float, /) -> None: ...

class RRTConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def range(self) -> float: ...

    @range.setter
    def range(self, arg: float, /) -> None: ...

    @property
    def goal_bias(self) -> float: ...

    @goal_bias.setter
    def goal_bias(self, arg: float, /) -> None: ...

class RRTConnectConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def range(self) -> float: ...

    @range.setter
    def range(self, arg: float, /) -> None: ...

class RRTstarConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def range(self) -> float: ...

    @range.setter
    def range(self, arg: float, /) -> None: ...

    @property
    def goal_bias(self) -> float: ...

    @goal_bias.setter
    def goal_bias(self, arg: float, /) -> None: ...

    @property
    def delay_collision_checking(self) -> bool: ...

    @delay_collision_checking.setter
    def delay_collision_checking(self, arg: bool, /) -> None: ...

class TRRTConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def range(self) -> float: ...

    @range.setter
    def range(self, arg: float, /) -> None: ...

    @property
    def goal_bias(self) -> float: ...

    @goal_bias.setter
    def goal_bias(self, arg: float, /) -> None: ...

    @property
    def temp_change_factor(self) -> float: ...

    @temp_change_factor.setter
    def temp_change_factor(self, arg: float, /) -> None: ...

    @property
    def init_temperature(self) -> float: ...

    @init_temperature.setter
    def init_temperature(self, arg: float, /) -> None: ...

    @property
    def frontier_threshold(self) -> float: ...

    @frontier_threshold.setter
    def frontier_threshold(self, arg: float, /) -> None: ...

    @property
    def frontier_node_ratio(self) -> float: ...

    @frontier_node_ratio.setter
    def frontier_node_ratio(self, arg: float, /) -> None: ...

class PRMConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def max_nearest_neighbors(self) -> int: ...

    @max_nearest_neighbors.setter
    def max_nearest_neighbors(self, arg: int, /) -> None: ...

class PRMstarConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

class LazyPRMstarConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

class SPARSConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def max_failures(self) -> int: ...

    @max_failures.setter
    def max_failures(self, arg: int, /) -> None: ...

    @property
    def dense_delta_fraction(self) -> float: ...

    @dense_delta_fraction.setter
    def dense_delta_fraction(self, arg: float, /) -> None: ...

    @property
    def sparse_delta_fraction(self) -> float: ...

    @sparse_delta_fraction.setter
    def sparse_delta_fraction(self, arg: float, /) -> None: ...

    @property
    def stretch_factor(self) -> float: ...

    @stretch_factor.setter
    def stretch_factor(self, arg: float, /) -> None: ...

class BITstarConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def rewire_factor(self) -> float: ...

    @rewire_factor.setter
    def rewire_factor(self, arg: float, /) -> None: ...

    @property
    def average_num_of_allowed_failed_attempts_when_sampling(self) -> int: ...

    @average_num_of_allowed_failed_attempts_when_sampling.setter
    def average_num_of_allowed_failed_attempts_when_sampling(self, arg: int, /) -> None: ...

    @property
    def samples_per_batch(self) -> int: ...

    @samples_per_batch.setter
    def samples_per_batch(self, arg: int, /) -> None: ...

    @property
    def use_k_nearest(self) -> bool: ...

    @use_k_nearest.setter
    def use_k_nearest(self, arg: bool, /) -> None: ...

    @property
    def pruning(self) -> bool: ...

    @pruning.setter
    def pruning(self, arg: bool, /) -> None: ...

    @property
    def prune_threshold_fraction(self) -> float: ...

    @prune_threshold_fraction.setter
    def prune_threshold_fraction(self, arg: float, /) -> None: ...

    @property
    def just_in_time_sampling(self) -> bool: ...

    @just_in_time_sampling.setter
    def just_in_time_sampling(self, arg: bool, /) -> None: ...

    @property
    def drop_samples_on_prune(self) -> bool: ...

    @drop_samples_on_prune.setter
    def drop_samples_on_prune(self, arg: bool, /) -> None: ...

    @property
    def stop_on_soln_improvement(self) -> bool: ...

    @stop_on_soln_improvement.setter
    def stop_on_soln_improvement(self, arg: bool, /) -> None: ...

    @property
    def consider_approximate_solutions(self) -> bool: ...

    @consider_approximate_solutions.setter
    def consider_approximate_solutions(self, arg: bool, /) -> None: ...

class AITstarConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def batch_size(self) -> int: ...

    @batch_size.setter
    def batch_size(self, arg: int, /) -> None: ...

    @property
    def rewire_factor(self) -> float: ...

    @rewire_factor.setter
    def rewire_factor(self, arg: float, /) -> None: ...

    @property
    def track_approximate_solutions(self) -> bool: ...

    @track_approximate_solutions.setter
    def track_approximate_solutions(self, arg: bool, /) -> None: ...

    @property
    def enable_pruning(self) -> bool: ...

    @enable_pruning.setter
    def enable_pruning(self, arg: bool, /) -> None: ...

    @property
    def use_k_nearest(self) -> bool: ...

    @use_k_nearest.setter
    def use_k_nearest(self, arg: bool, /) -> None: ...

    @property
    def max_number_of_goals(self) -> int: ...

    @max_number_of_goals.setter
    def max_number_of_goals(self, arg: int, /) -> None: ...

class EITstarConfigurator(OMPLPlannerConfigurator):
    def __init__(self) -> None: ...

    @property
    def batch_size(self) -> int: ...

    @batch_size.setter
    def batch_size(self, arg: int, /) -> None: ...

    @property
    def initial_number_of_sparse_collision_checks(self) -> int: ...

    @initial_number_of_sparse_collision_checks.setter
    def initial_number_of_sparse_collision_checks(self, arg: int, /) -> None: ...

    @property
    def radius_factor(self) -> float: ...

    @radius_factor.setter
    def radius_factor(self, arg: float, /) -> None: ...

    @property
    def suboptimality_factor(self) -> float: ...

    @suboptimality_factor.setter
    def suboptimality_factor(self, arg: float, /) -> None: ...

    @property
    def enable_pruning(self) -> bool: ...

    @enable_pruning.setter
    def enable_pruning(self, arg: bool, /) -> None: ...

    @property
    def track_approximate_solutions(self) -> bool: ...

    @track_approximate_solutions.setter
    def track_approximate_solutions(self, arg: bool, /) -> None: ...

    @property
    def use_k_nearest(self) -> bool: ...

    @use_k_nearest.setter
    def use_k_nearest(self, arg: bool, /) -> None: ...

    @property
    def max_number_of_goals(self) -> int: ...

    @max_number_of_goals.setter
    def max_number_of_goals(self, arg: int, /) -> None: ...

class OMPLMoveProfile(tesseract_robotics.command_language.Profile):
    def getKey(self) -> int: ...

    @staticmethod
    def createKey() -> int: ...

    def createSolverConfig(self) -> OMPLSolverConfig:
        """The solver config the planner uses for this profile"""

class OMPLRealVectorMoveProfile(OMPLMoveProfile):
    def __init__(self) -> None: ...

    @property
    def solver_config(self) -> OMPLSolverConfig:
        """The OMPL parallel planner solver config"""

    @solver_config.setter
    def solver_config(self, arg: OMPLSolverConfig, /) -> None: ...

    @property
    def contact_manager_config(self) -> tesseract_robotics.collision.ContactManagerConfig:
        """The contact manager configuration (collision margins)"""

    @contact_manager_config.setter
    def contact_manager_config(self, arg: tesseract_robotics.collision.ContactManagerConfig, /) -> None: ...

    @property
    def collision_check_config(self) -> tesseract_robotics.collision.CollisionCheckConfig:
        """The collision check configuration"""

    @collision_check_config.setter
    def collision_check_config(self, arg: tesseract_robotics.collision.CollisionCheckConfig, /) -> None: ...

    @property
    def clearance_distance(self) -> float:
        """
        Reporting distance (m) of the state collision validator's clearance(); 0 (default) means not computed. Checked at solve: a value that is negative or not finite raises ClearanceDistanceOutOfRangeError, and a value > 0 with a collision_check_config.type other than DISCRETE or LVS_DISCRETE raises ClearanceCollisionTypeError. Both derive from ValueError.
        """

    @clearance_distance.setter
    def clearance_distance(self, arg: float, /) -> None: ...

    def __eq__(self, other: object, /) -> bool: ...

    def __ne__(self, other: object, /) -> bool: ...

    __hash__: None = None

    @staticmethod
    def from_yaml(config: str) -> OMPLRealVectorMoveProfile:
        """
        Construct the profile from its YAML config text; malformed YAML raises ValueError.

        Nested sub-configs are replaced, not merged: a key naming one rebuilds it from that struct's own defaults, so fields left out lose the profile's values. This is per struct; here `solver_config:` starts with no planners (OMPLSolverConfig() holds none).
        """

class OMPLMotionPlanner(tesseract_robotics.motion_planners.MotionPlanner):
    def __init__(self, name: str) -> None: ...

def RNG_setSeed(seed: int) -> None:
    """
    Seed OMPL's global RNG seed generator for reproducible planning.

    Samplers created after this call draw deterministic seeds, so repeated solve()
    calls produce identical paths. Re-seeding after planning has started logs an
    OMPL error (harmless: only pre-existing RNG instances stay nondeterministic).
    A seed of 0 is rejected once generation has started.
    """

def RNG_getSeed() -> int:
    """
    Get the first seed used by OMPL's RNG seed generator.

    Log this value to make a stochastic planning failure reproducible by passing
    it to RNG_setSeed in a subsequent run.
    """
