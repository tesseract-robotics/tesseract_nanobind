/**
 * @file motion_planners_ompl.cpp
 * @brief nanobind bindings for tesseract_motion_planners OMPL
 */

#include "tesseract_nb.h"
#include "tesseract_nb_yaml.h"

// tesseract_motion_planners core (for PlannerRequest/Response)
#include <tesseract/motion_planners/types.h>

// tesseract_common (Profile, ProfileDictionary)
#include <tesseract/common/profile.h>
#include <tesseract/common/profile_dictionary.h>

// tesseract_motion_planners OMPL
#include <tesseract/motion_planners/ompl/clearance_errors.h>
#include <tesseract/motion_planners/ompl/ompl_motion_planner.h>
#include <tesseract/motion_planners/ompl/ompl_planner_configurator.h>
#include <tesseract/motion_planners/ompl/ompl_solver_config.h>
#include <tesseract/motion_planners/ompl/planner_validator_compatibility.h>
#include <tesseract/motion_planners/ompl/profile/ompl_real_vector_move_profile.h>

// tesseract_collision for CollisionCheckConfig
#include <tesseract/collision/types.h>

// OMPL global RNG (seeding for reproducible planning)
#include <ompl/util/RandomNumbers.h>

// OMPL optimization objectives (#362): built in Python, handed to the planner through
// OMPLRealVectorMoveProfile::createOptimizationObjective
#include <ompl/base/Cost.h>
#include <ompl/base/OptimizationObjective.h>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/objectives/MaximizeMinClearanceObjective.h>
#include <ompl/base/objectives/MechanicalWorkOptimizationObjective.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/objectives/StateCostIntegralObjective.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>

#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/joint_group.h>

namespace tp = tesseract::motion_planners;
namespace tc = tesseract::common;
namespace ob = ompl::base;

namespace {

// [dimensionless, work per unit path length] OMPL's default path-length weight of
// MechanicalWorkOptimizationObjective (MechanicalWorkOptimizationObjective.h constructor default):
// a default argument, which C++ exposes as no symbol, so it is restated here for the keyword.
constexpr double MECHANICAL_WORK_PATH_LENGTH_WEIGHT_DEFAULT = 0.00001;

// A Python override of createOptimizationObjective returned something other than an
// OptimizationObjective (or None).
struct ObjectiveReturnTypeError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// A Python stateCost override returned something other than a float.
struct StateCostReturnTypeError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// A Python stateCost override reads the state as joint values, which needs a
// RealVectorStateSpace (the space OMPLRealVectorMoveProfile plans in).
struct StateSpaceTypeError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// Python subclasses of StateCostIntegralObjective override stateCost(values) -> float, where
// values holds the state's joint positions (an owned copy). The ticket takes the GIL: the
// planner calls stateCost while pricing paths, with the GIL released by solve, possibly on a
// planner thread. A Python error propagates as a C++ exception from that call. Without an
// override the C++ stateCost (Cost(1)) applies, so the integral is path length.
class PyStateCostIntegralObjective : public ob::StateCostIntegralObjective {
public:
    NB_TRAMPOLINE(ob::StateCostIntegralObjective);

    PyStateCostIntegralObjective(const ob::SpaceInformationPtr& si, bool enable_motion_cost_interpolation)
        : ob::StateCostIntegralObjective(si, enable_motion_cost_interpolation) {
        if (si->getStateSpace()->getType() != ob::STATE_SPACE_REAL_VECTOR)
            throw StateSpaceTypeError(
                "StateCostIntegralObjective.stateCost needs a RealVectorStateSpace; the planning space "
                "'" + si->getStateSpace()->getName() + "' is not one");
    }

    ob::Cost stateCost(const ob::State* s) const override {
        nb::detail::ticket t(nb_trampoline, "stateCost", nb::detail::str_hash("stateCost"), false);
        if (!t.key.is_valid())
            return ob::StateCostIntegralObjective::stateCost(s);
        const std::size_t dof = si_->getStateDimension();
        const double* src = s->as<ob::RealVectorStateSpace::StateType>()->values;
        auto* values = new double[dof];
        std::copy(src, src + dof, values);
        nb::capsule owner(values, [](void* p) noexcept { delete[] static_cast<double*>(p); });
        nb::ndarray<double, nb::numpy, nb::ndim<1>> array(values, { dof }, owner);
        nb::object result = nb_trampoline.base().attr(t.key)(array);
        if (!nb::isinstance<nb::float_>(result))
            throw StateCostReturnTypeError(
                "StateCostIntegralObjective.stateCost must return a float, not " +
                std::string(nb::type_name(result.type()).c_str()));
        return ob::Cost(nb::cast<double>(result));
    }
};

// A Python isSatisfied override returned something other than a bool.
struct IsSatisfiedReturnTypeError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// Python subclasses of MultiOptimizationObjective override isSatisfied(cost) -> bool, which the
// planner's optimize loop calls with its own price of the best exact solution (and an anytime
// planner may call inside its solve). The ticket takes the GIL: the planner calls it with the GIL
// released by solve, possibly on a planner thread. A Python error propagates as a C++ exception
// from that call. Without an override OMPL's strict cost < threshold applies.
class PyMultiOptimizationObjective : public ob::MultiOptimizationObjective {
public:
    NB_TRAMPOLINE(ob::MultiOptimizationObjective);

    bool isSatisfied(ob::Cost c) const override {
        nb::detail::ticket t(nb_trampoline, "isSatisfied", nb::detail::str_hash("isSatisfied"), false);
        if (!t.key.is_valid())
            return ob::MultiOptimizationObjective::isSatisfied(c);
        nb::object result = nb_trampoline.base().attr(t.key)(c);
        if (!nb::isinstance<nb::bool_>(result))
            throw IsSatisfiedReturnTypeError(
                "MultiOptimizationObjective.isSatisfied must return a bool, not " +
                std::string(nb::type_name(result.type()).c_str()));
        return nb::cast<bool>(result);
    }
};

// The outer Taskflow worker joins OMPL's searches. Record its pool on the
// search thread only for the duration of a call into the Python objective.
// The objective owns the reference. Changing the borrowed handle needs no GIL.
thread_local nb::handle objective_pool;

// A synchronous solve started inside a Python objective blocks the same outer worker,
// even when this search thread is not itself a Taskflow worker. Keep the pool alive
// across the inner solve's search threads, beyond the caller's borrowed handle.
nb::object calling_executor() {
    if (objective_pool.is_valid() && !objective_pool.is_none())
        return nb::borrow(objective_pool);
    return nb::module_::import_("tesseract_robotics.task_composer").attr("_current_worker_executor")();
}

struct ObjectiveScope {
    nb::handle previous = objective_pool;
    explicit ObjectiveScope(nb::handle pool) { objective_pool = pool; }
    ~ObjectiveScope() { objective_pool = previous; }
};

// The profile hook returns a unique_ptr, but an objective built in Python is shared with
// Python (and with any MultiOptimizationObjective holding it). This owns one share and
// forwards every virtual, so the planner sees the Python objective's behaviour. The share's
// deleter takes the GIL, so the planner may drop it on a thread without it.
class SharedOptimizationObjective : public ob::OptimizationObjective {
public:
    explicit SharedOptimizationObjective(std::shared_ptr<ob::OptimizationObjective> inner)
        : ob::OptimizationObjective(inner->getSpaceInformation()), inner_(std::move(inner)),
          pool_(calling_executor()) {
        description_ = inner_->getDescription();
        threshold_ = inner_->getCostThreshold();
        if (inner_->hasCostToGoHeuristic()) {
            setCostToGoHeuristic([inner = inner_](const ob::State* state, const ob::Goal* goal) {
                return inner->costToGo(state, goal);
            });
        }
    }

    ~SharedOptimizationObjective() override {
        nb::gil_scoped_acquire acquire;
        pool_.reset();
    }

    bool isSatisfied(ob::Cost c) const override {
        const ObjectiveScope scope(pool_);
        return inner_->isSatisfied(c);
    }
    bool isCostBetterThan(ob::Cost c1, ob::Cost c2) const override { return inner_->isCostBetterThan(c1, c2); }
    bool isCostEquivalentTo(ob::Cost c1, ob::Cost c2) const override { return inner_->isCostEquivalentTo(c1, c2); }
    bool isFinite(ob::Cost cost) const override { return inner_->isFinite(cost); }
    ob::Cost betterCost(ob::Cost c1, ob::Cost c2) const override { return inner_->betterCost(c1, c2); }
    ob::Cost stateCost(const ob::State* s) const override {
        const ObjectiveScope scope(pool_);
        return inner_->stateCost(s);
    }
    ob::Cost motionCost(const ob::State* s1, const ob::State* s2) const override {
        const ObjectiveScope scope(pool_);
        return inner_->motionCost(s1, s2);
    }
    ob::Cost controlCost(const ompl::control::Control* c, unsigned int steps) const override {
        return inner_->controlCost(c, steps);
    }
    ob::Cost combineCosts(ob::Cost c1, ob::Cost c2) const override { return inner_->combineCosts(c1, c2); }
    ob::Cost subtractCosts(ob::Cost c1, ob::Cost c2) const override { return inner_->subtractCosts(c1, c2); }
    ob::Cost identityCost() const override { return inner_->identityCost(); }
    ob::Cost infiniteCost() const override { return inner_->infiniteCost(); }
    ob::Cost initialCost(const ob::State* s) const override { return inner_->initialCost(s); }
    ob::Cost terminalCost(const ob::State* s) const override { return inner_->terminalCost(s); }
    bool isSymmetric() const override { return inner_->isSymmetric(); }
    // Both sampling a mean and EIT* estimating a motion dispatch stateCost on
    // the inner objective directly, bypassing this wrapper's stateCost.
    ob::Cost averageStateCost(unsigned int numStates) const override {
        const ObjectiveScope scope(pool_);
        return inner_->averageStateCost(numStates);
    }
    ob::Cost motionCostHeuristic(const ob::State* s1, const ob::State* s2) const override {
        return inner_->motionCostHeuristic(s1, s2);
    }
    ob::Cost motionCostBestEstimate(const ob::State* s1, const ob::State* s2) const override {
        const ObjectiveScope scope(pool_);
        return inner_->motionCostBestEstimate(s1, s2);
    }
    ob::InformedSamplerPtr allocInformedStateSampler(const ob::ProblemDefinitionPtr& probDefn,
                                                     unsigned int maxNumberCalls) const override {
        return inner_->allocInformedStateSampler(probDefn, maxNumberCalls);
    }
    void print(std::ostream& out) const override { inner_->print(out); }

private:
    std::shared_ptr<ob::OptimizationObjective> inner_;
    nb::object pool_;
};

// Python subclasses of OMPLRealVectorMoveProfile override
// createOptimizationObjective(si, env, manip) -> OptimizationObjective | None. The ticket takes
// the GIL, which solve released; a Python error propagates from solve (the planner does not
// catch it). Without an override the C++ default (path length) applies.
class PyOMPLRealVectorMoveProfile : public tp::OMPLRealVectorMoveProfile {
public:
    NB_TRAMPOLINE(tp::OMPLRealVectorMoveProfile);

    std::unique_ptr<ob::OptimizationObjective>
    createOptimizationObjective(const ompl::geometric::SimpleSetup& simple_setup,
                                const std::shared_ptr<const tesseract::environment::Environment>& env,
                                const std::shared_ptr<const tesseract::kinematics::JointGroup>& manip,
                                const tp::OMPLStateExtractor& state_extractor) const override {
        nb::detail::ticket t(nb_trampoline, "createOptimizationObjective", nb::detail::str_hash("createOptimizationObjective"), false);
        if (!t.key.is_valid())
            return tp::OMPLRealVectorMoveProfile::createOptimizationObjective(simple_setup, env, manip,
                                                                             state_extractor);
        nb::object result = nb_trampoline.base().attr(t.key)(simple_setup.getSpaceInformation(), env, manip);
        // None means no objective, as a nullptr from the C++ hook does.
        if (result.is_none())
            return nullptr;
        if (!nb::isinstance<ob::OptimizationObjective>(result))
            throw ObjectiveReturnTypeError(
                "OMPLRealVectorMoveProfile.createOptimizationObjective must return an OptimizationObjective "
                "or None, not " + std::string(nb::type_name(result.type()).c_str()));
        return std::make_unique<SharedOptimizationObjective>(nb::cast<std::shared_ptr<ob::OptimizationObjective>>(result));
    }
};

}  // namespace

NB_MODULE(_motion_planners_ompl, m) {
    m.doc() = "tesseract_motion_planners_ompl Python bindings";

    m.def("isObjectiveCallbackFor", [](nb::handle executor) { return objective_pool.is(executor); },
          "executor"_a, "Whether this OMPL objective callback is running for the given Taskflow executor.");

    // Import Profile type from tesseract_command_language for cross-module inheritance
    auto cl_module = nb::module_::import_("tesseract_robotics.command_language");
    auto profile_type = cl_module.attr("Profile");

    // Import tesseract_collision for CollisionCheckConfig
    nb::module_::import_("tesseract_robotics.collision");

    // Import MotionPlanner: base class of OMPLMotionPlanner and clone() return type
    nb::module_::import_("tesseract_robotics.motion_planners._motion_planners");

    // Environment and JointGroup: arguments of the createOptimizationObjective override
    nb::module_::import_("tesseract_robotics.environment");
    nb::module_::import_("tesseract_robotics.kinematics");

    nb::exception<ObjectiveReturnTypeError>(m, "OMPLObjectiveReturnTypeError", PyExc_TypeError);
    nb::exception<StateCostReturnTypeError>(m, "OMPLStateCostError", PyExc_TypeError);
    nb::exception<StateSpaceTypeError>(m, "OMPLStateSpaceTypeError", PyExc_TypeError);
    nb::exception<IsSatisfiedReturnTypeError>(m, "OMPLIsSatisfiedReturnTypeError", PyExc_TypeError);
    nb::exception<tp::PlannerValidatorIncompatibleError>(m, "PlannerValidatorIncompatibleError", PyExc_RuntimeError);
    nb::exception<tp::ClearanceDistanceOutOfRangeError>(m, "ClearanceDistanceOutOfRangeError", PyExc_ValueError);
    nb::exception<tp::ClearanceCollisionTypeError>(m, "ClearanceCollisionTypeError", PyExc_ValueError);
    register_python_error_translator();  // createOptimizationObjective, stateCost and isSatisfied trampolines

    // ========== ompl::base optimization objectives (#362) ==========
    // The types a createOptimizationObjective override builds an objective from. Python
    // subclasses StateCostIntegralObjective (stateCost) and MultiOptimizationObjective (isSatisfied);
    // the C++ ones cover length, clearance and work.
    nb::class_<ob::SpaceInformation>(m, "SpaceInformation",
        "The planning problem's OMPL space information (opaque). The objectives are built on it.");

    nb::class_<ob::Cost>(m, "Cost", "An OMPL cost value")
        .def(nb::init<double>(), "value"_a = 0.0)
        .def("value", &ob::Cost::value)
        .def("__float__", &ob::Cost::value)
        .def("__repr__", [](const ob::Cost& c) { return "Cost(" + std::to_string(c.value()) + ")"; });

    nb::class_<ob::OptimizationObjective>(m, "OptimizationObjective",
        "Base of the OMPL optimization objectives. The planner's optimize loop ends once the "
        "best exact solution meets one of: isSatisfied(its cost); OMPLSolverConfig.cost_threshold; "
        "OMPLSolverConfig.cost_convergence; OMPLSolverConfig.max_solutions; or at "
        "OMPLSolverConfig.planning_time. OMPLTerminationReason names the criterion met.")
        .def("isSatisfied", &ob::OptimizationObjective::isSatisfied, "cost"_a,
            "True if cost is better than the cost threshold")
        .def("getCostThreshold", &ob::OptimizationObjective::getCostThreshold)
        .def("setCostThreshold", &ob::OptimizationObjective::setCostThreshold, "cost"_a)
        .def("getDescription", &ob::OptimizationObjective::getDescription);

    nb::class_<ob::PathLengthOptimizationObjective, ob::OptimizationObjective>(m, "PathLengthOptimizationObjective",
        "Joint-space path length (the planner's default objective)")
        .def(nb::init<const ob::SpaceInformationPtr&>(), "si"_a);

    nb::class_<ob::MaximizeMinClearanceObjective, ob::OptimizationObjective>(m, "MaximizeMinClearanceObjective",
        "Stand-alone, a max-min: a path's cost is the smallest clearance the state validity "
        "checker reports along it, and a larger cost is better. Inside a "
        "MultiOptimizationObjective it isn't one: each motion contributes that motion's minimum, "
        "and the Multi sums them over the path. With RRTConnect the term decides when the "
        "optimize loop stops, never which path returns. Needs clearance_distance > 0 on the "
        "profile: at 0 every state reports 0. The constructor's cost threshold, +inf, is never "
        "satisfied; set one with setCostThreshold.")
        .def(nb::init<const ob::SpaceInformationPtr&>(), "si"_a);

    nb::class_<ob::MechanicalWorkOptimizationObjective, ob::OptimizationObjective>(
        m, "MechanicalWorkOptimizationObjective", "Mechanical work along the path, plus a small path-length term")
        .def(nb::init<const ob::SpaceInformationPtr&, double>(), "si"_a, "path_length_weight"_a = MECHANICAL_WORK_PATH_LENGTH_WEIGHT_DEFAULT);

    nb::class_<ob::StateCostIntegralObjective, ob::OptimizationObjective, PyStateCostIntegralObjective>(
        m, "StateCostIntegralObjective",
        "Integral of a per-state cost along the path. Subclass it and override "
        "stateCost(self, values) -> float, where values holds the state's joint positions "
        "(rad or m per joint); the planner's thread takes the GIL for every call. Without "
        "an override the cost of every state is 1, so the integral is path length.")
        .def(nb::init<const ob::SpaceInformationPtr&, bool>(), "si"_a, "enable_motion_cost_interpolation"_a = false)
        .def("isMotionCostInterpolationEnabled", &ob::StateCostIntegralObjective::isMotionCostInterpolationEnabled);

    nb::class_<ob::MultiOptimizationObjective, ob::OptimizationObjective, PyMultiOptimizationObjective>(
        m, "MultiOptimizationObjective",
        "Weighted sum of objectives. Subclass it and override isSatisfied(self, cost) -> bool to "
        "judge the planner's own price of a path; the planner's thread takes the GIL for every "
        "call, and a non-bool result raises OMPLIsSatisfiedReturnTypeError. Without an override, "
        "or through super(), OMPL's strict cost < threshold applies.")
        .def(nb::init<const ob::SpaceInformationPtr&>(), "si"_a)
        // Non-virtual: a Python override's super().isSatisfied must reach OMPL's compare, not
        // dispatch back into the override through the trampoline.
        .def("isSatisfied", [](const ob::MultiOptimizationObjective& self, ob::Cost c) {
            return self.ob::MultiOptimizationObjective::isSatisfied(c);
        }, "cost"_a, "OMPL's strict test: cost is better than the cost threshold")
        .def("addObjective", &ob::MultiOptimizationObjective::addObjective, "objective"_a, "weight"_a)
        .def("getObjectiveCount", &ob::MultiOptimizationObjective::getObjectiveCount)
        .def("getObjectiveWeight", &ob::MultiOptimizationObjective::getObjectiveWeight, "index"_a)
        .def("setObjectiveWeight", &ob::MultiOptimizationObjective::setObjectiveWeight, "index"_a, "weight"_a);

    // ========== Termination reasons (#362) ==========
    nb::enum_<tp::OMPLTerminationReason>(m, "OMPLTerminationReason",
        "Which criterion the solution returned for a planned segment satisfies; its token is the "
        "member's name. With optimize, the strongest that holds for the returned exact solution, "
        "in the order OBJECTIVE_SATISFIED, COST_THRESHOLD, COST_CONVERGED, MAX_SOLUTIONS, whether "
        "or not the solve ran to planning_time; TIME_LIMIT when none holds. Only an exact "
        "solution meets a criterion. FIRST_SOLUTION without optimize; NO_OBJECTIVE when the "
        "problem has no objective. Whether the deadline was reached is a separate fact: each "
        "entry of the response message is '<TOKEN> deadline_reached=<true|false>'.")
        .value("FIRST_SOLUTION", tp::OMPLTerminationReason::FIRST_SOLUTION)
        .value("NO_OBJECTIVE", tp::OMPLTerminationReason::NO_OBJECTIVE)
        .value("OBJECTIVE_SATISFIED", tp::OMPLTerminationReason::OBJECTIVE_SATISFIED)
        .value("COST_THRESHOLD", tp::OMPLTerminationReason::COST_THRESHOLD)
        .value("COST_CONVERGED", tp::OMPLTerminationReason::COST_CONVERGED)
        .value("MAX_SOLUTIONS", tp::OMPLTerminationReason::MAX_SOLUTIONS)
        .value("TIME_LIMIT", tp::OMPLTerminationReason::TIME_LIMIT);

    m.def("toString", static_cast<std::string (*)(tp::OMPLTerminationReason)>(&tp::toString), "reason"_a,
        "The token of a termination reason: its member name");
    m.def("terminationReasonFromString", &tp::terminationReasonFromString, "token"_a,
        "The termination reason a token names. Raises ValueError if it names none.");

    // ========== OMPLCostConvergence ==========
    // An immutable value in Python: def_ro fields, set through the constructor only. A writable
    // field needs a getter on the optional, and a def_rw getter would be a view into the config
    // (read after destroy once the option is reset), a by-value one a silently lost edit.
    // The struct has no constructor: a lambda init, whose keyword defaults read the struct's own.
    nb::class_<tp::OMPLCostConvergence> cost_convergence(m, "OMPLCostConvergence",
        "End the optimize loop once the moving average of the best path cost stops changing. "
        "Fed every exact solution a planner reports through OMPL's intermediate-solution "
        "callback (RRTstar, BITstar, AITstar, EITstar), and the solve ends as soon as it "
        "converges; a planner that reports nothing is fed its best exact cost once per solve. "
        "Checked at solve, not at assignment. "
        "With r the new cost over the moving average so far, a positive average fires on a full "
        "window exactly when 1 - window x epsilon < r < 1 + window x epsilon: the default's "
        "window x epsilon = 1 lets it fire at the tenth solve, without a stall, and a smaller "
        "epsilon is what discriminates. A non-positive average never fires, so an objective with "
        "non-positive costs doesn't converge this way. "
        "Fields are read-only: construct a new OMPLCostConvergence and assign it.");
    cost_convergence
        .def("__init__", [](tp::OMPLCostConvergence* self, std::size_t solutions_window, double epsilon) {
            new (self) tp::OMPLCostConvergence{ solutions_window, epsilon };
        }, "solutions_window"_a = tp::OMPLCostConvergence{}.solutions_window,
           "epsilon"_a = tp::OMPLCostConvergence{}.epsilon)
        .def_ro("solutions_window", &tp::OMPLCostConvergence::solutions_window,
            "Solutions the moving average spans, and the minimum before convergence can be "
            "declared. Must be at least 1.")
        .def_ro("epsilon", &tp::OMPLCostConvergence::epsilon,
            "Relative change of the moving average below which the cost has converged "
            "(dimensionless). Must be positive and finite.");
    bind_value_equality(cost_convergence);

    // ========== OMPLSolverConfig ==========
    nb::class_<tp::OMPLSolverConfig> solver_config(m, "OMPLSolverConfig");
    solver_config
        .def(nb::init<>())
        .def_rw("planning_time", &tp::OMPLSolverConfig::planning_time,
            "Max planning time allowed in seconds (default: 5.0)")
        .def_rw("max_solutions", &tp::OMPLSolverConfig::max_solutions,
            "With optimize, the loop stops between solves once the problem holds this many "
            "solutions, an exact one among them, after a solve that returned before "
            "planning_time, and reports MAX_SOLUTIONS (default: 10). A solve that ran to the "
            "deadline never reports it, whatever the count.")
        .def_rw("simplify", &tp::OMPLSolverConfig::simplify,
            "Simplify trajectory (default: false). Ignores n_output_states if true.")
        .def_rw("simplify_time", &tp::OMPLSolverConfig::simplify_time,
            "Max time in seconds to spend simplifying when simplify is true (default: 0.0). "
            "<= 0 runs simplification to completion (unbounded); > 0 time-bounds it.")
        .def_rw("optimize", &tp::OMPLSolverConfig::optimize,
            "Use all planning time to optimize trajectory (default: true)")
        .def_rw("cost_threshold", &tp::OMPLSolverConfig::cost_threshold,
            "End the solve once the best exact solution's cost is at least as good as this value "
            "(objective cost units), reporting COST_THRESHOLD whether or not the solve ran to "
            "planning_time (default: None). Requires optimize "
            "and must be finite; both are checked at solve.")
        // By value, both ways: no Python object views the config's optional.
        .def_prop_rw("cost_convergence",
            [](const tp::OMPLSolverConfig& self) { return self.cost_convergence; },
            [](tp::OMPLSolverConfig& self, const std::optional<tp::OMPLCostConvergence>& value) {
                self.cost_convergence = value;
            },
            "End the optimize loop once the best path cost converges, reporting COST_CONVERGED "
            "whether convergence cut the solve short or the deadline ended it (default: None). "
            "Requires optimize; checked at solve. The getter returns a value "
            "and the fields are read-only, so cfg.cost_convergence.epsilon = x raises "
            "AttributeError, set or unset: construct a new OMPLCostConvergence and assign it, "
            "or assign None.")
        .def("addPlanner", [](tp::OMPLSolverConfig& self, std::shared_ptr<tp::OMPLPlannerConfigurator> planner) {
            self.planners.push_back(planner);
        }, "planner"_a, "Add a planner configurator (each runs in parallel)")
        .def("clearPlanners", [](tp::OMPLSolverConfig& self) {
            self.planners.clear();
        }, "Clear all planners");
    // Compares planning_time, max_solutions, simplify, simplify_time, optimize, the planner
    // *count*, cost_threshold and cost_convergence (upstream ompl_solver_config.cpp), not the
    // configurators themselves.
    bind_value_equality(solver_config);

    // ========== OMPLPlannerType enum ==========
    nb::enum_<tp::OMPLPlannerType>(m, "OMPLPlannerType")
        .value("SBL", tp::OMPLPlannerType::SBL)
        .value("EST", tp::OMPLPlannerType::EST)
        .value("LBKPIECE1", tp::OMPLPlannerType::LBKPIECE1)
        .value("BKPIECE1", tp::OMPLPlannerType::BKPIECE1)
        .value("KPIECE1", tp::OMPLPlannerType::KPIECE1)
        .value("BiTRRT", tp::OMPLPlannerType::BiTRRT)
        .value("RRT", tp::OMPLPlannerType::RRT)
        .value("RRTConnect", tp::OMPLPlannerType::RRTConnect)
        .value("RRTstar", tp::OMPLPlannerType::RRTstar)
        .value("TRRT", tp::OMPLPlannerType::TRRT)
        .value("PRM", tp::OMPLPlannerType::PRM)
        .value("PRMstar", tp::OMPLPlannerType::PRMstar)
        .value("LazyPRMstar", tp::OMPLPlannerType::LazyPRMstar)
        .value("SPARS", tp::OMPLPlannerType::SPARS)
        .value("BITstar", tp::OMPLPlannerType::BITstar)
        .value("AITstar", tp::OMPLPlannerType::AITstar)
        .value("EITstar", tp::OMPLPlannerType::EITstar);

    // ========== OMPLPlannerConfigurator (base) ==========
    // create(ompl::base::SpaceInformationPtr) stays unbound: it takes and returns OMPL types.
    nb::class_<tp::OMPLPlannerConfigurator>(m, "OMPLPlannerConfigurator")
        .def("getType", &tp::OMPLPlannerConfigurator::getType);

    // ========== Configurators, one per OMPLPlannerType ==========
    nb::class_<tp::SBLConfigurator, tp::OMPLPlannerConfigurator>(m, "SBLConfigurator")
        .def(nb::init<>())
        .def_rw("range", &tp::SBLConfigurator::range);

    nb::class_<tp::ESTConfigurator, tp::OMPLPlannerConfigurator>(m, "ESTConfigurator")
        .def(nb::init<>())
        .def_rw("range", &tp::ESTConfigurator::range)
        .def_rw("goal_bias", &tp::ESTConfigurator::goal_bias);

    nb::class_<tp::LBKPIECE1Configurator, tp::OMPLPlannerConfigurator>(m, "LBKPIECE1Configurator")
        .def(nb::init<>())
        .def_rw("range", &tp::LBKPIECE1Configurator::range)
        .def_rw("border_fraction", &tp::LBKPIECE1Configurator::border_fraction)
        .def_rw("min_valid_path_fraction", &tp::LBKPIECE1Configurator::min_valid_path_fraction);

    nb::class_<tp::BKPIECE1Configurator, tp::OMPLPlannerConfigurator>(m, "BKPIECE1Configurator")
        .def(nb::init<>())
        .def_rw("range", &tp::BKPIECE1Configurator::range)
        .def_rw("border_fraction", &tp::BKPIECE1Configurator::border_fraction)
        .def_rw("failed_expansion_score_factor", &tp::BKPIECE1Configurator::failed_expansion_score_factor)
        .def_rw("min_valid_path_fraction", &tp::BKPIECE1Configurator::min_valid_path_fraction);

    nb::class_<tp::KPIECE1Configurator, tp::OMPLPlannerConfigurator>(m, "KPIECE1Configurator")
        .def(nb::init<>())
        .def_rw("range", &tp::KPIECE1Configurator::range)
        .def_rw("goal_bias", &tp::KPIECE1Configurator::goal_bias)
        .def_rw("border_fraction", &tp::KPIECE1Configurator::border_fraction)
        .def_rw("failed_expansion_score_factor", &tp::KPIECE1Configurator::failed_expansion_score_factor)
        .def_rw("min_valid_path_fraction", &tp::KPIECE1Configurator::min_valid_path_fraction);

    nb::class_<tp::BiTRRTConfigurator, tp::OMPLPlannerConfigurator>(m, "BiTRRTConfigurator")
        .def(nb::init<>())
        .def_rw("range", &tp::BiTRRTConfigurator::range)
        .def_rw("temp_change_factor", &tp::BiTRRTConfigurator::temp_change_factor)
        .def_rw("cost_threshold", &tp::BiTRRTConfigurator::cost_threshold)
        .def_rw("init_temperature", &tp::BiTRRTConfigurator::init_temperature)
        .def_rw("frontier_threshold", &tp::BiTRRTConfigurator::frontier_threshold)
        .def_rw("frontier_node_ratio", &tp::BiTRRTConfigurator::frontier_node_ratio);

    nb::class_<tp::RRTConfigurator, tp::OMPLPlannerConfigurator>(m, "RRTConfigurator")
        .def(nb::init<>())
        .def_rw("range", &tp::RRTConfigurator::range)
        .def_rw("goal_bias", &tp::RRTConfigurator::goal_bias);

    nb::class_<tp::RRTConnectConfigurator, tp::OMPLPlannerConfigurator>(m, "RRTConnectConfigurator")
        .def(nb::init<>())
        .def_rw("range", &tp::RRTConnectConfigurator::range);

    nb::class_<tp::RRTstarConfigurator, tp::OMPLPlannerConfigurator>(m, "RRTstarConfigurator")
        .def(nb::init<>())
        .def_rw("range", &tp::RRTstarConfigurator::range)
        .def_rw("goal_bias", &tp::RRTstarConfigurator::goal_bias)
        .def_rw("delay_collision_checking", &tp::RRTstarConfigurator::delay_collision_checking);

    nb::class_<tp::TRRTConfigurator, tp::OMPLPlannerConfigurator>(m, "TRRTConfigurator")
        .def(nb::init<>())
        .def_rw("range", &tp::TRRTConfigurator::range)
        .def_rw("goal_bias", &tp::TRRTConfigurator::goal_bias)
        .def_rw("temp_change_factor", &tp::TRRTConfigurator::temp_change_factor)
        .def_rw("init_temperature", &tp::TRRTConfigurator::init_temperature)
        .def_rw("frontier_threshold", &tp::TRRTConfigurator::frontier_threshold)
        .def_rw("frontier_node_ratio", &tp::TRRTConfigurator::frontier_node_ratio);

    nb::class_<tp::PRMConfigurator, tp::OMPLPlannerConfigurator>(m, "PRMConfigurator")
        .def(nb::init<>())
        .def_rw("max_nearest_neighbors", &tp::PRMConfigurator::max_nearest_neighbors);

    nb::class_<tp::PRMstarConfigurator, tp::OMPLPlannerConfigurator>(m, "PRMstarConfigurator")
        .def(nb::init<>());

    nb::class_<tp::LazyPRMstarConfigurator, tp::OMPLPlannerConfigurator>(m, "LazyPRMstarConfigurator")
        .def(nb::init<>());

    nb::class_<tp::SPARSConfigurator, tp::OMPLPlannerConfigurator>(m, "SPARSConfigurator")
        .def(nb::init<>())
        .def_rw("max_failures", &tp::SPARSConfigurator::max_failures)
        .def_rw("dense_delta_fraction", &tp::SPARSConfigurator::dense_delta_fraction)
        .def_rw("sparse_delta_fraction", &tp::SPARSConfigurator::sparse_delta_fraction)
        .def_rw("stretch_factor", &tp::SPARSConfigurator::stretch_factor);

    nb::class_<tp::BITstarConfigurator, tp::OMPLPlannerConfigurator>(m, "BITstarConfigurator")
        .def(nb::init<>())
        .def_rw("rewire_factor", &tp::BITstarConfigurator::rewire_factor)
        .def_rw("average_num_of_allowed_failed_attempts_when_sampling",
            &tp::BITstarConfigurator::average_num_of_allowed_failed_attempts_when_sampling)
        .def_rw("samples_per_batch", &tp::BITstarConfigurator::samples_per_batch)
        .def_rw("use_k_nearest", &tp::BITstarConfigurator::use_k_nearest)
        .def_rw("pruning", &tp::BITstarConfigurator::pruning)
        .def_rw("prune_threshold_fraction", &tp::BITstarConfigurator::prune_threshold_fraction)
        .def_rw("just_in_time_sampling", &tp::BITstarConfigurator::just_in_time_sampling)
        .def_rw("drop_samples_on_prune", &tp::BITstarConfigurator::drop_samples_on_prune)
        .def_rw("stop_on_soln_improvement", &tp::BITstarConfigurator::stop_on_soln_improvement)
        .def_rw("consider_approximate_solutions", &tp::BITstarConfigurator::consider_approximate_solutions);

    nb::class_<tp::AITstarConfigurator, tp::OMPLPlannerConfigurator>(m, "AITstarConfigurator")
        .def(nb::init<>())
        .def_rw("batch_size", &tp::AITstarConfigurator::batch_size)
        .def_rw("rewire_factor", &tp::AITstarConfigurator::rewire_factor)
        .def_rw("track_approximate_solutions", &tp::AITstarConfigurator::track_approximate_solutions)
        .def_rw("enable_pruning", &tp::AITstarConfigurator::enable_pruning)
        .def_rw("use_k_nearest", &tp::AITstarConfigurator::use_k_nearest)
        .def_rw("max_number_of_goals", &tp::AITstarConfigurator::max_number_of_goals);

    nb::class_<tp::EITstarConfigurator, tp::OMPLPlannerConfigurator>(m, "EITstarConfigurator")
        .def(nb::init<>())
        .def_rw("batch_size", &tp::EITstarConfigurator::batch_size)
        .def_rw("initial_number_of_sparse_collision_checks",
            &tp::EITstarConfigurator::initial_number_of_sparse_collision_checks)
        .def_rw("radius_factor", &tp::EITstarConfigurator::radius_factor)
        .def_rw("suboptimality_factor", &tp::EITstarConfigurator::suboptimality_factor)
        .def_rw("enable_pruning", &tp::EITstarConfigurator::enable_pruning)
        .def_rw("track_approximate_solutions", &tp::EITstarConfigurator::track_approximate_solutions)
        .def_rw("use_k_nearest", &tp::EITstarConfigurator::use_k_nearest)
        .def_rw("max_number_of_goals", &tp::EITstarConfigurator::max_number_of_goals);

    // Bound after the configurators so the stub names them; the element type is
    // shared_ptr<const OMPLPlannerConfigurator>, cast to the bound derived class.
    solver_config.def_rw("planners", &tp::OMPLSolverConfig::planners,
        "Planner configurators, one parallel planner each. The list is copied on access; its "
        "configurators are shared with the config, so editing one edits the config. Assign a "
        "new list (or use addPlanner/clearPlanners) to change which planners it holds.");

    // ========== OMPLMoveProfile (base, was OMPLPlanProfile) ==========
    // createSimpleSetup / createStateExtractor stay unbound: they take or return OMPL types.
    nb::class_<tp::OMPLMoveProfile, tc::Profile>(m, "OMPLMoveProfile")
        .def("getKey", &tp::OMPLMoveProfile::getKey)
        // Every OMPL move profile shares the key of this base (OMPLMoveProfile()'s constructor).
        .def_static("createKey", &tc::Profile::createKey<tp::OMPLMoveProfile>)
        .def("createSolverConfig", &tp::OMPLMoveProfile::createSolverConfig,
            "The solver config the planner uses for this profile");

    // ========== OMPLRealVectorMoveProfile (was OMPLRealVectorPlanProfile) ==========
    // Subclassable: a Python subclass may override
    // createOptimizationObjective(si, env, manip) -> OptimizationObjective | None (#362).
    nb::class_<tp::OMPLRealVectorMoveProfile, tp::OMPLMoveProfile, PyOMPLRealVectorMoveProfile> real_vector_move_profile(
        m, "OMPLRealVectorMoveProfile");
    real_vector_move_profile
        .def(nb::init<>())
        .def_rw("solver_config", &tp::OMPLRealVectorMoveProfile::solver_config,
            "The OMPL parallel planner solver config")
        .def_rw("contact_manager_config", &tp::OMPLRealVectorMoveProfile::contact_manager_config,
            "The contact manager configuration (collision margins)")
        .def_rw("collision_check_config", &tp::OMPLRealVectorMoveProfile::collision_check_config,
            "The collision check configuration")
        .def_rw("clearance_distance", &tp::OMPLRealVectorMoveProfile::clearance_distance,
            "Reporting distance (m) of the state collision validator's clearance(); 0 (default) "
            "means not computed. Checked at solve: a value that is negative or not finite raises "
            "ClearanceDistanceOutOfRangeError, and a value > 0 with a collision_check_config.type "
            "other than DISCRETE or LVS_DISCRETE raises ClearanceCollisionTypeError. Both derive "
            "from ValueError.");
    bind_value_equality(real_vector_move_profile);
    bind_from_yaml(real_vector_move_profile,
        "Nested sub-configs are replaced, not merged: a key naming one rebuilds it from that "
        "struct's own defaults, so fields left out lose the profile's values. This is per "
        "struct; here `solver_config:` starts with no planners (OMPLSolverConfig() holds "
        "none).");

    // ========== OMPLMotionPlanner ==========
    // getName / solve (GIL released) / terminate / clear / clone come from MotionPlanner
    nb::class_<tp::OMPLMotionPlanner, tp::MotionPlanner>(m, "OMPLMotionPlanner")
        .def(nb::init<std::string>(), "name"_a);

    // ========== Global OMPL RNG seeding ==========
    m.def("RNG_setSeed", [](std::uint_fast32_t seed) { ompl::RNG::setSeed(seed); }, "seed"_a,
          "Seed OMPL's global RNG seed generator for reproducible planning.\n\n"
          "Samplers created after this call draw deterministic seeds, so repeated solve()\n"
          "calls produce identical paths. Re-seeding after planning has started logs an\n"
          "OMPL error (harmless: only pre-existing RNG instances stay nondeterministic).\n"
          "A seed of 0 is rejected once generation has started.");
    m.def("RNG_getSeed", []() { return ompl::RNG::getSeed(); },
          "Get the first seed used by OMPL's RNG seed generator.\n\n"
          "Log this value to make a stochastic planning failure reproducible by passing\n"
          "it to RNG_setSeed in a subsequent run.");
}
