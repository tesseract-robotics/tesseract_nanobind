/**
 * @file trajopt_sqp.cpp
 * @brief nanobind bindings for trajopt_sqp solver classes
 *
 * Exposes the TrustRegionSQPSolver for incremental optimization (real-time planning).
 * Key feature: stepSQPSolver() allows running a single SQP iteration.
 */

#include "tesseract_nb.h"
#include "osqp_settings_bindings.h"
#include "python_gc.h"

#include <array>
#include <thread>
#include <unordered_map>
#include <unordered_set>

// OsqpEigen - must be included BEFORE trajopt_sqp headers to complete forward declaration
#include <OsqpEigen/Solver.hpp>

// trajopt_sqp headers
#include <trajopt_sqp/types.h>
#include <trajopt_sqp/qp_solver.h>
#include <trajopt_sqp/osqp_eigen_solver.h>
#include <trajopt_sqp/piqp_solver.h>
// PIQPSettings' operator== (#393). Header-only (inline, on tesseract_common's
// almostEqualRelativeAndAbs): an include path, no planner library linked. Bound here, on the
// owning module, so the equality and its stub do not depend on what else was imported.
#include <tesseract/motion_planners/piqp/settings_utils.h>
#include <trajopt_sqp/qp_problem.h>
#include <trajopt_sqp/trajopt_qp_problem.h>
#include <trajopt_sqp/trust_region_sqp_solver.h>
#include <trajopt_sqp/sqp_callback.h>

// trajopt_ifopt headers for types used in QPProblem interface
#include <trajopt_ifopt/core/component.h>
#include <trajopt_ifopt/core/constraint_set.h>

namespace tsqp = trajopt_sqp;

namespace {
// A convex evaluator called with a var_vals that is not getNumQPVars() long
struct QPSolutionSizeError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// A convex evaluator called before the first convexify(): there is no convex model to evaluate
struct NotConvexifiedError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// The convex evaluators take a point of the QP the last convexify() built: the NLP variables
// followed by the slack variables, getNumQPVars() entries, as trajopt documents
// (qp_problem.h:61, :69, :92) but does not check. trajopt reads only the NLP block
// (var_vals.head(n_nlp_vars), trajopt_qp_problem.cpp:246, :309, since trajopt#592), so a vector
// shorter than getNumNLPVars() is read past its end. Before the first convexify() there is no
// model: a squared cost segfaults, and a penalty cost or a constraint reads 0 whatever its
// violation. Measured on trajopt a504b22 with this check off, in child interpreters. The binding
// owns the Python boundary, so it validates here and fails loud (NotConvexifiedError,
// QPSolutionSizeError, both ValueError): one contract for all three evaluators, trajopt's
// documented size and not the NLP-sized read it does today.
void validate_qp_solution(const tsqp::QPProblem& problem,
                          const Eigen::Ref<const Eigen::VectorXd>& var_vals,
                          const char* method)
{
    const Eigen::Index n_qp = problem.getNumQPVars();
    if (n_qp < problem.getNumNLPVars())
        throw NotConvexifiedError(std::string(method) +
                                  ": the problem has no convex model yet; call convexify() first");
    if (var_vals.size() != n_qp)
        throw QPSolutionSizeError(std::string(method) + ": var_vals has " + std::to_string(var_vals.size()) +
                                  " entries; it must be the QP solution vector of getNumQPVars() = " +
                                  std::to_string(n_qp) +
                                  " entries, the NLP variables followed by the slack variables");
}

// QPProblem::setVariables(const double* x) reads getNumNLPVars() doubles through an Eigen::Map
// without a length (trajopt_qp_problem.cpp:702, trajopt 0.35.0).
struct VariablesSizeError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// OSQPEigenSolver's update methods size their input against init()'s (num_vars, num_cnts) with
// assert() only, or not at all (osqp_eigen_solver.cpp, trajopt 0.35.0), and setWarmStart writes
// the problem's variables into an init()-sized vector: a mismatch reads or writes out of range.
struct QPSizeError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// A QP solver touched while another thread is inside it
struct QPSolverBusyError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

using PIQPSparseSolver = piqp::SparseSolver<double>;
using PIQPSparseMatrix = piqp::SparseMat<double, int>;

// The QP solvers a thread is inside of. solve(), jvp() and vjp() release the GIL, so the GIL no
// longer keeps a second thread out of the solver they run on; this does. Each entry is the address
// of what the call works on -> the thread in it and how deep it is nested (an SQPCallback may use
// the QP solver of its own solve). Read and written with the GIL held, so it needs no lock; never
// freed, as a solve may still be running at shutdown.
struct Occupancy {
    std::thread::id thread;
    int depth;
};
std::unordered_map<const void*, Occupancy>& qp_solvers_in_use() {
    static auto* in_use = new std::unordered_map<const void*, Occupancy>;
    return *in_use;
}

void require_not_in_use(const void* key, const char* what) {
    const auto& in_use = qp_solvers_in_use();
    const auto it = in_use.find(key);
    if (it != in_use.end() && it->second.thread != std::this_thread::get_id())
        throw QPSolverBusyError(std::string(what) +
                                ": another thread is inside this QP solver; use one solver per thread");
}

// What a call on a solver works on. A PIQPSolver is known by the piqp::SparseSolver inside it,
// which solver() hands to Python: a call on either finds the same entry. Its settings are public
// and solve() reads them in place, so a PIQPSettings reference taken earlier has an entry too.
using SolverKeys = std::array<const void*, 2>;
SolverKeys solver_keys(const tsqp::QPSolver& solver) {
    if (const auto* piqp = dynamic_cast<const tsqp::PIQPSolver*>(&solver))
        return { &piqp->solver(), &piqp->settings };
    return { &solver, nullptr };
}
SolverKeys solver_keys(const PIQPSparseSolver& solver) { return { &solver, nullptr }; }

// The solver, if no other thread is inside it. Every binding reaches a solver through this or
// QPSolverUse; it stays valid for a binding that keeps the GIL, since entering takes the GIL.
template <typename Solver>
Solver& idle(Solver& solver) {
    require_not_in_use(solver_keys(solver)[0], "QPSolver");
    return solver;
}

// This thread is inside the solver for the lifetime of the object. Construct it before releasing
// the GIL: it then leaves after the GIL is back, also when the call raises.
class QPSolverUse {
public:
    template <typename Solver>
    explicit QPSolverUse(const Solver& solver) : keys_(solver_keys(solver)) {
        for (const void* key : keys_)
            if (key != nullptr)
                require_not_in_use(key, "QPSolver");
        for (const void* key : keys_)
            if (key != nullptr)
                ++qp_solvers_in_use().try_emplace(key, Occupancy{ std::this_thread::get_id(), 0 }).first->second.depth;
    }
    ~QPSolverUse() {
        auto& in_use = qp_solvers_in_use();
        for (const void* key : keys_) {
            if (key == nullptr)
                continue;
            const auto it = in_use.find(key);
            if (--it->second.depth == 0)
                in_use.erase(it);
        }
    }
    QPSolverUse(const QPSolverUse&) = delete;
    QPSolverUse& operator=(const QPSolverUse&) = delete;

private:
    SolverKeys keys_;
};

bool solve_without_gil(tsqp::QPSolver& self) {
    const QPSolverUse use(self);
    nb::gil_scoped_release release;
    return self.solve();
}

// The native solver owns the dimensions and resets both on clear().
std::pair<Eigen::Index, Eigen::Index> qp_solver_size(const tsqp::QPSolver& self) {
    idle(self);
    return { self.getNumVars(), self.getNumConstraints() };
}

void require_size(const char* method, const char* what, Eigen::Index size, const char* expected_name,
                  Eigen::Index expected) {
    if (size != expected)
        throw QPSizeError(std::string(method) + ": " + what + " has " + std::to_string(size) +
                          "; init() set " + expected_name + " = " + std::to_string(expected));
}

bool set_warm_start_checked(tsqp::QPSolver& self, const tsqp::QPProblem& qp_problem) {
    const auto [n_vars, n_cnts] = qp_solver_size(self);
    if (n_vars <= 0 || self.getSolverStatus() == tsqp::QPSolverStatus::kUninitialized)
        throw QPSizeError("setWarmStart requires an initialized solver with a positive variable count");
    if (qp_problem.getNumNLPVars() > n_vars)
        throw QPSizeError("setWarmStart requires space for every physical variable");
    require_size("setWarmStart", "the problem's getNumQPVars()", qp_problem.getNumQPVars(), "num_vars", n_vars);
    require_size("setWarmStart", "the problem's getNumQPConstraints()", qp_problem.getNumQPConstraints(),
                 "num_cnts", n_cnts);
    return self.setWarmStart(qp_problem);
}

// The convex model's sparse matrices; a copy, compressed for nanobind's caster
trajopt_ifopt::Jacobian compressed(const trajopt_ifopt::Jacobian& matrix) {
    trajopt_ifopt::Jacobian copy = matrix;
    copy.makeCompressed();
    return copy;
}

// PIQP's result read when PIQP has none
struct PIQPNotRunError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// A copy of the last solve's result. PIQP sizes the result's vectors at its first setup and
// writes its info at a solve: before the first setup the vectors are empty and the info is
// uninitialized memory, and after a solve PIQP refused (unsolved, invalid settings) the vectors
// are allocated but unset. Neither is handed to Python.
piqp::Result<double> piqp_result(const PIQPSparseSolver& solver) {
    const piqp::Result<double>& result = idle(solver).result();
    if (result.x.size() == 0)
        throw PIQPNotRunError("PIQP has no result: no solve has reached it");
    const piqp::Status status = result.info.status;
    if (status == piqp::Status::PIQP_UNSOLVED || status == piqp::Status::PIQP_INVALID_SETTINGS)
        throw PIQPNotRunError(std::string("PIQP did not run on the last solve (status: ") +
                              piqp::status_to_string(status) + "); it has no result");
    return result;
}

// jvp() and vjp() take each perturbation or gradient as an optional reference
piqp::optional<piqp::CVecRef<double>> piqp_ref(const std::optional<Eigen::VectorXd>& vector) {
    if (!vector.has_value())
        return piqp::nullopt;
    return piqp::CVecRef<double>(*vector);
}

piqp::optional<piqp::CSparseMatRef<double, int>> piqp_ref(const std::optional<PIQPSparseMatrix>& matrix) {
    if (!matrix.has_value())
        return piqp::nullopt;
    return piqp::CSparseMatRef<double, int>(*matrix);
}

// A PIQPSettings field. PIQPSolver::solve() reads the settings it is given in place and never writes
// them, so reading one during the solve is safe and writing it is refused.
template <typename Value>
auto piqp_setting_getter(Value piqp::Settings<double>::* field) {
    return [field](const piqp::Settings<double>& self) { return self.*field; };
}
template <typename Value>
auto piqp_setting_setter(Value piqp::Settings<double>::* field) {
    return [field](piqp::Settings<double>& self, Value value) {
        require_not_in_use(&self, "PIQPSettings");
        self.*field = value;
    };
}

// The primal, dual and slack vectors of piqp::Variables<double>, as copies: PIQP resizes and
// overwrites its own at the next setup or solve. Bound on the result (the values) and on the
// jvp result (their tangents).
template <typename Class>
void bind_piqp_variables(Class& cls) {
    using Record = typename Class::Type;
    cls.def_prop_ro("x", [](const Record& self) -> Eigen::VectorXd { return self.x; },
                    "Primal variables (num_vars)")
        .def_prop_ro("y", [](const Record& self) -> Eigen::VectorXd { return self.y; },
                     "Duals of the equality rows, in equalityRows() order")
        .def_prop_ro("z_l", [](const Record& self) -> Eigen::VectorXd { return self.z_l; },
                     "Duals of the inequality rows' lower bounds, in inequalityRows() order")
        .def_prop_ro("z_u", [](const Record& self) -> Eigen::VectorXd { return self.z_u; },
                     "Duals of the inequality rows' upper bounds, in inequalityRows() order")
        .def_prop_ro("z_bl", [](const Record& self) -> Eigen::VectorXd { return self.z_bl; },
                     "Duals of the variable lower bounds (num_vars; 0 where a variable has none)")
        .def_prop_ro("z_bu", [](const Record& self) -> Eigen::VectorXd { return self.z_bu; },
                     "Duals of the variable upper bounds (num_vars; 0 where a variable has none)")
        .def_prop_ro("s_l", [](const Record& self) -> Eigen::VectorXd { return self.s_l; },
                     "Slacks of the inequality rows' lower bounds, in inequalityRows() order")
        .def_prop_ro("s_u", [](const Record& self) -> Eigen::VectorXd { return self.s_u; },
                     "Slacks of the inequality rows' upper bounds, in inequalityRows() order")
        .def_prop_ro("s_bl", [](const Record& self) -> Eigen::VectorXd { return self.s_bl; },
                     "Slacks of the variable lower bounds (num_vars)")
        .def_prop_ro("s_bu", [](const Record& self) -> Eigen::VectorXd { return self.s_bu; },
                     "Slacks of the variable upper bounds (num_vars)");
}
}  // namespace

// A QPProblem used after the SQPCallback call it was handed to has returned
struct QPProblemExpiredError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// The problem an SQPCallback receives when it has no Python object: one a planner built in C++
// (TrajOptIfoptMotionPlanner), freed when its solve returns. Python owns this view, at its own
// address, so nanobind's instance map never holds an entry at the problem's address; expire()
// cuts the view off when the call returns, so a callback that stored it gets
// QPProblemExpiredError instead of reading freed memory.
class QPProblemView final : public tsqp::QPProblem {
public:
    explicit QPProblemView(const tsqp::QPProblem& problem)
        // The callback API passes const&; Python reaches the mutators (setVariables, ...) on the
        // solver's problem as it does through the reference cast of a Python-owned problem.
        : problem_(const_cast<tsqp::QPProblem*>(&problem)) {}

    void expire() { problem_ = nullptr; }

    void addConstraintSet(std::shared_ptr<trajopt_ifopt::ConstraintSet> constraint_set) override {
        live().addConstraintSet(std::move(constraint_set));
    }
    void addCostSet(std::shared_ptr<trajopt_ifopt::ConstraintSet> constraint_set,
                    tsqp::CostPenaltyType penalty_type) override {
        live().addCostSet(std::move(constraint_set), penalty_type);
    }
    void setup() override { live().setup(); }
    void setVariables(const double* x) override { live().setVariables(x); }
    Eigen::VectorXd getVariableValues() const override { return live().getVariableValues(); }
    std::vector<trajopt_ifopt::Bounds> getVariableBounds() const override { return live().getVariableBounds(); }
    void convexify() override { live().convexify(); }
    double evaluateTotalConvexCost(const Eigen::Ref<const Eigen::VectorXd>& var_vals) const override {
        return live().evaluateTotalConvexCost(var_vals);
    }
    Eigen::VectorXd evaluateConvexCosts(const Eigen::Ref<const Eigen::VectorXd>& var_vals) const override {
        return live().evaluateConvexCosts(var_vals);
    }
    double getTotalExactCost() const override { return live().getTotalExactCost(); }
    Eigen::VectorXd getExactCosts() const override { return live().getExactCosts(); }
    tsqp::ConstraintViolations
    evaluateConvexConstraintViolations(const Eigen::Ref<const Eigen::VectorXd>& var_vals) const override {
        return live().evaluateConvexConstraintViolations(var_vals);
    }
    tsqp::ConstraintViolations getExactConstraintViolations() const override {
        return live().getExactConstraintViolations();
    }
    void scaleBoxSize(double& scale) override { live().scaleBoxSize(scale); }
    void setBoxSize(const Eigen::Ref<const Eigen::VectorXd>& box_size) override { live().setBoxSize(box_size); }
    void setConstraintMeritCoeff(const Eigen::Ref<const Eigen::VectorXd>& merit_coeff) override {
        live().setConstraintMeritCoeff(merit_coeff);
    }
    void setSumConstraintSetViolations(bool sum) override { live().setSumConstraintSetViolations(sum); }
    void print() const override { live().print(); }
    Eigen::Index getNumNLPVars() const override { return live().getNumNLPVars(); }
    Eigen::Index getNumNLPConstraints() const override { return live().getNumNLPConstraints(); }
    Eigen::Index getNumNLPCosts() const override { return live().getNumNLPCosts(); }
    Eigen::Index getNumQPVars() const override { return live().getNumQPVars(); }
    Eigen::Index getNumQPConstraints() const override { return live().getNumQPConstraints(); }
    const std::vector<std::string>& getNLPConstraintNames() const override { return live().getNLPConstraintNames(); }
    const std::vector<std::string>& getNLPCostNames() const override { return live().getNLPCostNames(); }
    const Eigen::VectorXd& getBoxSize() const override { return live().getBoxSize(); }
    const Eigen::VectorXd& getConstraintMeritCoeff() const override { return live().getConstraintMeritCoeff(); }
    const trajopt_ifopt::Jacobian& getHessian() const override { return live().getHessian(); }
    const Eigen::VectorXd& getGradient() const override { return live().getGradient(); }
    const trajopt_ifopt::Jacobian& getConstraintMatrix() const override { return live().getConstraintMatrix(); }
    const Eigen::VectorXd& getBoundsLower() const override { return live().getBoundsLower(); }
    const Eigen::VectorXd& getBoundsUpper() const override { return live().getBoundsUpper(); }

private:
    tsqp::QPProblem& live() const {
        if (problem_ == nullptr)
            throw QPProblemExpiredError(
                "QPProblem: the problem an SQPCallback received is valid only during that call; the "
                "solve that owned it has returned");
        return *problem_;
    }

    tsqp::QPProblem* problem_;
};

// ========== Cyclic GC support (gh-456) ==========
// nanobind's shared_ptr caster gives each C++ shared_ptr it builds from a Python object a new
// control block whose py_deleter owns one reference to that object (nanobind stl/shared_ptr.h).
// A TrajOptQPProblem keeps such shared_ptrs to its sets; a TrustRegionSQPSolver to its QP solver,
// problem and callbacks. A Python subclass instance (a ConstraintSet or an SQPCallback) reaches
// its module's globals through its class's methods, and those globals hold the problem or
// solver: a cycle with one edge in C++, which the cyclic GC cannot see. Such a cycle was never
// collected; at exit nanobind reported all of it as leaked. The two types report those
// references (tp_traverse) and release them (tp_clear).
//
// A reference is reported only when its control block belongs to the reporting object alone.
// A block that C++ also shares elsewhere (a callback a TrajOptIfoptSolverProfile still lists)
// is not reported: the GC could otherwise judge the Python object unreachable and clear it
// while that other owner still uses it. Not reporting costs at most a cycle left uncollected.

namespace {
using tesseract_nb::exclusive_python_owner;
using tesseract_nb::PyOwner;
using tesseract_nb::python_owner;

// A TrajOptQPProblem that keeps its own copy of every set it holds through a Python reference.
// TrajOptQPProblem keeps the sets in its private Implementation and stores a set only once
// linkWithVariables and its row-bounds check have passed (trajopt_qp_problem.cpp, trajopt
// 98b85d5), so a copy taken after the base call returns is of a set the base holds. The copy
// keeps the control block, and with it the deleter traverse reads, alive for as long as this
// object, whatever trajopt does with its own. A set reaches these overrides only as an argument
// converted from Python, a block no other C++ object keeps, and no binding hands a set's
// shared_ptr back out. The variables are not kept: every linked set shares their block, and a
// NodesVariables is not a GC-tracked type.
class TrajOptQPProblemBinding final : public tsqp::TrajOptQPProblem {
public:
    explicit TrajOptQPProblemBinding(std::shared_ptr<trajopt_ifopt::Variables> variables)
        : tsqp::TrajOptQPProblem(std::move(variables)) {}

    void addConstraintSet(std::shared_ptr<trajopt_ifopt::ConstraintSet> constraint_set) override {
        tsqp::TrajOptQPProblem::addConstraintSet(constraint_set);
        keep(std::move(constraint_set));
    }
    void addCostSet(std::shared_ptr<trajopt_ifopt::ConstraintSet> constraint_set,
                    tsqp::CostPenaltyType penalty_type) override {
        tsqp::TrajOptQPProblem::addCostSet(constraint_set, penalty_type);
        keep(std::move(constraint_set));
    }

    // One entry per control block holding a Python reference, so each is reported once
    const std::vector<std::shared_ptr<trajopt_ifopt::ConstraintSet>>& pythonOwnedSets() const { return sets_; }

private:
    // A block added twice (possible from C++ only) holds one Python reference: kept once
    void keep(std::shared_ptr<trajopt_ifopt::ConstraintSet> set) {
        const PyOwner* owner = python_owner(set);
        if (owner == nullptr)
            return;
        for (const auto& kept : sets_)
            if (python_owner(kept) == owner)
                return;
        sets_.push_back(std::move(set));
    }

    std::vector<std::shared_ptr<trajopt_ifopt::ConstraintSet>> sets_;
};

// TrustRegionSQPSolver keeps its callbacks protected
struct TrustRegionSQPSolverAccess : tsqp::TrustRegionSQPSolver {
    static const std::vector<std::shared_ptr<tsqp::SQPCallback>>& callbacks(const tsqp::TrustRegionSQPSolver& s) {
        return s.*(&TrustRegionSQPSolverAccess::callbacks_);
    }
};

// Active SQP operations. solve() releases the GIL and then assigns qp_problem (init()). The
// GC must not read qp_problem meanwhile. Read and written with the GIL held; never freed, as a
// solve may still be running on a C++ thread at shutdown.
std::unordered_multiset<const tsqp::TrustRegionSQPSolver*>& solvers_in_solve() {
    static auto* solvers = new std::unordered_multiset<const tsqp::TrustRegionSQPSolver*>;
    return *solvers;
}

// The owner must keep the same problem and solver throughout an operation.
// A callback runs on the solving thread and may read the current QP, but it
// cannot transfer that operation to a different, unguarded solver.
void require_idle_sqp(const tsqp::TrustRegionSQPSolver& solver) {
    if (solvers_in_solve().count(&solver) != 0)
        throw QPSolverBusyError("TrustRegionSQPSolver is active. Reconfigure it between steps.");
}

class SQPSolverUse {
public:
    explicit SQPSolverUse(const tsqp::TrustRegionSQPSolver& solver)
        : solver_(solver), qp_(*solver.qp_solver) {
        require_idle_sqp(solver);
        solvers_in_solve().insert(&solver);
    }
    ~SQPSolverUse() { solvers_in_solve().erase(&solver_); }

private:
    const tsqp::TrustRegionSQPSolver& solver_;
    QPSolverUse qp_;
};

int trajopt_qp_problem_traverse(PyObject* self, visitproc visit, void* arg) {
    Py_VISIT(Py_TYPE(self));  // heap type
    if (!nb::inst_ready(self))
        return 0;
    for (const auto& set : nb::inst_ptr<TrajOptQPProblemBinding>(self)->pythonOwnedSets())
        Py_VISIT(python_owner(set)->o);
    return 0;
}

PyObject* exclusive_callback_owner(const std::shared_ptr<tsqp::SQPCallback>& callback);

// The solver's Python references, read live: qp_solver and qp_problem are public and
// reassignable. Also bound for solvers C++ built (TrajOptIfoptSolverProfile.create), whose
// callbacks share their blocks with the profile's list: the use count leaves those out.
// The use counts are not racy: the GC reads them with the GIL held, and the only code that runs
// on the solver without the GIL is solve(), which never copies qp_solver or a callback (it calls
// them through -> and iterates callbacks_ by reference, trust_region_sqp_solver.cpp, trajopt
// 98b85d5), and whose qp_problem traverse does not read (solvers_in_solve). So meanwhile a count
// can only fall, and a stale count above 1 leaves the reference unreported: the object is kept,
// never cleared early.
int trust_region_sqp_solver_traverse(PyObject* self, visitproc visit, void* arg) {
    Py_VISIT(Py_TYPE(self));  // heap type
    if (!nb::inst_ready(self))
        return 0;
    const auto& solver = *nb::inst_ptr<tsqp::TrustRegionSQPSolver>(self);
    Py_VISIT(exclusive_python_owner(solver.qp_solver));
    if (solvers_in_solve().count(&solver) == 0)
        Py_VISIT(exclusive_python_owner(solver.qp_problem));
    for (const auto& callback : TrustRegionSQPSolverAccess::callbacks(solver))
        Py_VISIT(exclusive_callback_owner(callback));
    return 0;
}

// Destroys the C++ object, which drops its Python references; the instance stays, uninitialized
// (nanobind raises on any further use), until its last reference goes. The problem's sets are
// held inside trajopt's Implementation and cannot be released one by one. The GC clears an
// object only when every reference to it was reported by another unreachable object: a C++
// holder that did not report its reference (a solver mid-solve, a shared block) keeps it alive.
int clear_by_destructing(PyObject* self) {
    if (nb::inst_ready(self))
        nb::inst_destruct(self);
    return 0;
}

PyType_Slot trajopt_qp_problem_slots[] = {
    { Py_tp_traverse, (void*)trajopt_qp_problem_traverse },
    { Py_tp_clear, (void*)clear_by_destructing },
    { 0, nullptr },
};

PyType_Slot trust_region_sqp_solver_slots[] = {
    { Py_tp_traverse, (void*)trust_region_sqp_solver_traverse },
    { Py_tp_clear, (void*)clear_by_destructing },
    { 0, nullptr },
};
}  // namespace

// Trampoline for SQPCallback (allow Python subclasses)
class PySQPCallback : public tsqp::SQPCallback {
public:
    NB_TRAMPOLINE(tsqp::SQPCallback);

    bool execute(const tsqp::QPProblem& problem, const tsqp::SQPResults& sqp_results) override {
        // Mirrors nanobind 3.1.0 trampoline.h NB_OVERRIDE_PURE_NAME, with explicit argument
        // policies: its default for const& arguments is a copy, which aborts on a non-copyable
        // problem (TrajOptQPProblem) and deep-copied every other problem on every trial. A problem
        // with a Python object (one passed to solve() from Python) arrives as that object. One
        // without (built by a planner in C++) arrives as a QPProblemView that expires when the
        // call returns. The results stay a copy, a per-trial snapshot.
        constexpr uint64_t nb_hash = nanobind::detail::str_hash("execute");
        nanobind::detail::ticket nb_ticket(nb_trampoline, "execute", nb_hash, true);  // takes the GIL
        nb::object results = nb::cast(sqp_results, nb::rv_policy::copy);
        nb::object existing = nb::find(problem);
        if (existing.is_valid())
            return nb::cast<bool>(nb_trampoline.base().attr(nb_ticket.key)(existing, results));
        nb::object view_object = nb::cast(std::make_unique<QPProblemView>(problem));
        auto& view = nb::cast<QPProblemView&>(view_object);
        struct Expire {  // also when the callback raises
            QPProblemView& view;
            ~Expire() { view.expire(); }
        } expire{ view };
        return nb::cast<bool>(nb_trampoline.base().attr(nb_ticket.key)(view_object, results));
    }
};

namespace {
// Profile callbacks cross extension modules. The shared_ptr deleter's hidden RTTI
// may differ there, but every Python SQPCallback uses this module's trampoline.
// Borrow its owner only when no other holder (e.g. the profile) shares the block.
PyObject* exclusive_callback_owner(const std::shared_ptr<tsqp::SQPCallback>& callback) {
    if (callback.use_count() != 1)
        return nullptr;
    const auto* python = dynamic_cast<const PySQPCallback*>(callback.get());
    return python != nullptr ? python->nb_trampoline.base().ptr() : nullptr;
}
}  // namespace

NB_MODULE(trajopt_sqp, m) {
    m.doc() = "trajopt_sqp Python bindings - SQP solver for trajectory optimization";
    register_python_error_translator();  // SQPCallback trampoline

    nb::exception<QPProblemExpiredError>(m, "QPProblemExpiredError", PyExc_RuntimeError)
        .attr("__doc__") = "A QPProblemView used after the SQPCallback call it was passed to returned.";
    nb::exception<VariablesSizeError>(m, "VariablesSizeError", PyExc_ValueError)
        .attr("__doc__") = "QPProblem.setVariables with a vector that is not getNumNLPVars() long.";
    nb::exception<QPSizeError>(m, "QPSizeError", PyExc_ValueError)
        .attr("__doc__") = "QPSolver input whose size is not the (num_vars, num_cnts) of its init().";
    nb::exception<QPSolverBusyError>(m, "QPSolverBusyError", PyExc_RuntimeError)
        .attr("__doc__") = "A QP solver used while another thread is inside it. Use one solver per thread.";
    nb::exception<PIQPNotRunError>(m, "PIQPNotRunError", PyExc_RuntimeError)
        .attr("__doc__") = "PIQP's result read before a solve reached PIQP, or after one it refused to run.";
    nb::exception<QPSolutionSizeError>(m, "QPSolutionSizeError", PyExc_ValueError)
        .attr("__doc__") = "A convex evaluator's var_vals that is not getNumQPVars() long.";
    nb::exception<NotConvexifiedError>(m, "NotConvexifiedError", PyExc_ValueError)
        .attr("__doc__") = "A convex evaluator called before the problem's first convexify().";

    // Import trajopt_ifopt module for cross-module type resolution
    nb::module_::import_("tesseract_robotics.trajopt_ifopt");

    // ========== Enums ==========

    nb::enum_<tsqp::CostPenaltyType>(m, "CostPenaltyType", "Penalty type for cost terms")
        .value("SQUARED", tsqp::CostPenaltyType::kSquared, "Squared penalty (L2)")
        .value("ABSOLUTE", tsqp::CostPenaltyType::kAbsolute, "Absolute penalty (L1)")
        .value("HINGE", tsqp::CostPenaltyType::kHinge, "Hinge penalty");

    nb::enum_<tsqp::SQPStatus>(m, "SQPStatus", "Status codes for SQP optimization")
        .value("RUNNING", tsqp::SQPStatus::kRunning, "Optimization is currently running")
        .value("CONVERGED", tsqp::SQPStatus::kConverged, "Optimization converged")
        .value("ITERATION_LIMIT", tsqp::SQPStatus::kIterationLimit, "Reached iteration limit")
        .value("PENALTY_ITERATION_LIMIT", tsqp::SQPStatus::kPenaltyIterationLimit, "Reached penalty iteration limit")
        .value("TIME_LIMIT", tsqp::SQPStatus::kTimeLimit, "Reached time limit")
        .value("QP_SOLVE_FAILED", tsqp::SQPStatus::kQPSolveFailed, "QP solver failed")
        .value("STOPPED_BY_CALLBACK", tsqp::SQPStatus::kStoppedByCallback, "Stopped by callback");

    m.def("toString", nb::overload_cast<tsqp::SQPStatus>(&tsqp::toString), "status"_a,
          "trajopt's text for a solver status (e.g. 'SQP_CONVERGED')");

    nb::enum_<tsqp::QPSolverStatus>(m, "QPSolverStatus", "Status of QP solver")
        .value("UNINITIALIZED", tsqp::QPSolverStatus::kUninitialized, "Solver not initialized")
        .value("INITIALIZED", tsqp::QPSolverStatus::kInitialized, "Solver initialized")
        .value("FAILED", tsqp::QPSolverStatus::kFailed, "QP solver failed");

    // ========== SQPParameters ==========

    nb::class_<tsqp::SQPParameters> sqp_parameters(m, "SQPParameters", "Parameters controlling SQP optimization");
    bind_value_equality(sqp_parameters);
    sqp_parameters
        .def(nb::init<>())
        .def_rw("improve_ratio_threshold", &tsqp::SQPParameters::improve_ratio_threshold,
                "Minimum ratio exact_improve/approx_improve to accept step (default: 0.25)")
        .def_rw("min_trust_box_size", &tsqp::SQPParameters::min_trust_box_size,
                "NLP converges if trust region smaller than this (default: 1e-4)")
        .def_rw("min_approx_improve", &tsqp::SQPParameters::min_approx_improve,
                "NLP converges if approx_merit_improve smaller than this (default: 1e-4)")
        .def_rw("min_approx_improve_frac", &tsqp::SQPParameters::min_approx_improve_frac,
                "NLP converges if approx_merit_improve/best_exact_merit < this")
        .def_rw("max_iter", &tsqp::SQPParameters::max_iter,
                "Max convexifications per penalty iteration; rejected trust-region steps do not count (default: 50)")
        .def_rw("trust_shrink_ratio", &tsqp::SQPParameters::trust_shrink_ratio,
                "Trust region scale factor when shrinking (default: 0.1)")
        .def_rw("trust_expand_ratio", &tsqp::SQPParameters::trust_expand_ratio,
                "Trust region scale factor when expanding (default: 1.5)")
        .def_rw("cnt_tolerance", &tsqp::SQPParameters::cnt_tolerance,
                "Constraint violation tolerance (default: 1e-4)")
        .def_rw("max_merit_coeff_increases", &tsqp::SQPParameters::max_merit_coeff_increases,
                "Max times constraints will be inflated (default: 5)")
        .def_rw("max_qp_solver_failures", &tsqp::SQPParameters::max_qp_solver_failures,
                "Max QP solver failures before abort (default: 3)")
        .def_rw("merit_coeff_increase_ratio", &tsqp::SQPParameters::merit_coeff_increase_ratio,
                "Scale factor for constraint inflation (default: 10)")
        .def_rw("max_time", &tsqp::SQPParameters::max_time,
                "Max optimization time in seconds")
        .def_rw("initial_merit_error_coeff", &tsqp::SQPParameters::initial_merit_error_coeff,
                "Initial constraint scaling coefficient (default: 10)")
        .def_rw("inflate_constraints_individually", &tsqp::SQPParameters::inflate_constraints_individually,
                "If true, only violated constraints are inflated (default: true)")
        .def_rw("sum_constraint_set_violations", &tsqp::SQPParameters::sum_constraint_set_violations,
                "If true, cnt_tolerance is tested against a set's summed row violations; if false, against its "
                "largest row. Applied by TrustRegionSQPSolver.init() (default: true)")
        .def_rw("initial_trust_box_size", &tsqp::SQPParameters::initial_trust_box_size,
                "Initial trust region size (default: 0.1)")
        .def_rw("log_results", &tsqp::SQPParameters::log_results, "Enable logging (unused)")
        .def_rw("log_dir", &tsqp::SQPParameters::log_dir, "Log directory (unused)");

    // ========== SQPResults ==========

    nb::class_<tsqp::ConstraintViolations>(m, "ConstraintViolations",
        "Per merit unit constraint violations (non-negative; 0 = satisfied)")
        .def(nb::init<>())
        .def_rw("raw", &tsqp::ConstraintViolations::raw,
                "Unweighted violation per merit unit; its sum is compared against cnt_tolerance")
        .def_rw("weighted", &tsqp::ConstraintViolations::weighted,
                "Violation times row weight; the merit charges weighted.dot(merit_error_coeffs)");

    nb::class_<tsqp::SQPResults>(m, "SQPResults", "Results and state from SQP optimization")
        .def(nb::init<>())
        .def(nb::init<Eigen::Index, Eigen::Index, Eigen::Index>(),
             "num_vars"_a, "num_cnts"_a, "num_costs"_a)
        .def_rw("best_exact_merit", &tsqp::SQPResults::best_exact_merit,
                "Lowest cost ever achieved")
        .def_rw("new_exact_merit", &tsqp::SQPResults::new_exact_merit,
                "Cost achieved this iteration")
        .def_rw("best_approx_merit", &tsqp::SQPResults::best_approx_merit,
                "Lowest convexified cost ever achieved")
        .def_rw("new_approx_merit", &tsqp::SQPResults::new_approx_merit,
                "Convexified cost this iteration")
        .def_rw("best_var_vals", &tsqp::SQPResults::best_var_vals,
                "Variable values for best_exact_merit")
        .def_rw("new_var_vals", &tsqp::SQPResults::new_var_vals,
                "Variable values this iteration")
        .def_rw("approx_merit_improve", &tsqp::SQPResults::approx_merit_improve,
                "Convexified cost improvement this iteration")
        .def_rw("exact_merit_improve", &tsqp::SQPResults::exact_merit_improve,
                "Exact cost improvement this iteration")
        .def_rw("merit_improve_ratio", &tsqp::SQPResults::merit_improve_ratio,
                "Cost improvement as ratio of total cost")
        .def_rw("box_size", &tsqp::SQPResults::box_size,
                "Trust region box size (var_vals +/- box_size)")
        .def_rw("merit_error_coeffs", &tsqp::SQPResults::merit_error_coeffs,
                "Coefficients weighting constraint violations")
        .def_rw("best_constraint_violations", &tsqp::SQPResults::best_constraint_violations,
                "Constraint violations for best solution (positive = violation)")
        .def_rw("new_constraint_violations", &tsqp::SQPResults::new_constraint_violations,
                "Constraint violations this iteration")
        .def_rw("best_approx_constraint_violations", &tsqp::SQPResults::best_approx_constraint_violations,
                "Convexified constraint violations for best solution")
        .def_rw("new_approx_constraint_violations", &tsqp::SQPResults::new_approx_constraint_violations,
                "Convexified constraint violations this iteration")
        .def_rw("best_costs", &tsqp::SQPResults::best_costs,
                "Cost values for best solution")
        .def_rw("new_costs", &tsqp::SQPResults::new_costs,
                "Cost values this iteration")
        .def_rw("best_approx_costs", &tsqp::SQPResults::best_approx_costs,
                "Convexified costs for best solution")
        .def_rw("new_approx_costs", &tsqp::SQPResults::new_approx_costs,
                "Convexified costs this iteration")
        .def_rw("constraint_names", &tsqp::SQPResults::constraint_names,
                "Names of constraint sets")
        .def_rw("cost_names", &tsqp::SQPResults::cost_names,
                "Names of cost terms")
        .def_rw("penalty_iteration", &tsqp::SQPResults::penalty_iteration)
        .def_rw("convexify_iteration", &tsqp::SQPResults::convexify_iteration)
        .def_rw("trust_region_iteration", &tsqp::SQPResults::trust_region_iteration)
        .def_rw("overall_iteration", &tsqp::SQPResults::overall_iteration)
        .def("print", &tsqp::SQPResults::print, "Print results to console");

    // ========== QPSolver (abstract base) ==========

    nb::class_<tsqp::QPSolver>(m, "QPSolver",
        "Abstract base class for QP solvers.\n\n"
        "solve() releases the GIL, so a thread pool solves independent QPs in parallel, one solver\n"
        "per thread. A solver that another thread is inside of, in its own solve() or in a\n"
        "TrustRegionSQPSolver's, raises QPSolverBusyError on any use.")
        .def("init",
             [](tsqp::QPSolver& self, Eigen::Index num_vars, Eigen::Index num_cnts) {
                 return idle(self).init(num_vars, num_cnts);
             },
             "num_vars"_a, "num_cnts"_a, "Initialize the QP solver")
        .def("clear", [](tsqp::QPSolver& self) { return idle(self).clear(); }, "Clear the QP solver")
        .def("getNumVars", [](const tsqp::QPSolver& self) { return idle(self).getNumVars(); },
             "Number of QP variables including slacks. Zero before init() and after clear().")
        .def("getNumConstraints", [](const tsqp::QPSolver& self) { return idle(self).getNumConstraints(); },
             "Number of constraint rows passed to init(). Zero before init() and after clear().")
        .def("solve", &solve_without_gil, "Solve the QP. Releases the GIL.")
        .def("getSolution", [](tsqp::QPSolver& self) { return idle(self).getSolution(); },
             "Get the solution vector")
        .def("getSolverStatus", [](const tsqp::QPSolver& self) { return idle(self).getSolverStatus(); },
             "Get solver status")
        // The QP: minimise x'Hx + g'x s.t. lower <= A x <= upper. Each update checks its size
        // against init(num_vars, num_cnts) and raises QPSizeError otherwise.
        .def("updateHessianMatrix",
             [](tsqp::QPSolver& self, const trajopt_ifopt::Jacobian& hessian) {
                 const auto [n_vars, n_cnts] = qp_solver_size(self);
                 require_size("updateHessianMatrix", "hessian rows", hessian.rows(), "num_vars", n_vars);
                 require_size("updateHessianMatrix", "hessian columns", hessian.cols(), "num_vars", n_vars);
                 return self.updateHessianMatrix(hessian);
             },
             "hessian"_a, "Set the Hessian H (sparse, num_vars square) of the objective x'Hx + g'x")
        .def("updateGradient",
             [](tsqp::QPSolver& self, const Eigen::Ref<const Eigen::VectorXd>& gradient) {
                 require_size("updateGradient", "gradient", gradient.size(), "num_vars",
                              qp_solver_size(self).first);
                 return self.updateGradient(gradient);
             },
             "gradient"_a, "Set the gradient g (num_vars)")
        .def("updateLowerBound",
             [](tsqp::QPSolver& self, const Eigen::Ref<const Eigen::VectorXd>& lower_bound) {
                 require_size("updateLowerBound", "lower_bound", lower_bound.size(), "num_cnts",
                              qp_solver_size(self).second);
                 return self.updateLowerBound(lower_bound);
             },
             "lower_bound"_a, "Set the constraint lower bounds (num_cnts)")
        .def("updateUpperBound",
             [](tsqp::QPSolver& self, const Eigen::Ref<const Eigen::VectorXd>& upper_bound) {
                 require_size("updateUpperBound", "upper_bound", upper_bound.size(), "num_cnts",
                              qp_solver_size(self).second);
                 return self.updateUpperBound(upper_bound);
             },
             "upper_bound"_a, "Set the constraint upper bounds (num_cnts)")
        .def("updateBounds",
             [](tsqp::QPSolver& self, const Eigen::Ref<const Eigen::VectorXd>& lower_bound,
                const Eigen::Ref<const Eigen::VectorXd>& upper_bound) {
                 const Eigen::Index n_cnts = qp_solver_size(self).second;
                 require_size("updateBounds", "lower_bound", lower_bound.size(), "num_cnts", n_cnts);
                 require_size("updateBounds", "upper_bound", upper_bound.size(), "num_cnts", n_cnts);
                 return self.updateBounds(lower_bound, upper_bound);
             },
             "lower_bound"_a, "upper_bound"_a, "Set both constraint bounds (num_cnts each)")
        .def("updateLinearConstraintsMatrix",
             [](tsqp::QPSolver& self, const trajopt_ifopt::Jacobian& matrix) {
                 const auto [n_vars, n_cnts] = qp_solver_size(self);
                 require_size("updateLinearConstraintsMatrix", "matrix rows", matrix.rows(), "num_cnts", n_cnts);
                 require_size("updateLinearConstraintsMatrix", "matrix columns", matrix.cols(), "num_vars", n_vars);
                 return self.updateLinearConstraintsMatrix(matrix);
             },
             "linear_constraints_matrix"_a, "Set the constraint matrix A (sparse, num_cnts x num_vars)")
        .def("setWarmStart", &set_warm_start_checked, "qp_problem"_a,
             "Seed the next solve from the problem's variables (and its slacks); a no-op while "
             "the solver's warm-start option is off")
        .def_prop_rw("verbosity", [](const tsqp::QPSolver& self) { return idle(self).verbosity; },
                     [](tsqp::QPSolver& self, int verbosity) { idle(self).verbosity = verbosity; },
                     "Verbosity level (0 = silent)");

    // ========== OSQPEigenSolver ==========
    auto osqp_eigen_solver = nb::class_<tsqp::OSQPEigenSolver, tsqp::QPSolver>(
        m, "OSQPEigenSolver", "OSQP-based QP solver");
    osqp_eigen_solver
        .def(nb::init<>())
        .def("init",
             [](tsqp::OSQPEigenSolver& self, Eigen::Index num_vars, Eigen::Index num_cnts) {
                 return idle(self).init(num_vars, num_cnts);
             },
             "num_vars"_a, "num_cnts"_a)
        .def("clear", [](tsqp::OSQPEigenSolver& self) { return idle(self).clear(); })
        .def("solve", [](tsqp::OSQPEigenSolver& self) { return solve_without_gil(self); },
             "Solve the QP. Releases the GIL.")
        .def("getSolution", [](tsqp::OSQPEigenSolver& self) { return idle(self).getSolution(); })
        .def("getSolverStatus", [](const tsqp::OSQPEigenSolver& self) { return idle(self).getSolverStatus(); })
        // The bool forwarder setWarmStart (osqp_settings_bindings.h) hides QPSolver.setWarmStart(problem);
        // bind it here too
        .def("setWarmStart", &set_warm_start_checked, "qp_problem"_a,
             "Seed the next solve from the problem's variables (and its slacks); a no-op while "
             "warm-starting is off");
    // OSQP settings, forwarded to solver_->settings() (osqp_settings_bindings.h, shared with
    // TrajOptIfoptOSQPSolverProfile).
    bind_osqp_settings(osqp_eigen_solver,
                       [](tsqp::OSQPEigenSolver& self) -> OsqpEigen::Settings& { return *idle(self).solver_->settings(); });

    // ========== QPProblem (abstract base) ==========

    nb::class_<tsqp::QPProblem>(m, "QPProblem",
        "Abstract base class for QP problems (convexified NLP)")
        .def("addConstraintSet", &tsqp::QPProblem::addConstraintSet, "constraint_set"_a,
             "Add a set of constraints")
        .def("addCostSet", &tsqp::QPProblem::addCostSet,
             "constraint_set"_a, "penalty_type"_a,
             "Add a cost term with specified penalty type")
        .def("setup", &tsqp::QPProblem::setup,
             "Setup the QP problem (call after adding all sets)")
        .def("getVariableBounds", &tsqp::QPProblem::getVariableBounds,
             "Physical variable bounds in getVariableValues() order, as copies. Excludes QP slack variables.")
        .def("getVariableValues", &tsqp::QPProblem::getVariableValues,
             "Get current optimization variable values")
        .def("setVariables",
             [](tsqp::QPProblem& self, const Eigen::Ref<const Eigen::VectorXd>& x) {
                 if (x.size() != self.getNumNLPVars())
                     throw VariablesSizeError("setVariables: x has " + std::to_string(x.size()) +
                                              " entries; the problem has getNumNLPVars() = " +
                                              std::to_string(self.getNumNLPVars()) + " variables");
                 self.setVariables(x.data());
             },
             "x"_a,
             "Set the NLP variables and update every component (a TrajOptQPProblem also recounts "
             "its dynamic rows). Raises VariablesSizeError unless len(x) == getNumNLPVars().")
        .def("convexify", &tsqp::QPProblem::convexify,
             "Run the full convexification routine")
        .def("evaluateTotalConvexCost",
             [](const tsqp::QPProblem& self, const Eigen::Ref<const Eigen::VectorXd>& var_vals) {
                 validate_qp_solution(self, var_vals, "evaluateTotalConvexCost");
                 return self.evaluateTotalConvexCost(var_vals);
             },
             "var_vals"_a,
             "Evaluate the convexified total cost at var_vals.\n\n"
             "Args:\n"
             "    var_vals: A point of the QP built by the last convexify(): getNumQPVars()\n"
             "        entries, the NLP variables followed by the slack variables, as in a QP\n"
             "        solution. To evaluate at an NLP point, append zeros for the slacks.\n\n"
             "Returns:\n"
             "    The sum of evaluateConvexCosts(var_vals).\n\n"
             "Raises:\n"
             "    QPSolutionSizeError: if var_vals does not have getNumQPVars() entries.\n"
             "    NotConvexifiedError: before the first convexify().")
        .def("evaluateConvexCosts",
             [](const tsqp::QPProblem& self, const Eigen::Ref<const Eigen::VectorXd>& var_vals) {
                 validate_qp_solution(self, var_vals, "evaluateConvexCosts");
                 return self.evaluateConvexCosts(var_vals);
             },
             "var_vals"_a,
             "Evaluate each cost term of the convexified problem at var_vals.\n\n"
             "Args:\n"
             "    var_vals: A point of the QP built by the last convexify(): getNumQPVars()\n"
             "        entries, the NLP variables followed by the slack variables, as in a QP\n"
             "        solution. To evaluate at an NLP point, append zeros for the slacks.\n\n"
             "Returns:\n"
             "    One convexified cost per cost term, in getNLPCostNames() order.\n\n"
             "Raises:\n"
             "    QPSolutionSizeError: if var_vals does not have getNumQPVars() entries.\n"
             "    NotConvexifiedError: before the first convexify().")
        .def("getTotalExactCost", &tsqp::QPProblem::getTotalExactCost,
             "Get exact (non-convexified) total cost")
        .def("getExactCosts", &tsqp::QPProblem::getExactCosts,
             "Get current exact costs")
        .def("evaluateConvexConstraintViolations",
             [](const tsqp::QPProblem& self, const Eigen::Ref<const Eigen::VectorXd>& var_vals) {
                 validate_qp_solution(self, var_vals, "evaluateConvexConstraintViolations");
                 return self.evaluateConvexConstraintViolations(var_vals);
             },
             "var_vals"_a,
             "Evaluate the convexified constraint violations at var_vals.\n\n"
             "Args:\n"
             "    var_vals: A point of the QP built by the last convexify(): getNumQPVars()\n"
             "        entries, the NLP variables followed by the slack variables, as in a QP\n"
             "        solution. To evaluate at an NLP point, append zeros for the slacks.\n\n"
             "Returns:\n"
             "    One violation per constraint set, in getNLPConstraintNames() order; 0 where\n"
             "    satisfied.\n\n"
             "Raises:\n"
             "    QPSolutionSizeError: if var_vals does not have getNumQPVars() entries.\n"
             "    NotConvexifiedError: before the first convexify().")
        .def("getExactConstraintViolations", &tsqp::QPProblem::getExactConstraintViolations,
             "Get current exact constraint violations")
        .def("setSumConstraintSetViolations", &tsqp::QPProblem::setSumConstraintSetViolations, "sum"_a,
             "Reduce a merit unit's row violations to their sum (True) or to the largest (False) in "
             "ConstraintViolations.raw. TrustRegionSQPSolver.init() overwrites this with "
             "SQPParameters.sum_constraint_set_violations.")
        .def("scaleBoxSize", &tsqp::QPProblem::scaleBoxSize, "scale"_a,
             "Uniformly scale the trust region box size")
        .def("setBoxSize", &tsqp::QPProblem::setBoxSize, "box_size"_a,
             "Set trust region box size")
        .def("setConstraintMeritCoeff", &tsqp::QPProblem::setConstraintMeritCoeff,
             "merit_coeff"_a, "Set constraint merit coefficients")
        .def("getBoxSize", nb::overload_cast<>(&tsqp::QPProblem::getBoxSize, nb::const_),
             "Get trust region box size")
        .def("getConstraintMeritCoeff", &tsqp::QPProblem::getConstraintMeritCoeff,
             "Get the constraint merit coefficients, one per constraint set")
        // The convex model the last convexify() built: x'Hx + g'x (no 1/2, as evaluateTotalConvexCost
        // and OSQPEigenSolver read H) over getNumQPVars() variables, s.t. lower <= A x <= upper over
        // getNumQPConstraints() rows
        .def("getHessian", [](const tsqp::QPProblem& self) { return compressed(self.getHessian()); },
             "The QP Hessian (sparse, getNumQPVars() square), from the last convexify()")
        .def("getGradient", &tsqp::QPProblem::getGradient,
             "The QP gradient (getNumQPVars()), from the last convexify()")
        .def("getConstraintMatrix",
             [](const tsqp::QPProblem& self) { return compressed(self.getConstraintMatrix()); },
             "The QP constraint matrix (sparse, getNumQPConstraints() x getNumQPVars()), from the "
             "last convexify()")
        .def("getBoundsLower", &tsqp::QPProblem::getBoundsLower,
             "The QP constraint lower bounds (getNumQPConstraints()), from the last convexify()")
        .def("getBoundsUpper", &tsqp::QPProblem::getBoundsUpper,
             "The QP constraint upper bounds (getNumQPConstraints()), from the last convexify()")
        .def("print", &tsqp::QPProblem::print, "Print problem to console")
        .def("getNumNLPVars", &tsqp::QPProblem::getNumNLPVars,
             "Number of NLP variables")
        .def("getNumNLPConstraints", &tsqp::QPProblem::getNumNLPConstraints,
             "Number of NLP constraints")
        .def("getNumNLPCosts", &tsqp::QPProblem::getNumNLPCosts,
             "Number of NLP cost terms")
        .def("getNumQPVars", &tsqp::QPProblem::getNumQPVars,
             "Number of QP variables (includes slack)")
        .def("getNumQPConstraints", &tsqp::QPProblem::getNumQPConstraints,
             "Number of QP constraints")
        .def("getNLPConstraintNames", &tsqp::QPProblem::getNLPConstraintNames,
             nb::rv_policy::reference_internal, "Get constraint names")
        .def("getNLPCostNames", &tsqp::QPProblem::getNLPCostNames,
             nb::rv_policy::reference_internal, "Get cost names");

    // ========== TrajOptQPProblem ==========
    // The QP problem tesseract_planning's TrajOpt-Ifopt planner builds
    // (trajopt_ifopt_motion_planner.cpp): costs and constraints go straight in. Its exact merit
    // weights each cost row by its coefficient, as its convex model does, and counts
    // every cost term once; it keeps one merit coefficient per constraint set.
    // Bound as TrajOptQPProblemBinding, which records the Python references for the GC (gh-456)
    nb::class_<TrajOptQPProblemBinding, tsqp::QPProblem>(
        m, "TrajOptQPProblem",
        "QP problem over trajopt_ifopt variables: the problem tesseract_planning's\n"
        "TrajOpt-Ifopt planner builds. Costs and constraints are added directly.",
        nb::type_slots(trajopt_qp_problem_slots))
        .def(nb::init<std::shared_ptr<trajopt_ifopt::Variables>>(), "variables"_a,
             "Construct over the optimization variables (e.g. createNodesVariables(...))")
        .def("addConstraintSet", &TrajOptQPProblemBinding::addConstraintSet, "constraint_set"_a)
        .def("addCostSet", &TrajOptQPProblemBinding::addCostSet,
             "constraint_set"_a, "penalty_type"_a)
        .def("setup", &tsqp::TrajOptQPProblem::setup)
        .def("convexify", &tsqp::TrajOptQPProblem::convexify)
        .def("print", &tsqp::TrajOptQPProblem::print);

    // ========== SQPCallback ==========
    // NOTE: PySQPCallback trampoline allows Python subclasses
    nb::class_<QPProblemView, tsqp::QPProblem>(
        m, "QPProblemView",
        "The problem an SQPCallback receives from a solve whose problem has no Python object (one a\n"
        "planner built in C++). Valid only during that call; afterwards every method raises\n"
        "QPProblemExpiredError.");

    nb::class_<tsqp::SQPCallback, PySQPCallback>(
        m, "SQPCallback", "Base class for SQP optimization callbacks")
        .def(nb::init<>())
        .def("execute", &tsqp::SQPCallback::execute, "problem"_a, "sqp_results"_a,
             "Called during SQP. Return false to stop optimization. problem is valid only during "
             "the call: a problem passed to solve() from Python arrives as that object; one a "
             "planner built in C++ arrives as a QPProblemView, which raises QPProblemExpiredError "
             "once the call has returned. sqp_results is a copy the callback may keep.");

    // ========== PIQP ==========
    nb::enum_<piqp::KKTSolver>(m, "PIQPKKTSolver", "PIQP's KKT system solver")
        .value("dense_cholesky", piqp::KKTSolver::dense_cholesky)
        .value("sparse_ldlt", piqp::KKTSolver::sparse_ldlt)
        .value("sparse_ldlt_eq_cond", piqp::KKTSolver::sparse_ldlt_eq_cond)
        .value("sparse_ldlt_ineq_cond", piqp::KKTSolver::sparse_ldlt_ineq_cond)
        .value("sparse_ldlt_cond", piqp::KKTSolver::sparse_ldlt_cond)
        .value("sparse_multistage", piqp::KKTSolver::sparse_multistage,
               "Block-tridiagonal-arrow factorization of a multistage QP; needs PIQP built with BLASFEO")
        .value("sparse_multistage_parallel", piqp::KKTSolver::sparse_multistage_parallel,
               "sparse_multistage across threads; needs PIQP built with BLASFEO and OpenMP");

    nb::enum_<piqp::Status>(m, "PIQPStatus", "PIQP's status of a solve, a jvp or a vjp")
        .value("PIQP_SOLVED", piqp::Status::PIQP_SOLVED)
        .value("PIQP_MAX_ITER_REACHED", piqp::Status::PIQP_MAX_ITER_REACHED)
        .value("PIQP_PRIMAL_INFEASIBLE", piqp::Status::PIQP_PRIMAL_INFEASIBLE)
        .value("PIQP_DUAL_INFEASIBLE", piqp::Status::PIQP_DUAL_INFEASIBLE)
        .value("PIQP_NUMERICS", piqp::Status::PIQP_NUMERICS)
        .value("PIQP_UNSOLVED", piqp::Status::PIQP_UNSOLVED)
        .value("PIQP_INVALID_SETTINGS", piqp::Status::PIQP_INVALID_SETTINGS);

    auto piqp_settings = nb::class_<piqp::Settings<double>>(m, "PIQPSettings", "PIQP solver settings (piqp::Settings<double>)");
    piqp_settings
        .def(nb::init<>(), "PIQP's own defaults")
        .def_prop_rw("rho_init", piqp_setting_getter(&piqp::Settings<double>::rho_init), piqp_setting_setter(&piqp::Settings<double>::rho_init), "Initial primal proximal penalty")
        .def_prop_rw("delta_init", piqp_setting_getter(&piqp::Settings<double>::delta_init), piqp_setting_setter(&piqp::Settings<double>::delta_init), "Initial augmented Lagrangian penalty")
        .def_prop_rw("eps_abs", piqp_setting_getter(&piqp::Settings<double>::eps_abs), piqp_setting_setter(&piqp::Settings<double>::eps_abs), "Absolute tolerance")
        .def_prop_rw("eps_rel", piqp_setting_getter(&piqp::Settings<double>::eps_rel), piqp_setting_setter(&piqp::Settings<double>::eps_rel), "Relative tolerance")
        .def_prop_rw("check_duality_gap", piqp_setting_getter(&piqp::Settings<double>::check_duality_gap), piqp_setting_setter(&piqp::Settings<double>::check_duality_gap), "Also stop on the duality gap")
        .def_prop_rw("eps_duality_gap_abs", piqp_setting_getter(&piqp::Settings<double>::eps_duality_gap_abs), piqp_setting_setter(&piqp::Settings<double>::eps_duality_gap_abs), "Absolute duality gap tolerance")
        .def_prop_rw("eps_duality_gap_rel", piqp_setting_getter(&piqp::Settings<double>::eps_duality_gap_rel), piqp_setting_setter(&piqp::Settings<double>::eps_duality_gap_rel), "Relative duality gap tolerance")
        .def_prop_rw("infeasibility_threshold", piqp_setting_getter(&piqp::Settings<double>::infeasibility_threshold), piqp_setting_setter(&piqp::Settings<double>::infeasibility_threshold), "Threshold for the infeasibility detection")
        .def_prop_rw("reg_lower_limit", piqp_setting_getter(&piqp::Settings<double>::reg_lower_limit), piqp_setting_setter(&piqp::Settings<double>::reg_lower_limit), "Lower limit of the regularization")
        .def_prop_rw("reg_finetune_lower_limit", piqp_setting_getter(&piqp::Settings<double>::reg_finetune_lower_limit), piqp_setting_setter(&piqp::Settings<double>::reg_finetune_lower_limit), "Fine-tune lower limit of the regularization")
        .def_prop_rw("reg_finetune_primal_update_threshold", piqp_setting_getter(&piqp::Settings<double>::reg_finetune_primal_update_threshold), piqp_setting_setter(&piqp::Settings<double>::reg_finetune_primal_update_threshold), "Primal updates before fine-tuning the regularization")
        .def_prop_rw("reg_finetune_dual_update_threshold", piqp_setting_getter(&piqp::Settings<double>::reg_finetune_dual_update_threshold), piqp_setting_setter(&piqp::Settings<double>::reg_finetune_dual_update_threshold), "Dual updates before fine-tuning the regularization")
        .def_prop_rw("max_iter", piqp_setting_getter(&piqp::Settings<double>::max_iter), piqp_setting_setter(&piqp::Settings<double>::max_iter), "Maximum number of iterations")
        .def_prop_rw("max_factor_retires", piqp_setting_getter(&piqp::Settings<double>::max_factor_retires), piqp_setting_setter(&piqp::Settings<double>::max_factor_retires), "Maximum number of factorization retries")
        .def_prop_rw("preconditioner_scale_cost", piqp_setting_getter(&piqp::Settings<double>::preconditioner_scale_cost), piqp_setting_setter(&piqp::Settings<double>::preconditioner_scale_cost), "Scale the cost in the preconditioner")
        .def_prop_rw("preconditioner_reuse_on_update", piqp_setting_getter(&piqp::Settings<double>::preconditioner_reuse_on_update), piqp_setting_setter(&piqp::Settings<double>::preconditioner_reuse_on_update), "Reuse the preconditioner when the problem is updated")
        .def_prop_rw("preconditioner_iter", piqp_setting_getter(&piqp::Settings<double>::preconditioner_iter), piqp_setting_setter(&piqp::Settings<double>::preconditioner_iter), "Preconditioner iterations")
        .def_prop_rw("tau", piqp_setting_getter(&piqp::Settings<double>::tau), piqp_setting_setter(&piqp::Settings<double>::tau), "Maximum step size fraction to the boundary")
        .def_prop_rw("kkt_solver", piqp_setting_getter(&piqp::Settings<double>::kkt_solver), piqp_setting_setter(&piqp::Settings<double>::kkt_solver), "KKT system solver")
        .def_prop_rw("iterative_refinement_always_enabled", piqp_setting_getter(&piqp::Settings<double>::iterative_refinement_always_enabled), piqp_setting_setter(&piqp::Settings<double>::iterative_refinement_always_enabled), "Always run iterative refinement")
        .def_prop_rw("iterative_refinement_eps_abs", piqp_setting_getter(&piqp::Settings<double>::iterative_refinement_eps_abs), piqp_setting_setter(&piqp::Settings<double>::iterative_refinement_eps_abs), "Iterative refinement absolute tolerance")
        .def_prop_rw("iterative_refinement_eps_rel", piqp_setting_getter(&piqp::Settings<double>::iterative_refinement_eps_rel), piqp_setting_setter(&piqp::Settings<double>::iterative_refinement_eps_rel), "Iterative refinement relative tolerance")
        .def_prop_rw("iterative_refinement_max_iter", piqp_setting_getter(&piqp::Settings<double>::iterative_refinement_max_iter), piqp_setting_setter(&piqp::Settings<double>::iterative_refinement_max_iter), "Iterative refinement maximum iterations")
        .def_prop_rw("iterative_refinement_min_improvement_rate", piqp_setting_getter(&piqp::Settings<double>::iterative_refinement_min_improvement_rate), piqp_setting_setter(&piqp::Settings<double>::iterative_refinement_min_improvement_rate), "Iterative refinement minimum improvement rate")
        .def_prop_rw("iterative_refinement_static_regularization_eps", piqp_setting_getter(&piqp::Settings<double>::iterative_refinement_static_regularization_eps), piqp_setting_setter(&piqp::Settings<double>::iterative_refinement_static_regularization_eps), "Iterative refinement static regularization")
        .def_prop_rw("iterative_refinement_static_regularization_rel", piqp_setting_getter(&piqp::Settings<double>::iterative_refinement_static_regularization_rel), piqp_setting_setter(&piqp::Settings<double>::iterative_refinement_static_regularization_rel), "Iterative refinement relative static regularization")
        .def_prop_rw("verbose", piqp_setting_getter(&piqp::Settings<double>::verbose), piqp_setting_setter(&piqp::Settings<double>::verbose), "Print solver progress")
        .def_prop_rw("compute_timings", piqp_setting_getter(&piqp::Settings<double>::compute_timings), piqp_setting_setter(&piqp::Settings<double>::compute_timings), "Measure the solver timings")
        // PIQP 0.8's derivatives. __eq__ below does not compare these four until
        // tesseract_planning's settings_utils.h does (trajopt#638).
        .def_prop_rw("enable_derivatives", piqp_setting_getter(&piqp::Settings<double>::enable_derivatives), piqp_setting_setter(&piqp::Settings<double>::enable_derivatives),
                "Allocate the workspace jvp() and vjp() need; read when PIQP is set up")
        .def_prop_rw("derivative_smoothing", piqp_setting_getter(&piqp::Settings<double>::derivative_smoothing), piqp_setting_setter(&piqp::Settings<double>::derivative_smoothing),
                "Differentiate at the nearby point whose slacks times duals equal derivative_smoothing_mu, "
                "not at the solution: smooth across active-set changes, at the cost of a bias")
        .def_prop_rw("derivative_smoothing_mu", piqp_setting_getter(&piqp::Settings<double>::derivative_smoothing_mu), piqp_setting_setter(&piqp::Settings<double>::derivative_smoothing_mu),
                "The smoothing parameter mu")
        .def_prop_rw("derivative_smoothing_max_iter", piqp_setting_getter(&piqp::Settings<double>::derivative_smoothing_max_iter), piqp_setting_setter(&piqp::Settings<double>::derivative_smoothing_max_iter),
                "Maximum Newton iterations to find the smoothed point");
    // tesseract::motion_planners::operator== (piqp/settings_utils.h): relative tolerance of float
    // epsilon (no absolute floor) on the floating-point fields, exact on the rest. ADL does not
    // find it from piqp::Settings, so the operator is named.
    piqp_settings
        .def("__eq__", [](const piqp::Settings<double>& a, const piqp::Settings<double>& b) {
            return tesseract::motion_planners::operator==(a, b);
        }, TNB_EQ_ATTRS)
        .def("__ne__", [](const piqp::Settings<double>& a, const piqp::Settings<double>& b) {
            return !tesseract::motion_planners::operator==(a, b);
        }, TNB_NE_ATTRS);
    piqp_settings.attr("__hash__") = nb::none();  // mutable value type, as bind_value_equality

    // What a solve leaves in PIQP, in PIQP's form of the QP (PIQPSolver's docstring). Every record
    // is a copy taken when it is read: PIQP overwrites its own at the next setup, solve, jvp or vjp.
    nb::class_<piqp::Info<double>>(m, "PIQPInfo", "PIQP's report of a solve (piqp::Info<double>)")
        .def_ro("status", &piqp::Info<double>::status, "How the solve ended")
        .def_ro("iter", &piqp::Info<double>::iter, "Interior point iterations")
        .def_ro("rho", &piqp::Info<double>::rho, "Final primal proximal penalty")
        .def_ro("delta", &piqp::Info<double>::delta, "Final augmented Lagrangian penalty")
        .def_ro("mu", &piqp::Info<double>::mu, "Mean product of slack and dual over the finite bounds, at the last iteration")
        .def_ro("primal_res", &piqp::Info<double>::primal_res, "Primal residual, compared to eps_abs")
        .def_ro("primal_res_rel", &piqp::Info<double>::primal_res_rel, "Relative primal residual, compared to eps_rel")
        .def_ro("dual_res", &piqp::Info<double>::dual_res, "Dual residual, compared to eps_abs")
        .def_ro("dual_res_rel", &piqp::Info<double>::dual_res_rel, "Relative dual residual, compared to eps_rel")
        .def_ro("primal_obj", &piqp::Info<double>::primal_obj, "Primal objective, 1/2 x'Px + c'x")
        .def_ro("dual_obj", &piqp::Info<double>::dual_obj, "Dual objective")
        .def_ro("duality_gap", &piqp::Info<double>::duality_gap, "Duality gap, compared to eps_duality_gap_abs")
        .def_ro("duality_gap_rel", &piqp::Info<double>::duality_gap_rel, "Relative duality gap, compared to eps_duality_gap_rel")
        .def_ro("factor_retires", &piqp::Info<double>::factor_retires, "Factorization retries")
        // The times are 0 unless settings.compute_timings was set, in seconds
        .def_ro("setup_time", &piqp::Info<double>::setup_time,
                "Time of the last setup [s]; a solve that reused the setup leaves it unchanged")
        .def_ro("update_time", &piqp::Info<double>::update_time,
                "Time to pass new bounds to a reused setup [s]; 0 after a solve that set PIQP up")
        .def_ro("solve_time", &piqp::Info<double>::solve_time, "Time of the interior point iterations [s]")
        .def_ro("kkt_factor_time", &piqp::Info<double>::kkt_factor_time,
                "Part of solve_time spent factoring the KKT matrix [s]")
        .def_ro("kkt_solve_time", &piqp::Info<double>::kkt_solve_time,
                "Part of solve_time spent solving with the factored KKT matrix [s]")
        .def_ro("run_time", &piqp::Info<double>::run_time,
                "solve_time plus setup_time, or plus update_time after a solve that reused the setup [s]");

    auto piqp_result_class = nb::class_<piqp::Result<double>>(
        m, "PIQPResult",
        "The solution of PIQP's last solve with its duals and slacks (piqp::Result<double>).\n\n"
        "The optimality conditions it satisfies, in PIQP's form of the QP:\n"
        "P x + c + A' y + G' (z_u - z_l) + (z_bu - z_bl) = 0, with every z >= 0.");
    bind_piqp_variables(piqp_result_class);
    piqp_result_class.def_prop_ro(
        "info", [](const piqp::Result<double>& self) { return self.info; }, "PIQP's report of the solve");

    auto piqp_jvp_result_class = nb::class_<piqp::JVPResult<double>>(
        m, "PIQPJVPResult",
        "The tangent of the solution along a perturbation of the QP data (piqp::JVPResult<double>).\n\n"
        "Each vector is the directional derivative of the PIQPResult vector of the same name. Valid\n"
        "only when status is PIQP_SOLVED.");
    piqp_jvp_result_class.def_ro("status", &piqp::JVPResult<double>::status,
                                 "PIQP_UNSOLVED before the first jvp() and after the QP changed, else the "
                                 "status of the last jvp()");
    bind_piqp_variables(piqp_jvp_result_class);

    using PIQPVJPResult = piqp::sparse::VJPResult<double, int>;
    nb::class_<PIQPVJPResult>(
        m, "PIQPVJPResult",
        "The gradient of a scalar loss with respect to the QP data (piqp::sparse::VJPResult).\n\n"
        "Valid only when status is PIQP_SOLVED. The gradient of an infinite bound is 0.")
        .def_ro("status", &PIQPVJPResult::status,
                "PIQP_UNSOLVED before the first vjp() and after the QP changed, else the status of the "
                "last vjp()")
        .def_prop_ro("P", [](const PIQPVJPResult& self) -> PIQPSparseMatrix { return self.P; },
                     "With respect to the symmetric P = 2H, on the upper triangle PIQPSolver passes: the "
                     "derivative with respect to a stored off-diagonal entry is twice the entry here")
        .def_prop_ro("A", [](const PIQPVJPResult& self) -> PIQPSparseMatrix { return self.A; },
                     "With respect to the equality rows' coefficients, on their sparsity pattern")
        .def_prop_ro("G", [](const PIQPVJPResult& self) -> PIQPSparseMatrix { return self.G; },
                     "With respect to the inequality rows' coefficients, on their sparsity pattern")
        .def_prop_ro("c", [](const PIQPVJPResult& self) -> Eigen::VectorXd { return self.c; },
                     "With respect to the gradient (num_vars)")
        .def_prop_ro("b", [](const PIQPVJPResult& self) -> Eigen::VectorXd { return self.b; },
                     "With respect to the equality rows' right-hand side, in equalityRows() order")
        .def_prop_ro("h_l", [](const PIQPVJPResult& self) -> Eigen::VectorXd { return self.h_l; },
                     "With respect to the inequality rows' lower bounds, in inequalityRows() order")
        .def_prop_ro("h_u", [](const PIQPVJPResult& self) -> Eigen::VectorXd { return self.h_u; },
                     "With respect to the inequality rows' upper bounds, in inequalityRows() order")
        .def_prop_ro("x_l", [](const PIQPVJPResult& self) -> Eigen::VectorXd { return self.x_l; },
                     "With respect to the variable lower bounds (num_vars)")
        .def_prop_ro("x_u", [](const PIQPVJPResult& self) -> Eigen::VectorXd { return self.x_u; },
                     "With respect to the variable upper bounds (num_vars)");

    // piqp::SparseSolver<double> as PIQPSolver::solver() hands it out: what the last solve left,
    // and the derivatives. Its setup(), update(), solve() and settings() stay unbound: PIQPSolver
    // drives them and keeps the row partition and the reuse of the setup consistent with them.
    nb::class_<PIQPSparseSolver>(
        m, "PIQPSparseSolver",
        "The PIQP solver inside a PIQPSolver (piqp::SparseSolver<double>): the result of its last\n"
        "solve and the derivatives of that solution with respect to the QP data.\n\n"
        "jvp() and vjp() need settings.enable_derivatives set before the solve, and a solve that\n"
        "ended PIQP_SOLVED or PIQP_MAX_ITER_REACHED. The first call after a solve factors the KKT\n"
        "matrix at the solution; later calls reuse the factorization. Arguments left out are zero.\n"
        "Perturbations and gradients are in PIQP's form of the QP (see PIQPSolver).")
        .def("result", &piqp_result,
             "The last solve's solution, duals, slacks and info, as a copy. Raises PIQPNotRunError "
             "before a solve has reached PIQP and after a solve PIQP refused to run.")
        .def("jvp",
             [](PIQPSparseSolver& self, const std::optional<PIQPSparseMatrix>& dP,
                const std::optional<Eigen::VectorXd>& dc, const std::optional<PIQPSparseMatrix>& dA,
                const std::optional<Eigen::VectorXd>& db, const std::optional<PIQPSparseMatrix>& dG,
                const std::optional<Eigen::VectorXd>& dh_l, const std::optional<Eigen::VectorXd>& dh_u,
                const std::optional<Eigen::VectorXd>& dx_l, const std::optional<Eigen::VectorXd>& dx_u) {
                 const QPSolverUse use(self);
                 nb::gil_scoped_release release;
                 return self.jvp(piqp_ref(dP), piqp_ref(dc), piqp_ref(dA), piqp_ref(db), piqp_ref(dG),
                                 piqp_ref(dh_l), piqp_ref(dh_u), piqp_ref(dx_l), piqp_ref(dx_u));
             },
             "dP"_a = nb::none(), "dc"_a = nb::none(), "dA"_a = nb::none(), "db"_a = nb::none(),
             "dG"_a = nb::none(), "dh_l"_a = nb::none(), "dh_u"_a = nb::none(), "dx_l"_a = nb::none(),
             "dx_u"_a = nb::none(),
             "Forward mode (releases the GIL): the tangent of the solution along a perturbation of the QP data, read "
             "with jvp_result(). dP is symmetric and only its upper triangle is read. Returns "
             "PIQP_SOLVED when the tangent is valid; PIQP reports a perturbation of the wrong size "
             "as PIQP_INVALID_SETTINGS.")
        .def("jvp_result", [](const PIQPSparseSolver& self) { return idle(self).jvp_result(); },
             "The tangent of the last jvp(), as a copy")
        .def("vjp",
             [](PIQPSparseSolver& self, const std::optional<Eigen::VectorXd>& grad_x,
                const std::optional<Eigen::VectorXd>& grad_y, const std::optional<Eigen::VectorXd>& grad_z_l,
                const std::optional<Eigen::VectorXd>& grad_z_u, const std::optional<Eigen::VectorXd>& grad_z_bl,
                const std::optional<Eigen::VectorXd>& grad_z_bu, const std::optional<Eigen::VectorXd>& grad_s_l,
                const std::optional<Eigen::VectorXd>& grad_s_u, const std::optional<Eigen::VectorXd>& grad_s_bl,
                const std::optional<Eigen::VectorXd>& grad_s_bu) {
                 const QPSolverUse use(self);
                 nb::gil_scoped_release release;
                 return self.vjp(piqp_ref(grad_x), piqp_ref(grad_y), piqp_ref(grad_z_l), piqp_ref(grad_z_u),
                                 piqp_ref(grad_z_bl), piqp_ref(grad_z_bu), piqp_ref(grad_s_l),
                                 piqp_ref(grad_s_u), piqp_ref(grad_s_bl), piqp_ref(grad_s_bu));
             },
             "grad_x"_a = nb::none(), "grad_y"_a = nb::none(), "grad_z_l"_a = nb::none(),
             "grad_z_u"_a = nb::none(), "grad_z_bl"_a = nb::none(), "grad_z_bu"_a = nb::none(),
             "grad_s_l"_a = nb::none(), "grad_s_u"_a = nb::none(), "grad_s_bl"_a = nb::none(),
             "grad_s_bu"_a = nb::none(),
             "Reverse mode (releases the GIL): from the gradient of a scalar loss with respect to the solution, the "
             "gradient of the loss with respect to the QP data, read with vjp_result(). Returns "
             "PIQP_SOLVED when the gradient is valid; PIQP reports a gradient of the wrong size as "
             "PIQP_INVALID_SETTINGS.")
        .def("vjp_result", [](const PIQPSparseSolver& self) { return idle(self).vjp_result(); },
             "The gradient of the last vjp(), as a copy");

    nb::class_<tsqp::PIQPSolver, tsqp::QPSolver>(
        m, "PIQPSolver",
        "PIQP-based (interior point) QP solver.\n\n"
        "It passes the QP `x'Hx + g'x, lower <= A x <= upper` to PIQP as\n"
        "`1/2 x'Px + c'x, A_eq x = b, h_l <= G x <= h_u, x_l <= x <= x_u` with P = 2H and c = g.\n"
        "Rows with equal bounds are the equalities (equalityRows()); rows that store a single\n"
        "coefficient, not zero, are variable bounds, each bound divided by its coefficient; the\n"
        "other rows are the inequalities (inequalityRows()); rows unbounded on both sides are\n"
        "dropped.")
        .def(nb::init<>(), "With trajopt's default PIQP settings")
        .def_prop_rw("settings",
                     [](tsqp::PIQPSolver& self) -> piqp::Settings<double>& { return idle(self).settings; },
                     [](tsqp::PIQPSolver& self, const piqp::Settings<double>& settings) {
                         idle(self).settings = settings;
                     },
                     nb::for_getter(nb::rv_policy::reference_internal),
                     "PIQP settings, applied when the solver is next set up")
        .def_static("defaultSettings", [] {
            piqp::Settings<double> settings;
            tsqp::PIQPSolver::setDefaultPIQPSettings(settings);
            return settings;
        }, "The PIQP settings trajopt uses by default")
        .def("reusedSetup", [](const tsqp::PIQPSolver& self) { return idle(self).reusedSetup(); },
             "Whether the last solve reused the previous setup (only the vectors changed)")
        .def("solver", [](tsqp::PIQPSolver& self) -> PIQPSparseSolver& { return idle(self).solver(); },
             nb::rv_policy::reference_internal,
             "The PIQP solver: the result of the last solve (solution, duals, info) and its derivatives")
        .def("equalityRows", [](const tsqp::PIQPSolver& self) { return idle(self).equalityRows(); },
             "The constraint rows passed to PIQP as equalities at its last setup, in the order of "
             "PIQPResult.y")
        .def("inequalityRows", [](const tsqp::PIQPSolver& self) { return idle(self).inequalityRows(); },
             "The constraint rows passed to PIQP as two-sided inequalities at its last setup, in the "
             "order of PIQPResult.z_l and z_u")
        .def("numVars", [](const tsqp::PIQPSolver& self) { return idle(self).getNumVars(); }, "num_vars of the last init(); 0 before it")
        .def("numConstraints", [](const tsqp::PIQPSolver& self) { return idle(self).getNumConstraints(); }, "num_cnts of the last init(); 0 before it");

    // ========== TrustRegionSQPSolver ==========

    nb::class_<tsqp::TrustRegionSQPSolver>(
        m, "TrustRegionSQPSolver",
        "Trust region SQP solver for trajectory optimization.\n\n"
        "Key methods for incremental optimization:\n"
        "  - init(qp_prob): Initialize solver with problem\n"
        "  - stepSQPSolver(): Run ONE SQP iteration (for real-time control)\n"
        "  - getResults(): Get current optimization results\n"
        "  - setBoxSize(): Control trust region size",
        nb::type_slots(trust_region_sqp_solver_slots))
        .def(nb::init<std::shared_ptr<tsqp::QPSolver>>(), "qp_solver"_a,
             "Construct with a QP solver (e.g., OSQPEigenSolver)")
        .def("init",
             [](tsqp::TrustRegionSQPSolver& self, const std::shared_ptr<tsqp::QPProblem>& qp_prob) {
                 const SQPSolverUse use(self);
                 return self.init(qp_prob);
             },
             "qp_prob"_a,
             "Initialize the solver with a QP problem for incremental solving")
        .def("solve",
             [](tsqp::TrustRegionSQPSolver& self, const std::shared_ptr<tsqp::QPProblem>& qp_prob) {
                 const SQPSolverUse use(self);
                 nb::gil_scoped_release release;
                 self.solve(qp_prob);
             },
             "qp_prob"_a, "Run complete SQP optimization")
        .def("stepSQPSolver",
             [](tsqp::TrustRegionSQPSolver& self) {
                 const SQPSolverUse use(self);
                 return self.stepSQPSolver();
             },
             "Run a SINGLE SQP convexification step.\n\n"
             "Used for online planning, where the caller updates the problem between steps.\n\n"
             "Returns True when no further step should follow at the current penalty: the step\n"
             "converged, the QP failure budget was spent, or a callback stopped the solve;\n"
             "getStatus() tells which. It does not mean the SQP solver has converged.\n\n"
             "Example:\n"
             "```python\n"
             "solver.init(problem)\n"
             "while solver.getStatus() == SQPStatus.RUNNING:\n"
             "    solver.stepSQPSolver()\n"
             "    # Check constraints, update environment, etc.\n"
             "```")
        .def("verifySQPSolverConvergence", &tsqp::TrustRegionSQPSolver::verifySQPSolverConvergence,
             "Check if SQP constraints are satisfied")
        .def("adjustPenalty", &tsqp::TrustRegionSQPSolver::adjustPenalty,
             "Increase penalty on constraints when SQP reports convergence but constraints violated")
        .def("runTrustRegionLoop",
             [](tsqp::TrustRegionSQPSolver& self) {
                 const SQPSolverUse use(self);
                 return self.runTrustRegionLoop();
             },
             "Run trust region loop (adjusts box size)")
        .def("solveQPProblem",
             [](tsqp::TrustRegionSQPSolver& self) {
                 const SQPSolverUse use(self);
                 return self.solveQPProblem();
             },
             "Solve current QP problem, store results, call callbacks")
        .def("setBoxSize", &tsqp::TrustRegionSQPSolver::setBoxSize, "box_size"_a,
             "Set trust region box size (for online planning control)")
        .def("callCallbacks", &tsqp::TrustRegionSQPSolver::callCallbacks,
             "Call all registered callbacks. Returns false if any callback returned false.")
        .def("printStepInfo", &tsqp::TrustRegionSQPSolver::printStepInfo,
             "Print info about current optimization state")
        .def("registerCallback", &tsqp::TrustRegionSQPSolver::registerCallback,
             "callback"_a, "Register an optimization callback")
        .def("getStatus", &tsqp::TrustRegionSQPSolver::getStatus,
             nb::rv_policy::reference_internal, "Get current SQP status")
        .def("getResults", &tsqp::TrustRegionSQPSolver::getResults,
             nb::rv_policy::reference_internal, "Get current SQP results")
        .def_rw("verbose", &tsqp::TrustRegionSQPSolver::verbose,
                "If true, print debug info to console")
        .def_rw("params", &tsqp::TrustRegionSQPSolver::params,
                "SQP parameters (modify before calling init/solve)")
        .def_prop_rw("qp_solver",
                     [](const tsqp::TrustRegionSQPSolver& self) { return self.qp_solver; },
                     [](tsqp::TrustRegionSQPSolver& self, std::shared_ptr<tsqp::QPSolver> solver) {
                         require_idle_sqp(self);
                         self.qp_solver = std::move(solver);
                     },
                     "The QP solver used internally. Replace only between operations.")
        .def_prop_rw("qp_problem",
                     [](const tsqp::TrustRegionSQPSolver& self) {
                         // solve() assigns qp_problem without the GIL during initialization.
                         if (solvers_in_solve().count(&self) != 0)
                             idle(*self.qp_solver);
                         return self.qp_problem;
                     },
                     [](tsqp::TrustRegionSQPSolver& self, std::shared_ptr<tsqp::QPProblem> problem) {
                         require_idle_sqp(self);
                         self.qp_problem = std::move(problem);
                     },
                     "The current QP problem. Replace only between operations.");
}
