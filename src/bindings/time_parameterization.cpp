/**
 * @file time_parameterization.cpp
 * @brief nanobind bindings for tesseract_time_parameterization
 */

#include "time_parameterization_bindings.h"

#include <utility>

// tesseract_time_parameterization
#include <tesseract/time_parameterization/time_parameterization.h>
#include <tesseract/time_parameterization/instructions_trajectory.h>
#include <tesseract/time_parameterization/totg/time_optimal_trajectory_generation.h>
#include <tesseract/time_parameterization/totg/time_optimal_trajectory_generation_profiles.h>
#include <tesseract/time_parameterization/isp/iterative_spline_parameterization.h>
#include <tesseract/time_parameterization/isp/iterative_spline_parameterization_profiles.h>
#include <tesseract/time_parameterization/kdl/constant_tcp_speed_parameterization.h>
#include <tesseract/time_parameterization/kdl/constant_tcp_speed_parameterization_profiles.h>
#include <tesseract/time_parameterization/ruckig/ruckig_trajectory_smoothing.h>
#include <tesseract/time_parameterization/ruckig/ruckig_trajectory_smoothing_profiles.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization.h>
#include <tesseract/time_parameterization/toppra/toppra_parameterization_profiles.h>
#include <tesseract/time_parameterization/utils.h>

// tesseract_command_language
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/common/profile_dictionary.h>

// tesseract_environment
#include <tesseract/environment/environment.h>

namespace tp = tesseract::time_parameterization;
namespace tcl = tesseract::command_language;
namespace tc = tesseract::common;

// rescaleTimings needs one scaling per sub-composite; upstream only assert()s it (utils.cpp),
// so a release build reads past the end of a short list.
struct ScalingsLengthError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

struct StaleTrajectoryError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// InstructionsTrajectory stores references from program.flatten() (instructions_trajectory.cpp):
// appending to `program` can reallocate its instruction vector and leave them dangling, so a
// later read returns stale values, throws, or crashes. The guard records the addresses of the
// flattened move instructions and re-flattens `program` before every call; comparing addresses
// never dereferences the stored references.
class GuardedInstructionsTrajectory {
public:
    explicit GuardedInstructionsTrajectory(tcl::CompositeInstruction& program)
        : program_(program), trajectory_(program) {
        for (const auto& instruction : program.flatten(moveFilter))
            addresses_.push_back(&instruction.get());
    }

    tp::InstructionsTrajectory& checked() {
        const auto flat = std::as_const(program_).flatten(moveFilter);
        bool same = flat.size() == addresses_.size();
        for (std::size_t k = 0; same && k < flat.size(); ++k)
            same = &flat[k].get() == addresses_[k];
        if (!same)
            throw StaleTrajectoryError("the program changed after this InstructionsTrajectory was built "
                                       "and its references into it are stale; build a new InstructionsTrajectory");
        return trajectory_;
    }

    // checked(), then `i` against size(): upstream indexes its vector unchecked. Negative
    // indices are rejected, not wrapped (upstream casts `i` to size_t).
    tp::InstructionsTrajectory& checkedAt(Eigen::Index i) {
        auto& trajectory = checked();
        if (i < 0 || i >= trajectory.size())
            throw nb::index_error(("InstructionsTrajectory: index " + std::to_string(i) +
                                   " out of range for " + std::to_string(trajectory.size()) + " waypoints").c_str());
        return trajectory;
    }

private:
    // The filter upstream's InstructionsTrajectory(program) flattens with
    static bool moveFilter(const tcl::InstructionPoly& i, const tcl::CompositeInstruction&) {
        return i.isMoveInstruction();
    }

    tcl::CompositeInstruction& program_;  // kept alive by keep_alive<1, 2>
    tp::InstructionsTrajectory trajectory_;
    std::vector<const tcl::InstructionPoly*> addresses_;
};

NB_MODULE(time_parameterization, m) {
    m.doc() = "tesseract_time_parameterization Python bindings";

    // Import Profile from tesseract_command_language for cross-module inheritance
    nb::module_::import_("tesseract_robotics.command_language");
    // Import Environment so TimeParameterization.compute's signature names the Python type
    nb::module_::import_("tesseract_robotics.environment");
    // Import SceneGraph and SceneState so RigidBodyDynamics' signature names the Python types
    nb::module_::import_("tesseract_robotics.scene_graph");
    nb::module_::import_("tesseract_robotics.state_solver");

    // ========== InstructionsTrajectory ==========
    nb::exception<StaleTrajectoryError>(m, "StaleTrajectoryError", PyExc_RuntimeError)
        .attr("__doc__") = "The program changed after the InstructionsTrajectory was built; build a new one.";
    using GIT = GuardedInstructionsTrajectory;
    nb::class_<GIT>(m, "InstructionsTrajectory")
        // Holds references into `program`: keep it alive as long as the trajectory
        .def(nb::init<tcl::CompositeInstruction&>(), "program"_a, nb::keep_alive<1, 2>(),
             "Build a trajectory view over the move instructions of `program`.\n\n"
             "The trajectory keeps `program` alive and reads and writes its waypoints in place\n"
             "(`setData` changes `program`). Once instructions are appended, inserted or erased\n"
             "in `program`, every method raises `StaleTrajectoryError`: build a new\n"
             "trajectory. Each call re-flattens `program`, O(number of instructions).\n\n"
             "Raises:\n"
             "    StaleTrajectoryError: on any method call after `program` changed (a `RuntimeError`).\n"
             "    IndexError: an index method got `i` outside `[0, size())`; negative `i` is not wrapped.")
        .def("getPosition", [](GIT& self, Eigen::Index i) -> const Eigen::VectorXd& {
            return std::as_const(self.checkedAt(i)).getPosition(i);
        }, "i"_a, "Joint positions of waypoint `i`.")
        .def("getVelocity", [](GIT& self, Eigen::Index i) -> const Eigen::VectorXd& {
            return std::as_const(self.checkedAt(i)).getVelocity(i);
        }, "i"_a, "Joint velocities of waypoint `i`.")
        .def("getAcceleration", [](GIT& self, Eigen::Index i) -> const Eigen::VectorXd& {
            return std::as_const(self.checkedAt(i)).getAcceleration(i);
        }, "i"_a, "Joint accelerations of waypoint `i`.")
        .def("getTimeFromStart", [](GIT& self, Eigen::Index i) { return self.checkedAt(i).getTimeFromStart(i); }, "i"_a, "Time of waypoint `i` from the start [s].")
        .def("setData", [](GIT& self, Eigen::Index i, const Eigen::VectorXd& velocity,
                           const Eigen::VectorXd& acceleration, double time) {
            self.checkedAt(i).setData(i, velocity, acceleration, time);
        }, "i"_a, "velocity"_a, "acceleration"_a, "time"_a, "Write velocity, acceleration and time from start [s] into waypoint `i`.")
        .def("size", [](GIT& self) { return self.checked().size(); }, "The number of waypoints.")
        .def("dof", [](GIT& self) { return self.checked().dof(); }, "The number of joints per waypoint.")
        .def("empty", [](GIT& self) { return self.checked().empty(); }, "True if there is no waypoint.")
        .def("isTimeStrictlyIncreasing", [](GIT& self) { return self.checked().isTimeStrictlyIncreasing(); }, "True if every waypoint's time is above the previous one's.");

    // ========== TimeOptimalTrajectoryGenerationCompositeProfile ==========
    auto totg_composite_profile = nb::class_<tp::TimeOptimalTrajectoryGenerationCompositeProfile, tc::Profile>(m, "TimeOptimalTrajectoryGenerationCompositeProfile")
        .def(nb::init<>())
        .def(nb::init<double, double, double, double>(),
             "max_velocity_scaling_factor"_a, "max_acceleration_scaling_factor"_a,
             "path_tolerance"_a, "min_angle_change"_a)
        .def_rw("override_limits", &tp::TimeOptimalTrajectoryGenerationCompositeProfile::override_limits, "Use `velocity_limits` / `acceleration_limits` (/ `jerk_limits`) instead of the joint group's.")
        .def_rw("velocity_limits", &tp::TimeOptimalTrajectoryGenerationCompositeProfile::velocity_limits, "Per-joint (lower, upper) velocity limits [m/s or rad/s], used when `override_limits`.")
        .def_rw("acceleration_limits", &tp::TimeOptimalTrajectoryGenerationCompositeProfile::acceleration_limits, "Per-joint (lower, upper) acceleration limits [m/s² or rad/s²], used when `override_limits`.")
        .def_rw("max_velocity_scaling_factor", &tp::TimeOptimalTrajectoryGenerationCompositeProfile::max_velocity_scaling_factor, "Fraction of the velocity limits to plan with, in (0, 1].")
        .def_rw("max_acceleration_scaling_factor", &tp::TimeOptimalTrajectoryGenerationCompositeProfile::max_acceleration_scaling_factor, "Fraction of the acceleration limits to plan with, in (0, 1].")
        .def_rw("path_tolerance", &tp::TimeOptimalTrajectoryGenerationCompositeProfile::path_tolerance, "How far the path may deviate from the waypoints where TOTG blends them [rad or m, joint space].")
        .def_rw("min_angle_change", &tp::TimeOptimalTrajectoryGenerationCompositeProfile::min_angle_change, "Smallest direction change [rad] TOTG treats as a corner to blend.")
        .def_static("createKey", &tc::Profile::createKey<tp::TimeOptimalTrajectoryGenerationCompositeProfile>, "The key every profile of this class carries in a ProfileDictionary.");
    bind_value_equality(totg_composite_profile);

    // ========== IterativeSplineParameterizationCompositeProfile ==========
    auto isp_composite_profile = nb::class_<tp::IterativeSplineParameterizationCompositeProfile, tc::Profile>(m, "IterativeSplineParameterizationCompositeProfile")
        .def(nb::init<>())
        .def(nb::init<double, double>(),
             "max_velocity_scaling_factor"_a, "max_acceleration_scaling_factor"_a)
        .def_rw("add_points", &tp::IterativeSplineParameterizationCompositeProfile::add_points, "Add points between the first two and the last two waypoints for smoother start and end.")
        .def_rw("override_limits", &tp::IterativeSplineParameterizationCompositeProfile::override_limits, "Use `velocity_limits` / `acceleration_limits` (/ `jerk_limits`) instead of the joint group's.")
        .def_rw("velocity_limits", &tp::IterativeSplineParameterizationCompositeProfile::velocity_limits, "Per-joint (lower, upper) velocity limits [m/s or rad/s], used when `override_limits`.")
        .def_rw("acceleration_limits", &tp::IterativeSplineParameterizationCompositeProfile::acceleration_limits, "Per-joint (lower, upper) acceleration limits [m/s² or rad/s²], used when `override_limits`.")
        .def_rw("max_velocity_scaling_factor", &tp::IterativeSplineParameterizationCompositeProfile::max_velocity_scaling_factor, "Fraction of the velocity limits to plan with, in (0, 1].")
        .def_rw("max_acceleration_scaling_factor", &tp::IterativeSplineParameterizationCompositeProfile::max_acceleration_scaling_factor, "Fraction of the acceleration limits to plan with, in (0, 1].")
        .def_rw("minimum_time_delta", &tp::IterativeSplineParameterizationCompositeProfile::minimum_time_delta, "Smallest time step between waypoints [s].")
        .def_static("createKey", &tc::Profile::createKey<tp::IterativeSplineParameterizationCompositeProfile>, "The key every profile of this class carries in a ProfileDictionary.");
    bind_value_equality(isp_composite_profile);

    // ========== IterativeSplineParameterizationMoveProfile ==========
    auto isp_move_profile = nb::class_<tp::IterativeSplineParameterizationMoveProfile, tc::Profile>(m, "IterativeSplineParameterizationMoveProfile")
        .def(nb::init<>())
        .def(nb::init<double, double>(),
             "max_velocity_scaling_factor"_a, "max_acceleration_scaling_factor"_a)
        .def_rw("max_velocity_scaling_factor", &tp::IterativeSplineParameterizationMoveProfile::max_velocity_scaling_factor, "Fraction of the velocity limits to plan with, in (0, 1].")
        .def_rw("max_acceleration_scaling_factor", &tp::IterativeSplineParameterizationMoveProfile::max_acceleration_scaling_factor, "Fraction of the acceleration limits to plan with, in (0, 1].")
        .def_static("createKey", &tc::Profile::createKey<tp::IterativeSplineParameterizationMoveProfile>, "The key every profile of this class carries in a ProfileDictionary.");
    bind_value_equality(isp_move_profile);

    // ========== TimeParameterization (base) ==========
    nb::class_<tp::TimeParameterization>(m, "TimeParameterization")
        .def("getName", &tp::TimeParameterization::getName, "The name this parameterization registers its profiles under.")
        // GIL released: scales with trajectory length, and only reads env, so it never fires an
        // Environment event callback (scripts/nogil_entry_points.yaml).
        .def("compute", &tp::TimeParameterization::compute,
             "composite_instruction"_a, "env"_a, "profiles"_a, nb::call_guard<nb::gil_scoped_release>());

    // ========== TimeOptimalTrajectoryGeneration ==========
    nb::class_<tp::TimeOptimalTrajectoryGeneration, tp::TimeParameterization>(m, "TimeOptimalTrajectoryGeneration")
        .def(nb::init<std::string>(), "name"_a = "TOTG");

    // ========== IterativeSplineParameterization ==========
    nb::class_<tp::IterativeSplineParameterization, tp::TimeParameterization>(m, "IterativeSplineParameterization")
        .def(nb::init<std::string>(), "name"_a = "ISP");

    // ========== ConstantTCPSpeedParameterizationCompositeProfile ==========
    auto constant_tcp_speed_composite_profile = nb::class_<tp::ConstantTCPSpeedParameterizationCompositeProfile, tc::Profile>(m, "ConstantTCPSpeedParameterizationCompositeProfile")
        .def(nb::init<>())
        .def(nb::init<double, double, double, double, double, double>(),
             "max_translational_velocity"_a,
             "max_rotational_velocity"_a,
             "max_translational_acceleration"_a,
             "max_rotational_acceleration"_a,
             "max_velocity_scaling_factor"_a = 1.0,
             "max_acceleration_scaling_factor"_a = 1.0)
        .def_rw("max_translational_velocity", &tp::ConstantTCPSpeedParameterizationCompositeProfile::max_translational_velocity, "TCP speed limit [m/s].")
        .def_rw("max_rotational_velocity", &tp::ConstantTCPSpeedParameterizationCompositeProfile::max_rotational_velocity, "TCP angular speed limit [rad/s].")
        .def_rw("max_translational_acceleration", &tp::ConstantTCPSpeedParameterizationCompositeProfile::max_translational_acceleration, "TCP acceleration limit [m/s²].")
        .def_rw("max_rotational_acceleration", &tp::ConstantTCPSpeedParameterizationCompositeProfile::max_rotational_acceleration, "TCP angular acceleration limit [rad/s²].")
        .def_rw("max_velocity_scaling_factor", &tp::ConstantTCPSpeedParameterizationCompositeProfile::max_velocity_scaling_factor, "Fraction of the velocity limits to plan with, in (0, 1].")
        .def_rw("max_acceleration_scaling_factor", &tp::ConstantTCPSpeedParameterizationCompositeProfile::max_acceleration_scaling_factor, "Fraction of the acceleration limits to plan with, in (0, 1].")
        .def_static("createKey", &tc::Profile::createKey<tp::ConstantTCPSpeedParameterizationCompositeProfile>, "The key every profile of this class carries in a ProfileDictionary.");
    bind_value_equality(constant_tcp_speed_composite_profile);

    // ========== ConstantTCPSpeedParameterization ==========
    nb::class_<tp::ConstantTCPSpeedParameterization, tp::TimeParameterization>(
        m, "ConstantTCPSpeedParameterization",
        "Time the offset TCP relative to ManipulatorInfo.working_frame, including a moving workpiece.")
        .def(nb::init<std::string>(), "name"_a = "ConstantTCPSpeed");

    // ========== RuckigTrajectorySmoothingCompositeProfile ==========
    auto ruckig_composite_profile = nb::class_<tp::RuckigTrajectorySmoothingCompositeProfile, tc::Profile>(m, "RuckigTrajectorySmoothingCompositeProfile")
        .def(nb::init<>())
        .def(nb::init<double, double>(), "duration_extension_fraction"_a, "max_duration_extension_factor"_a)
        .def_rw("duration_extension_fraction", &tp::RuckigTrajectorySmoothingCompositeProfile::duration_extension_fraction, "Fraction by which each retry stretches the segment durations.")
        .def_rw("max_duration_extension_factor", &tp::RuckigTrajectorySmoothingCompositeProfile::max_duration_extension_factor, "Largest total stretch before smoothing gives up.")
        .def_rw("override_limits", &tp::RuckigTrajectorySmoothingCompositeProfile::override_limits, "Use `velocity_limits` / `acceleration_limits` (/ `jerk_limits`) instead of the joint group's.")
        .def_rw("velocity_limits", &tp::RuckigTrajectorySmoothingCompositeProfile::velocity_limits, "Per-joint (lower, upper) velocity limits [m/s or rad/s], used when `override_limits`.")
        .def_rw("acceleration_limits", &tp::RuckigTrajectorySmoothingCompositeProfile::acceleration_limits, "Per-joint (lower, upper) acceleration limits [m/s² or rad/s²], used when `override_limits`.")
        .def_rw("jerk_limits", &tp::RuckigTrajectorySmoothingCompositeProfile::jerk_limits, "Per-joint (lower, upper) jerk limits [m/s³ or rad/s³], used when `override_limits`.")
        .def_static("createKey", &tc::Profile::createKey<tp::RuckigTrajectorySmoothingCompositeProfile>, "The key every profile of this class carries in a ProfileDictionary.");
    bind_value_equality(ruckig_composite_profile);

    // ========== RuckigTrajectorySmoothing ==========
    nb::class_<tp::RuckigTrajectorySmoothing, tp::TimeParameterization>(m, "RuckigTrajectorySmoothing")
        .def(nb::init<std::string>(), "name"_a = "RuckigTrajectorySmoothing");

    // ========== ToppraCompositeProfile ==========
    auto toppra_composite_profile = nb::class_<tp::ToppraCompositeProfile, tc::Profile>(m, "ToppraCompositeProfile")
        .def(nb::init<>())
        .def_rw("override_limits", &tp::ToppraCompositeProfile::override_limits, "Use `velocity_limits` / `acceleration_limits` instead of the joint group's.")
        .def_rw("velocity_limits", &tp::ToppraCompositeProfile::velocity_limits, "Per-joint (lower, upper) velocity limits [m/s or rad/s], used when `override_limits`.")
        .def_rw("acceleration_limits", &tp::ToppraCompositeProfile::acceleration_limits, "Per-joint (lower, upper) acceleration limits [m/s² or rad/s²], used when `override_limits`.")
        .def_rw("max_velocity_scaling_factor", &tp::ToppraCompositeProfile::max_velocity_scaling_factor, "Fraction of the velocity limits to plan with, in (0, 1].")
        .def_rw("max_acceleration_scaling_factor", &tp::ToppraCompositeProfile::max_acceleration_scaling_factor, "Fraction of the acceleration limits to plan with, in (0, 1].")
        .def_rw("max_translational_velocity", &tp::ToppraCompositeProfile::max_translational_velocity, "Tool speed limit [m/s]; not enforced unless positive.")
        .def_rw("max_rotational_velocity", &tp::ToppraCompositeProfile::max_rotational_velocity, "Tool angular speed limit [rad/s]; not enforced unless positive.")
        .def_rw("max_translational_acceleration", &tp::ToppraCompositeProfile::max_translational_acceleration, "Tool acceleration limit [m/s²]; not enforced unless positive.")
        .def_rw("max_rotational_acceleration", &tp::ToppraCompositeProfile::max_rotational_acceleration, "Tool angular acceleration limit [rad/s²]; not enforced unless positive.")
        .def_rw("cartesian_acceleration_polygon_sides", &tp::ToppraCompositeProfile::cartesian_acceleration_polygon_sides, "Sides of the polygon approximating the tool acceleration limit from inside, a multiple of four; a mixed acceleration loses at most 1 - cos(pi / sides) of the limit.")
        .def_rw("limit_torque", &tp::ToppraCompositeProfile::limit_torque, "Limit the joint torques, from the rigid-body dynamics of the environment's scene graph (Pinocchio).")
        .def_rw("torque_limits", &tp::ToppraCompositeProfile::torque_limits, "Per-joint torque [Nm] or force [N] limits; empty: the effort limits of the scene graph.")
        .def_rw("max_torque_scaling_factor", &tp::ToppraCompositeProfile::max_torque_scaling_factor, "Fraction of the torque limits to plan with, in (0, 1].")
        .def_rw("coulomb_friction", &tp::ToppraCompositeProfile::coulomb_friction, "Per-joint Coulomb friction, in the units of the torque limits; empty: none.")
        .def_rw("viscous_friction", &tp::ToppraCompositeProfile::viscous_friction, "Per-joint viscous friction, torque per joint velocity; empty: none.")
        .def_rw("payload_mass", &tp::ToppraCompositeProfile::payload_mass, "Mass of a payload carried by the tool frame [kg]; none unless positive.")
        .def_rw("payload_center_of_mass", &tp::ToppraCompositeProfile::payload_center_of_mass, "Centre of mass of the payload in the tool frame [m].")
        .def_rw("payload_inertia", &tp::ToppraCompositeProfile::payload_inertia, "Rotational inertia of the payload about its centre of mass, in the tool frame [kg m²].")
        .def_rw("max_path_deviation", &tp::ToppraCompositeProfile::max_path_deviation, "Largest joint difference [rad] the interpolating spline may stray from the straight segments between waypoints; beyond it the parameterization fails.")
        .def_rw("max_grid_step", &tp::ToppraCompositeProfile::max_grid_step, "Largest step [rad of joint-space path length] between the grid points where the limits are enforced.")
        .def_rw("min_angle_change", &tp::ToppraCompositeProfile::min_angle_change, "At least one joint must change by more than this [rad] for a waypoint to be kept.")
        .def_rw("limit_tolerance", &tp::ToppraCompositeProfile::limit_tolerance, "How far any limit may be used beyond 1 along the motion, checked also between grid points.")
        .def_rw("verification_samples", &tp::ToppraCompositeProfile::verification_samples, "Evenly spaced positions between neighbouring grid points at which the limits are checked.")
        .def_rw("max_tightening_rounds", &tp::ToppraCompositeProfile::max_tightening_rounds, "How often the limits may be tightened and the problem solved again.")
        .def_rw("allow_best_effort", &tp::ToppraCompositeProfile::allow_best_effort, "Return the trajectory even if a limit is still exceeded after the last round; the excess is logged and reported.")
        .def_static("createKey", &tc::Profile::createKey<tp::ToppraCompositeProfile>, "The key every profile of this class carries in a ProfileDictionary.");
    bind_value_equality(toppra_composite_profile);

    // ========== ToppraMoveProfile ==========
    auto toppra_move_profile = nb::class_<tp::ToppraMoveProfile, tc::Profile>(m, "ToppraMoveProfile",
        "Tool limits for the stretch of path leading to one move's waypoint, overriding the composite profile's. "
        "Not positive: the composite profile's limit; infinity lifts it for this move.")
        .def(nb::init<>())
        .def_rw("max_translational_velocity", &tp::ToppraMoveProfile::max_translational_velocity, "Tool speed limit [m/s].")
        .def_rw("max_rotational_velocity", &tp::ToppraMoveProfile::max_rotational_velocity, "Tool angular speed limit [rad/s].")
        .def_rw("max_translational_acceleration", &tp::ToppraMoveProfile::max_translational_acceleration, "Tool acceleration limit [m/s²].")
        .def_rw("max_rotational_acceleration", &tp::ToppraMoveProfile::max_rotational_acceleration, "Tool angular acceleration limit [rad/s²].")
        .def_static("createKey", &tc::Profile::createKey<tp::ToppraMoveProfile>, "The key every profile of this class carries in a ProfileDictionary.");
    bind_value_equality(toppra_move_profile);

    // ========== ToppraParameterizationReport ==========
    nb::class_<tp::ToppraParameterizationReport>(m, "ToppraParameterizationReport")
        .def(nb::init<>())
        .def_rw("success", &tp::ToppraParameterizationReport::success, "True if velocity, acceleration and time were written to the waypoints.")
        .def_rw("worst_limit_ratio", &tp::ToppraParameterizationReport::worst_limit_ratio, "Largest use of any limit along the motion, also between grid points; 1 means a limit is exactly reached.")
        .def_rw("worst_limit", &tp::ToppraParameterizationReport::worst_limit, "The limit that is used most.")
        .def_rw("tightening_rounds", &tp::ToppraParameterizationReport::tightening_rounds, "How often the limits were tightened and the problem solved again.");

    // ========== ToppraParameterization ==========
    nb::class_<tp::ToppraParameterization, tp::TimeParameterization>(m, "ToppraParameterization",
        "Time-optimal path parameterization by reachability analysis (TOPP-RA): joint velocity, acceleration and "
        "torque limits and tool speed and acceleration limits, verified between grid points. Preserves the path.")
        .def(nb::init<std::string>(), "name"_a = "TOPPRA")
        // GIL released as for compute: it scales with trajectory length and only reads env.
        .def("computeWithReport", &tp::ToppraParameterization::computeWithReport,
             "composite_instruction"_a, "env"_a, "profiles"_a, nb::call_guard<nb::gil_scoped_release>(),
             "As compute, and reports how far the limits are used along the resulting motion.");

    bind_rigid_body_dynamics(m);  // time_parameterization_dynamics.cpp
    bind_relative_tcp_kinematics(m);  // time_parameterization_relative_tcp.cpp

    // ========== Utilities ==========
    nb::exception<ScalingsLengthError>(m, "ScalingsLengthError", PyExc_ValueError)
        .attr("__doc__") = "rescaleTimings got a scalings list that is not len(program) long.";
    m.def("rescaleTimings", [](tcl::CompositeInstruction& program, std::vector<double> scalings) {
        // Upstream checks the length only with assert(), compiled out in release builds:
        // a short list would read past its end.
        if (scalings.size() != program.size())
            throw ScalingsLengthError("rescaleTimings: scalings has " + std::to_string(scalings.size()) +
                                      " elements, program has " + std::to_string(program.size()) +
                                      " sub-composites; they must match");
        tp::rescaleTimings(program, std::move(scalings));
    }, "program"_a, "scalings"_a,
    "Rescale the timing of each sub-composite of `program` in place.\n\n"
    "Every element of `program` must be a CompositeInstruction; `scalings[i]` scales\n"
    "element i linearly (0.5 is half speed). A scaling below 1e-6 is replaced by 1.0\n"
    "with only a logged warning.\n\n"
    "Raises:\n"
    "    ScalingsLengthError: `scalings` is not `len(program)` long (a `ValueError`).");
}
