/**
 * @file time_parameterization_relative_tcp.cpp
 * @brief TCP kinematics in a workpiece frame, including an independently moving positioner.
 */

#include "time_parameterization_bindings.h"

#include <exception>

#include <tesseract/environment/environment.h>
#include <tesseract/time_parameterization/kdl/relative_tcp_kinematics.h>

namespace tp = tesseract::time_parameterization;

void bind_relative_tcp_kinematics(nb::module_& m) {
    // Register the family before its specific exceptions. Nanobind tries the newest translator first.
    auto error = nb::exception<tp::RelativeTCPKinematicsError>(m, "RelativeTCPKinematicsError", PyExc_RuntimeError);
    error.attr("__doc__") = "A relative TCP chain could not be built or evaluated.";
    nb::exception<tp::DuplicateGroupJointError>(m, "DuplicateGroupJointError", error)
        .attr("__doc__") = "The joint order contains a duplicate.";
    nb::exception<tp::UnknownGroupJointError>(m, "UnknownGroupJointError", error)
        .attr("__doc__") = "A requested joint is absent from the scene graph.";
    nb::exception<tp::TCPChainParseError>(m, "TCPChainParseError", error)
        .attr("__doc__") = "The scene has no usable chain between the working frame and the TCP.";
    nb::exception<tp::KDLSolverError>(m, "KDLSolverError", error)
        .attr("__doc__") = "A KDL solver failed while evaluating the TCP chain.";

    // RigidBodyDynamics already exposes JointVectorSizeError as a ValueError. Preserve that
    // Python type for both APIs even though the native exceptions are distinct.
    nb::register_exception_translator(
        [](const std::exception_ptr& p, void* type) {
            try {
                std::rethrow_exception(p);
            } catch (const tp::JointVectorSizeError& e) {
                PyErr_SetString(static_cast<PyObject*>(type), e.what());
            }
        },
        m.attr("JointVectorSizeError").ptr());

    // KDL reuses per-instance scratch buffers. Keep the GIL throughout each evaluation.
    using Kinematics = tp::RelativeTCPKinematics;
    nb::class_<Kinematics>(m, "RelativeTCPKinematics",
        "Pose and differential kinematics of the offset TCP relative to a working frame. "
        "All joint vectors follow the order supplied to build().")
        .def_static("build", &Kinematics::build,
            "env"_a, "joint_ids"_a, "working_frame"_a, "tcp_frame"_a, "tcp_offset"_a,
            "Build the chain from working_frame to tcp_frame and append tcp_offset. "
            "Joints outside joint_ids keep their current state. Rebuild after moving a parked axis. "
            "Keep the environment unchanged during this call.")
        .def("numJoints", &Kinematics::numJoints, "Number of entries in each input joint vector.")
        .def("calcPose", &Kinematics::calcPose, "q"_a,
            "Pose of the offset TCP in the working frame at joint positions q.")
        .def("calcJacobian", &Kinematics::calcJacobian, "q"_a,
            "6 by numJoints() Jacobian at the TCP point, expressed in the working frame. "
            "J @ q_dot gives linear velocity [m/s] followed by angular velocity [rad/s]. "
            "Joints off the chain have zero columns.")
        .def("calcJacobianDotQDot", &Kinematics::calcJacobianDotQDot, "q"_a, "q_dot"_a,
            "J_dot @ q_dot at the TCP point in the working frame, linear [m/s²] then angular [rad/s²]. "
            "Add J @ q_ddot for the full acceleration.");
}
