/**
 * @file time_parameterization_dynamics.cpp
 * @brief tesseract_time_parameterization: RigidBodyDynamics and Payload (toppra/rigid_body_dynamics.h)
 */

#include "time_parameterization_bindings.h"

#include <nanobind/stl/tuple.h>

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <tesseract/scene_graph/graph.h>
#include <tesseract/scene_graph/scene_state.h>
#include <tesseract/time_parameterization/toppra/rigid_body_dynamics.h>

namespace tp = tesseract::time_parameterization;
namespace tc = tesseract::common;
namespace tsg = tesseract::scene_graph;

namespace {

// Name the offending argument before the model permutes the inputs into Pinocchio order.
struct JointVectorSizeError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

void check_size(const tp::RigidBodyDynamics& self, const Eigen::VectorXd& values, const char* name) {
    if (values.size() != self.numJoints())
        throw JointVectorSizeError("RigidBodyDynamics: " + std::string(name) + " has " +
                                   std::to_string(values.size()) + " elements, the group has " +
                                   std::to_string(self.numJoints()) + " joints");
}

void check_state(const tp::RigidBodyDynamics& self, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                 const Eigen::VectorXd& a) {
    check_size(self, q, "q");
    check_size(self, v, "v");
    check_size(self, a, "a");
}

}  // namespace

void bind_rigid_body_dynamics(nb::module_& m) {
    nb::exception<JointVectorSizeError>(m, "JointVectorSizeError", PyExc_ValueError)
        .attr("__doc__") = "A joint vector is not numJoints() long.";

    nb::class_<tp::Payload>(m, "Payload", "A rigid body carried by a link, in addition to the link's own inertia.")
        .def(nb::init<>())
        .def("__init__",
            [](tp::Payload* self, tc::LinkId link, double mass, const Eigen::Vector3d& center_of_mass,
               const Eigen::Matrix3d& inertia) {
                new (self) tp::Payload{std::move(link), mass, center_of_mass, inertia};
            },
            "link"_a, "mass"_a, "center_of_mass"_a = Eigen::Vector3d(Eigen::Vector3d::Zero()),
            "inertia"_a = Eigen::Matrix3d(Eigen::Matrix3d::Zero()))
        .def_rw("link", &tp::Payload::link, "The link that carries the body.")
        .def_rw("mass", &tp::Payload::mass, "The mass [kg]; a payload is ignored unless it is positive.")
        .def_rw("center_of_mass", &tp::Payload::center_of_mass, "The centre of mass in the frame of the link [m].")
        .def_rw("inertia", &tp::Payload::inertia,
                "The rotational inertia about the centre of mass, in the axes of the link frame [kg m²].");

    // The GIL stays held: evaluating writes the instance's internal buffers, so two threads must not
    // be in one instance at once.
    nb::class_<tp::RigidBodyDynamics>(m, "RigidBodyDynamics",
        "The rigid-body dynamics of a joint group, computed with Pinocchio: the model behind the torque limits of "
        "ToppraParameterization. Every link below the base link contributes its inertia; joints outside the group "
        "keep the value they have in `state`. Gravity acts along -z of the world frame. Friction is not included.")
        .def(nb::init<const tsg::SceneGraph&, const tsg::SceneState&, const std::vector<tc::JointId>&,
                      const tc::LinkId&, const std::vector<tp::Payload>&>(),
             "scene_graph"_a, "state"_a, "joint_ids"_a, "base_link"_a, "payloads"_a = std::vector<tp::Payload>{},
             "Build the model; `scene_graph` and `state` are read here and not kept. Raises RuntimeError if a joint "
             "is not below `base_link` or is neither revolute, continuous nor prismatic, or if a payload's link is "
             "not below `base_link`.")
        .def("numJoints", &tp::RigidBodyDynamics::numJoints, "The number of joints of the group.")
        .def("getJointIds", &tp::RigidBodyDynamics::getJointIds, nb::rv_policy::copy,
             "Joint order of the input vectors, output efforts and both axes of each derivative.")
        .def("inverseDynamics",
            [](const tp::RigidBodyDynamics& self, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
               const Eigen::VectorXd& a) -> Eigen::VectorXd {
                check_state(self, q, v, a);
                return self.inverseDynamics(q, v, a);
            },
            "q"_a, "v"_a, "a"_a,
            "The joint torques [Nm] or forces [N] that produce the acceleration: M(q) a + C(q, v) v + g(q). Raises "
            "JointVectorSizeError unless each vector is numJoints() long.")
        .def("inverseDynamicsDerivatives",
            [](const tp::RigidBodyDynamics& self, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
               const Eigen::VectorXd& a) {
                check_state(self, q, v, a);
                return self.inverseDynamicsDerivatives(q, v, a);
            },
            "q"_a, "v"_a, "a"_a,
            "Analytic (dtau_dq, dtau_dv, dtau_da) of inverseDynamics, each a square matrix in getJointIds() "
            "order. The last is the full symmetric joint inertia M(q). Raises JointVectorSizeError unless "
            "each vector is numJoints() long.")
        .def("gravity",
            [](const tp::RigidBodyDynamics& self, const Eigen::VectorXd& q) -> Eigen::VectorXd {
                check_size(self, q, "q");
                return self.gravity(q);
            },
            "q"_a, "The joint torques [Nm] or forces [N] that hold the group still against gravity: g(q).");
}
