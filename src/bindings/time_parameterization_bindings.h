#pragma once

// The time_parameterization module's translation units beside time_parameterization.cpp, whose
// NB_MODULE calls them.

#include "tesseract_nb.h"

// Payload, RigidBodyDynamics and JointVectorSizeError (time_parameterization_dynamics.cpp).
void bind_rigid_body_dynamics(nb::module_& m);

// RelativeTCPKinematics and chain errors. Uses JointVectorSizeError from the dynamics bindings.
void bind_relative_tcp_kinematics(nb::module_& m);
