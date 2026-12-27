#pragma once

// The tesseract_common module's translation units, one concern each; NB_MODULE(_common) in
// common.cpp calls them in registration order.

#include "tesseract_nb.h"

// Isometry3d, Translation3d, Quaterniond, AngleAxisd, Hyperplane3d, ParametrizedLine3d and the
// batched rigid-transform readouts (common_eigen.cpp).
void bind_eigen_geometry(nb::module_& m);
const Eigen::Matrix3d& require_rotation(const Eigen::Matrix3d& rotation, const char* caller);

// spdlog-backed tesseract logging: Logger, the sinks, log records and handlers (common_logging.cpp).
void bind_logging(nb::module_& m);

// SplineFunction, SplineInputError and interpolateCubicSpline (common_interpolators.cpp).
void bind_interpolators(nb::module_& m);
