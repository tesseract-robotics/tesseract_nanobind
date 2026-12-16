/**
 * @file common_interpolators.cpp
 * @brief tesseract_common: SplineFunction and interpolateCubicSpline (interpolators.h)
 */

#include "common_bindings.h"

#include <string>

#include <tesseract/common/eigen_types.h>
#include <tesseract/common/interpolators.h>

namespace tc = tesseract::common;

// Upstream takes `Eigen::Ref<Eigen::VectorXd>` (not const) and reads it only, so each binding
// takes an owned copy: lists, integer arrays and read-only arrays convert, and the caller's
// array is never written.
void bind_interpolators(nb::module_& m) {
    nb::exception<tc::SplineInputError>(m, "SplineInputError", PyExc_ValueError)
        .attr("__doc__") = "The inputs cannot define a spline: sizes differ, fewer than two points, a NaN or "
                           "infinite value, x not strictly increasing, a derivative index out of range, degree 0, "
                           "a negative derivative order or a negative result_length.";

    nb::class_<tc::SplineFunction>(m, "SplineFunction",
        "One-dimensional B-spline through (x, y), fit with Eigen's SplineFitting over x scaled to [0, 1]. "
        "Values and derivatives are in the units of x and y.")
        .def("__init__",
            [](tc::SplineFunction* self, Eigen::VectorXd x_vec, Eigen::VectorXd y_vec, unsigned degree) {
                new (self) tc::SplineFunction(x_vec, y_vec, degree);
            },
            "x_vec"_a, "y_vec"_a, "degree"_a = 3U,
            "Interpolate y_vec over x_vec (strictly increasing, at least two points) with a B-spline of "
            "`degree` (at least 1), lowered to len(x_vec) - 1 for short inputs.")
        .def("__init__",
            [](tc::SplineFunction* self, Eigen::VectorXd x_vec, Eigen::VectorXd y_vec, Eigen::VectorXd derivatives,
               Eigen::VectorXi indices) { new (self) tc::SplineFunction(x_vec, y_vec, derivatives, indices); },
            "x_vec"_a, "y_vec"_a, "derivatives"_a, "indices"_a,
            "Interpolate with a cubic B-spline (lower for fewer than four points) whose slope dy/dx at "
            "x_vec[indices[i]] is derivatives[i], in the units of x_vec and y_vec.")
        .def("__call__", [](const tc::SplineFunction& self, double x) { return self(x); }, "x"_a,
             "The spline's value at x.")
        .def("__call__",
            [](const tc::SplineFunction& self, Eigen::VectorXd x_vec) -> Eigen::VectorXd { return self(x_vec); },
            "x_vec"_a, "The spline's value at each x, as a new array.")
        .def("derivative",
            [](const tc::SplineFunction& self, double x, int order) { return self.derivative(x, order); },
            "x"_a, "order"_a,
            "d^order y / dx^order at x; order 0 is the value, orders above degree() are 0.")
        .def("derivative",
            [](const tc::SplineFunction& self, Eigen::VectorXd x_vec, int order) -> Eigen::VectorXd {
                return self.derivative(x_vec, order);
            },
            "x_vec"_a, "order"_a, "d^order y / dx^order at each x, as a new array.")
        .def("degree", &tc::SplineFunction::degree,
             "Degree of the fitted B-spline: lower than requested for short inputs.");

    m.def("interpolateCubicSpline",
        [](tc::TrajArray input_traj, int result_length) -> tc::TrajArray {
            // Upstream sizes the result with it unchecked; Eigen asserts on a negative size only in
            // debug builds.
            if (result_length < 0)
                throw tc::SplineInputError("interpolateCubicSpline: result_length must not be negative, got " +
                                           std::to_string(result_length));
            return tc::interpolateCubicSpline(input_traj, result_length);
        },
        "input_traj"_a, "result_length"_a,
        "Fit each column of input_traj (rows = waypoints, at least two) with a cubic spline over "
        "t = 0, 1, ..., rows - 1 and sample it at result_length evenly spaced t. The output holds the "
        "input rows only when result_length = n * (rows - 1) + 1.");
}
