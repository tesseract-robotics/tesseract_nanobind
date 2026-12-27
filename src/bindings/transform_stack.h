#pragma once

// (M, 4, 4) stacks of rigid transforms and the rule a matrix must meet to be one. Shared by the
// tesseract_common readouts (common_eigen.cpp: Isometry3d(matrix), compose_each, ...) and the
// contact managers' setCollisionObjectsTransform(ids, transforms) (collision.cpp) and
// KinematicGroup.calcInvKin_each (kinematics.cpp), so all refuse exactly the same matrices with
// exactly the same message.

#include "tesseract_nb.h"

#include <cmath>
#include <initializer_list>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

// A contact manager's setCollisionObjectsTransform(ids, transforms) or contactTest_each(ids,
// transforms) got a different number of ids than transforms (per configuration). Registered as
// tesseract_robotics.collision.TransformCountMismatchError.
struct TransformCountMismatchError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// [dimensionless] Eigen's float64 dummy_precision (1e-12): exported as EIGEN_DEFAULT_PREC, and the
// inclusive bound on the orthonormality residual of a proper rotation.
constexpr double EIGEN_DEFAULT_PREC = Eigen::NumTraits<double>::dummy_precision();

// (M, 4, 4) homogeneous matrices as numpy holds a stack of them: C order, row-major 4 x 4 per
// transform. An input that is strided, Fortran-ordered or not float64 is converted by nanobind
// first; an output owns a new buffer.
using TransformStackIn = nb::ndarray<nb::numpy, const double, nb::shape<-1, 4, 4>, nb::c_contig>;
using TransformStackOut = nb::ndarray<nb::numpy, double, nb::shape<-1, 4, 4>, nb::c_contig>;
using RowMajor4d = Eigen::Matrix<double, 4, 4, Eigen::RowMajor>;

// max|RᵀR − I| of a 3x3, dimensionless: how far it is from orthonormal. A consumer bounds it to
// accept a matrix as a rotation; computed here so that check is Eigen's, as the rotation is.
// A NaN entry gives NaN: Eigen's default maxCoeff may skip a NaN coefficient, which read a NaN
// matrix as rigid. The trace carries it: diagonal j is |column j|² − 1, NaN iff column j has a NaN
// (an inf column makes it inf, never NaN). maxCoeff<PropagateNaN> instead costs ~1.7x at 200k.
static double orthonormality_residual(const Eigen::Matrix3d& r) {
    const Eigen::Matrix3d deviation = (r.transpose() * r - Eigen::Matrix3d::Identity()).cwiseAbs();
    const double trace = deviation.trace();
    return std::isnan(trace) ? trace : deviation.maxCoeff();
}

// The residual rejects non-finite entries and puts |det(R)| near one. Only the sign
// distinguishes a proper rotation from a reflection. No second tolerance is needed.
static std::optional<std::string> rotation_defect(const Eigen::Matrix3d& r) {
    const double dev = orthonormality_residual(r);
    if (dev <= EIGEN_DEFAULT_PREC) {
        if (r.determinant() > 0.0)
            return std::nullopt;
        return "the rotation is a reflection (negative determinant)";
    }
    if (!r.allFinite())
        return "the rotation is not orthonormal (an entry is not finite)";
    std::ostringstream ss;
    ss << "the rotation is not orthonormal (max |Rᵀ·R − I| = " << dev << ", bound " << EIGEN_DEFAULT_PREC << ")";
    return ss.str();
}

// Raise tesseract_robotics.common.NotRotationError from any binding module. The C++ type
// lives in the common module, and a C++ exception thrown elsewhere would not match that module's
// translator: every module links nanobind statically, and libc++ on macOS compares typeinfo by
// pointer (see register_python_error_translator). So the Python class is raised directly, with the
// GIL held.
[[noreturn]] inline void raise_not_rotation(const std::string& message) {
    const nb::object type = nb::module_::import_("tesseract_robotics.common._common").attr("NotRotationError");
    PyErr_SetString(type.ptr(), message.c_str());
    throw nb::python_error();
}

// A new C-contiguous float64 array over `data`, which it owns from here on. Built with the GIL
// held: the capsule is a Python object.
template <class Shape>
nb::ndarray<nb::numpy, double, Shape, nb::c_contig> owned_array(std::unique_ptr<double[]> data,
                                                                std::initializer_list<std::size_t> shape) {
    double* raw = data.release();
    nb::capsule owner(raw, [](void* p) noexcept { delete[] static_cast<double*>(p); });
    return nb::ndarray<nb::numpy, double, Shape, nb::c_contig>(raw, shape, owner);
}

// Why `mat` is not a rigid transform, or nothing if it is one: the bottom row is exactly
// [0, 0, 0, 1], every entry is finite and the rotation block passes rotation_defect. The rule
// Isometry3d(matrix) enforces; a caller prefixes its own name and raises NotRotationError.
static std::optional<std::string> rigid_transform_defect(const Eigen::Matrix4d& mat) {
    if (mat.row(3) != Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0)) {
        std::ostringstream ss;
        ss << "the bottom row is [" << mat.row(3) << "], expected [0 0 0 1]";
        return ss.str();
    }
    if (!mat.topRightCorner<3, 1>().allFinite())
        return "the translation is not finite";
    return rotation_defect(mat.topLeftCorner<3, 3>());
}

// With the GIL held, validate the exact copy the caller will use. Format the index
// only on failure. Diagnostics read the block directly so they can inspect bad poses.
static Eigen::Isometry3d stack_isometry(const TransformStackIn& stack, std::size_t i, const char* field) {
    Eigen::Isometry3d iso;
    iso.matrix() = Eigen::Map<const RowMajor4d>(stack.data() + 16 * i);
    if (const auto defect = rigid_transform_defect(iso.matrix()))
        raise_not_rotation(std::string(field) + "[" + std::to_string(i) + "]: " + *defect);
    return iso;
}
