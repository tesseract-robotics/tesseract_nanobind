#pragma once

#include "tesseract_nb.h"

#include <cmath>

[[noreturn]] inline void raise_nonfinite_joint_value(const tesseract::common::JointId& joint_id,
                                                    const char* caller, std::optional<Eigen::Index> row)
{
    std::string message = std::string(caller) + ": ";
    if (row)
        message += "row " + std::to_string(*row) + ": ";
    message += "joint '" + joint_id.name() + "' must be finite";

    // Match raise_not_rotation: the bindings are separate extension modules, so raise the one
    // Python class from common directly. Some callers release the GIL around the query.
    nb::gil_scoped_acquire gil;
    const nb::object type = nb::module_::import_("tesseract_robotics.common._common").attr("NonFiniteJointValueError");
    PyErr_SetString(type.ptr(), message.c_str());
    throw nb::python_error();
}

// The caller has already checked that the joint IDs and vector (or batch columns) agree.
template <typename Derived>
void require_finite_joint_values(const Eigen::MatrixBase<Derived>& values,
                                 const std::vector<tesseract::common::JointId>& joint_ids,
                                 const char* caller, std::optional<Eigen::Index> row = std::nullopt)
{
    for (Eigen::Index i = 0; i < values.size(); ++i)
        if (!std::isfinite(values[i]))
            raise_nonfinite_joint_value(joint_ids.at(static_cast<std::size_t>(i)), caller, row);
}

template <typename Derived>
void require_finite_joint_rows(const Eigen::MatrixBase<Derived>& values,
                               const std::vector<tesseract::common::JointId>& joint_ids,
                               const char* caller)
{
    for (Eigen::Index row = 0; row < values.rows(); ++row)
        require_finite_joint_values(values.row(row), joint_ids, caller, row);
}

template <typename JointValueMap>
void require_finite_joint_map(const JointValueMap& values, const char* caller)
{
    for (const auto& [joint_id, value] : values)
        if (!std::isfinite(value))
            raise_nonfinite_joint_value(joint_id, caller, std::nullopt);
}

template <typename JointTransformMap>
void require_finite_joint_transforms(const JointTransformMap& transforms, const char* caller)
{
    for (const auto& [joint_id, transform] : transforms)
        if (!transform.matrix().allFinite())
            raise_nonfinite_joint_value(joint_id, caller, std::nullopt);
}
