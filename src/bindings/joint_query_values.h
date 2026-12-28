#pragma once

#include "tesseract_nb.h"

#include <cmath>
#include <unordered_map>

// An empty diagnostic means every ID was known. A default JointId or LinkId
// has an empty name and must still contribute to the diagnostic.
inline void append_unknown_name(std::string& unknown, const std::string& name)
{
    if (!unknown.empty()) unknown += ", ";
    unknown += name.empty() ? "''" : name;
}

[[noreturn]] inline void raise_joint_query_error(const char* type_name, const std::string& message)
{
    // The bindings are separate extension modules. Use common's class even in GIL-released queries.
    nb::gil_scoped_acquire gil;
    const nb::object type = nb::module_::import_("tesseract_robotics.common._common").attr(type_name);
    PyErr_SetString(type.ptr(), message.c_str());
    throw nb::python_error();
}

// Each input column assigns a joint. Output selections may repeat a joint.
inline void require_distinct_joint_columns(const std::vector<tesseract::common::JointId>& ids,
                                           const char* caller)
{
    std::unordered_map<tesseract::common::JointId, std::size_t> first;
    first.reserve(ids.size());
    for (std::size_t col = 0; col < ids.size(); ++col) {
        const auto [it, inserted] = first.emplace(ids[col], col);
        if (!inserted)
            raise_joint_query_error("DuplicateJointError",
                                    std::string(caller) + ": duplicate joint '" + ids[col].name() +
                                    "' in columns " + std::to_string(it->second) + " and " + std::to_string(col));
    }
}

[[noreturn]] inline void raise_nonfinite_joint_value(const tesseract::common::JointId& joint_id,
                                                    const char* caller, std::optional<Eigen::Index> row)
{
    std::string message = std::string(caller) + ": ";
    if (row)
        message += "row " + std::to_string(*row) + ": ";
    message += "joint '" + joint_id.name() + "' must be finite";
    raise_joint_query_error("NonFiniteJointValueError", message);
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
