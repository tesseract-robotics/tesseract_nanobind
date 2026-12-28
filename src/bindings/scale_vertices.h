#pragma once

#include "tesseract_nb.h"

#include <tesseract/collision/common.h>

#include <cstring>

struct InvalidVertexScalingError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

using VertexArray = nb::ndarray<nb::numpy, const double, nb::shape<-1, 3>, nb::device::cpu>;
// The scalar-first spelling keeps Python xyz sequences through the shared numeric caster.
using AxisValues = nb::ndarray<const double, nb::numpy, nb::shape<3>, nb::device::cpu>;
using VertexRows = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;

// DLPack strides count elements and can be zero or negative. A NumPy view
// may start at an unaligned byte offset, so avoid dereferencing a double*.
template <typename Array>
Eigen::Vector3d read_xyz(const Array& array, int64_t offset = 0) {
    constexpr int64_t scalar_bytes = sizeof(double);
    const auto* start = static_cast<const char*>(array.data_handle()) + array.byte_offset();
    const auto step = array.stride(array.ndim() - 1);
    Eigen::Vector3d point;
    for (Eigen::Index j = 0; j < point.size(); ++j)
        std::memcpy(&point[j], start + (offset + j * step) * scalar_bytes, sizeof(double));
    return point;
}

// Both native overloads mutate their vector. Copy using the input strides and return the scaled rows.
inline VertexRows scaled_vertices(const VertexArray& vertices, const Eigen::Vector3d* center,
                                  const Eigen::Vector3d& scale) {
    const std::size_t n = vertices.shape(0);
    if (!center && n == 0)
        throw InvalidVertexScalingError("scaleVertices: cannot compute the centroid of an empty vertex array");
    if (center && !center->allFinite())
        throw InvalidVertexScalingError("scaleVertices: center must be finite");
    if (!scale.allFinite())
        throw InvalidVertexScalingError("scaleVertices: scale must be finite");

    tesseract::common::VectorVector3d points;
    points.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const auto& point = points.emplace_back(read_xyz(vertices, static_cast<int64_t>(i) * vertices.stride(0)));
        if (!point.allFinite())
            throw InvalidVertexScalingError("scaleVertices: vertices[" + std::to_string(i) + "] must be finite");
    }

    if (center)
        tesseract::collision::scaleVertices(points, *center, scale);
    else
        tesseract::collision::scaleVertices(points, scale);

    VertexRows result(static_cast<Eigen::Index>(n), 3);
    for (std::size_t i = 0; i < n; ++i) {
        if (!points[i].allFinite())
            throw InvalidVertexScalingError("scaleVertices: non-finite result at vertex " + std::to_string(i));
        result.row(static_cast<Eigen::Index>(i)) = points[i].transpose();
    }
    return result;
}
