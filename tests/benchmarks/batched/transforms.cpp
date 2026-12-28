// Matching Eigen operations on contiguous row-major XYZ and 4x4 arrays.
// The three pose-consuming kernels use the binding's own rigidity check on every pose.
#include "timing.h"
#include "transform_stack.h"

namespace
{
using XYZ = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;
using Vectors = const Eigen::Ref<const XYZ>&;
using Poses = const TransformStackIn&;
using Pose = const Eigen::Isometry3d&;
constexpr Eigen::Index side = RowMajor4d::RowsAtCompileTime;

nb::tuple apply(Pose transform, Vectors xyz)
{
    return time_native([&] {
        XYZ out(xyz.rows(), xyz.cols());
        for (Eigen::Index i = 0; i < xyz.rows(); ++i)
            out.row(i) = (transform * Eigen::Vector3d(xyz.row(i).transpose())).transpose();
        return out;
    });
}

template <class Product>
nb::tuple compose(Poses poses, Product product)
{
    return time_native([&] {
        Eigen::Matrix<double, Eigen::Dynamic, side, Eigen::RowMajor> out(poses.shape(0) * side, side);
        for (std::size_t i = 0; i < poses.shape(0); ++i)
            out.middleRows<side>(i * side) = product(stack_isometry(poses, i, "poses")).matrix();
        return out;
    });
}

template <class Read>
nb::tuple rotation_readout(Poses poses, Read read)
{
    return time_native([&] {
        Eigen::VectorXd out(poses.shape(0));
        for (std::size_t i = 0; i < poses.shape(0); ++i)
        {
            const Eigen::Map<const RowMajor4d> pose(poses.data() + RowMajor4d::SizeAtCompileTime * i);
            out[i] = read(Eigen::Matrix3d(pose.topLeftCorner<3, 3>()));
        }
        return out;
    });
}
}  // namespace

void bind_transforms(nb::module_& m)
{
    m.def("points", &apply);
    m.def("directions", [](Pose transform, Vectors xyz) {
        Eigen::Isometry3d rotation = transform;
        rotation.translation().setZero();
        return apply(rotation, xyz);
    });
    m.def("compose", [](Pose fixed, Poses poses) {
        return compose(poses, [&](Pose t) { return fixed * t; });
    });
    m.def("precompose", [](Pose fixed, Poses poses) {
        return compose(poses, [&](Pose t) { return t * fixed; });
    });
    m.def("directions_each", [](Poses poses, Vectors xyz) {
        if (poses.shape(0) != static_cast<std::size_t>(xyz.rows()))
            throw std::invalid_argument("Expected one direction per pose");
        return time_native([&] {
            XYZ out(xyz.rows(), xyz.cols());
            for (Eigen::Index i = 0; i < xyz.rows(); ++i)
            {
                auto rotation = stack_isometry(poses, i, "poses");
                rotation.translation().setZero();
                out.row(i) = (rotation * Eigen::Vector3d(xyz.row(i).transpose())).transpose();
            }
            return out;
        });
    });
    m.def("residual", [](Poses poses) { return rotation_readout(poses, orthonormality_residual); });
    m.def("determinant", [](Poses poses) {
        return rotation_readout(poses, [](const Eigen::Matrix3d& r) { return r.determinant(); });
    });
    m.def("norm", [](Vectors xyz) {
        return time_native([&]() -> Eigen::VectorXd { return xyz.rowwise().norm(); });
    });
}
