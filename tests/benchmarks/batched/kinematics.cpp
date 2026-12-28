// Direct Tesseract loops. Python supplies the live group and verifies the returned arrays.
// Start after binding input conversion and stop before creating any Python output objects.
#include "timing.h"

#include <nanobind/eigen/dense.h>
#include <tesseract/environment/environment.h>
#include <tesseract/kinematics/kinematic_group.h>
#include <tesseract/kinematics/utils.h>

#include <stdexcept>
#include <vector>

namespace tk = tesseract::kinematics;
using tesseract::common::LinkId;

namespace
{
using Rows = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using PoseMatrix = Eigen::Matrix<double, 4, 4, Eigen::RowMajor>;
using ToolPoses = nb::ndarray<nb::numpy, const double, nb::shape<-1, 4, 4>, nb::c_contig, nb::device::cpu>;
constexpr Eigen::Index twist_rows = 6;  // Three linear and three angular components.

void check_columns(const tk::KinematicGroup& group, const Eigen::Ref<const Rows>& joints)
{
    if (joints.cols() != group.numJoints())
        throw std::invalid_argument("Expected one column per joint in the benchmark group");
}

nb::tuple forward(const tk::KinematicGroup& group, const Eigen::Ref<const Rows>& joints)
{
    check_columns(group, joints);
    const LinkId tip("tool0");
    const auto start = Clock::now();
    Rows poses(joints.rows() * PoseMatrix::RowsAtCompileTime, PoseMatrix::ColsAtCompileTime);
    tesseract::common::LinkIdTransformMap transforms;
    for (Eigen::Index i = 0; i < joints.rows(); ++i)
    {
        group.calcFwdKin(transforms, joints.row(i).transpose());
        poses.middleRows(i * PoseMatrix::RowsAtCompileTime, PoseMatrix::RowsAtCompileTime) =
            transforms.at(tip).matrix();
    }
    const auto ns = elapsed_ns(start);
    return nb::make_tuple(ns, std::move(poses));
}

template <class Compute>
nb::tuple jacobian(const tk::KinematicGroup& group, const Eigen::Ref<const Rows>& joints, Compute compute)
{
    check_columns(group, joints);
    return time_native([&] {
        Rows out(joints.rows() * twist_rows, joints.cols());
        for (Eigen::Index i = 0; i < joints.rows(); ++i)
            out.middleRows(i * twist_rows, twist_rows) = compute(joints.row(i).transpose());
        return out;
    });
}

template <class Seed>
nb::tuple inverse(const tk::KinematicGroup& group, const ToolPoses& poses, Seed seed)
{
    const LinkId base("base_link");
    const LinkId tip("tool0");
    const auto count = static_cast<Eigen::Index>(poses.shape(0));
    const auto start = Clock::now();
    // Pack all IK branches into contiguous rows, including an offset for an unreachable pose.
    Eigen::Vector<std::int64_t, Eigen::Dynamic> offsets(count + 1);
    offsets[0] = 0;
    std::vector<double> flat;
    // OPW enumerates up to eight branches. Avoid repeated growth in the direct control.
    constexpr std::size_t opw_branches = 8;
    flat.reserve(count * group.numJoints() * opw_branches);
    tk::IKSolutions solutions;
    for (Eigen::Index i = 0; i < count; ++i)
    {
        Eigen::Isometry3d pose;
        pose.matrix() = Eigen::Map<const PoseMatrix>(poses.data() + PoseMatrix::SizeAtCompileTime * i);
        solutions.clear();
        group.calcInvKin(solutions, tk::KinGroupIKInput(pose, base, tip), seed(i));
        for (const auto& q : solutions)
            flat.insert(flat.end(), q.data(), q.data() + q.size());
        offsets[i + 1] = offsets[i] + static_cast<std::int64_t>(solutions.size());
    }
    const auto ns = elapsed_ns(start);
    // Materialize the return value before the local vector goes out of scope.
    Rows angles = Eigen::Map<const Rows>(flat.data(), offsets[count], group.numJoints());
    return nb::make_tuple(ns, std::move(angles), std::move(offsets));
}

nb::tuple environment_fk(const tesseract::environment::Environment& env,
                         const tk::KinematicGroup& group, const Eigen::Ref<const Rows>& joints)
{
    check_columns(group, joints);
    const LinkId tip("tool0");
    const auto& ids = group.getJointIds();
    return time_native([&] {
        Rows poses(joints.rows() * PoseMatrix::RowsAtCompileTime, PoseMatrix::ColsAtCompileTime);
        for (Eigen::Index i = 0; i < joints.rows(); ++i)
            poses.middleRows(i * PoseMatrix::RowsAtCompileTime, PoseMatrix::RowsAtCompileTime) =
                env.getState(ids, joints.row(i).transpose()).link_transforms.at(tip).matrix();
        return poses;
    });
}

using Jacobians = nb::ndarray<nb::numpy, const double, nb::shape<-1, twist_rows, -1>, nb::c_contig, nb::device::cpu>;

nb::tuple volumes(const Jacobians& stack)
{
    const auto rows = static_cast<Eigen::Index>(stack.shape(0));
    const auto columns = static_cast<Eigen::Index>(stack.shape(2));
    if (columns == 0)
        throw std::invalid_argument("A Jacobian needs at least one joint column");
    return time_native([&] {
        Eigen::VectorXd values(rows);
        Eigen::MatrixXd matrix(twist_rows, columns);
        for (Eigen::Index i = 0; i < rows; ++i)
        {
            matrix = Eigen::Map<const Rows>(stack.data() + i * twist_rows * columns, twist_rows, columns);
            values[i] = tk::calcManipulabilityVolume(matrix);
        }
        return values;
    });
}
}  // namespace

void bind_kinematics(nb::module_& m)
{
    using Group = const tk::KinematicGroup&;
    using JointRows = const Eigen::Ref<const Rows>&;
    const LinkId tip("tool0");
    const LinkId base("link_2");
    m.def("forward", &forward);
    m.def("environment_fk", &environment_fk);
    m.def("volumes", &volumes);
    m.def("jacobian", [=](Group group, JointRows q) {
        return jacobian(group, q, [&](const auto& row) { return group.calcJacobian(row, tip); });
    });
    m.def("jacobian_at", [=](Group group, JointRows q, const Eigen::Vector3d& point) {
        return jacobian(group, q, [&](const auto& row) { return group.calcJacobian(row, tip, point); });
    });
    m.def("relative", [=](Group group, JointRows q) {
        return jacobian(group, q, [&](const auto& row) { return group.calcJacobian(row, base, tip); });
    });
    m.def("relative_at", [=](Group group, JointRows q, const Eigen::Vector3d& point) {
        return jacobian(group, q, [&](const auto& row) { return group.calcJacobian(row, base, tip, point); });
    });
    m.def("inverse", [](Group group, const ToolPoses& poses, const Eigen::Ref<const Eigen::VectorXd>& seed) {
        if (seed.size() != group.numJoints())
            throw std::invalid_argument("Expected one seed angle per joint");
        return inverse(group, poses, [&](Eigen::Index) -> const auto& { return seed; });
    });
    m.def("inverse_seeded", [](Group group, const ToolPoses& poses, JointRows seeds) {
        check_columns(group, seeds);
        if (seeds.rows() != static_cast<Eigen::Index>(poses.shape(0)))
            throw std::invalid_argument("Expected one seed per pose");
        return inverse(group, poses, [&](Eigen::Index i) { return seeds.row(i).transpose(); });
    });
}
