// Sample a sphere on the same grid. Include materialization for the lazy constructor
// and the discrete binding's copy into a field that no longer retains the callback.
#include "timing.h"

#include <nanobind/eigen/dense.h>
#include <tesseract/geometry/impl/signed_distance_field_utils.h>

namespace tg = tesseract::geometry;

namespace
{
tg::BatchedSignedDistanceFunction sphere(double radius_m)
{
    return [radius_m](const std::vector<Eigen::Vector3d>& points) {
        std::vector<double> values;
        values.reserve(points.size());
        for (const auto& p : points)
            values.push_back(p.norm() - radius_m);
        return values;
    };
}

Eigen::VectorXd distances(const tg::SignedDistanceField& field)
{
    const auto& d = field.getDistances();
    return Eigen::Map<const Eigen::VectorXd>(d.data(), d.size());
}
}  // namespace

void bind_distance_fields(nb::module_& m)
{
    using Point = const Eigen::Vector3d&;
    using Grid = const Eigen::Vector3i&;
    m.def("sample_discrete", [](double radius_m, Point low, Point high, Grid grid) {
        return time_native([&] {
            auto field = tg::createDiscreteSignedDistanceField(sphere(radius_m), low, high, grid);
            const tg::SignedDistanceField stored(Eigen::AlignedBox3d(low, high), grid,
                                                 field->getDistances(), Eigen::Vector3d::Ones());
            return distances(stored);
        });
    });
    m.def("sample_lazy", [](double radius_m, Point low, Point high, Grid grid) {
        return time_native([&] {
            const auto field = tg::createSignedDistanceField(sphere(radius_m), low, high, grid);
            return distances(*field);
        });
    });
}
