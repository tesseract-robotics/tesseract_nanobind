// The same C++ collision engines and result storage as the bindings. Stop the clock
// with all scalar fields in native buffers, before ownership passes to NumPy.
#include "timing.h"
#include "contact_test_each.h"
#include <tesseract/environment/environment.h>

namespace tc = tesseract::collision;
namespace common = tesseract::common;
namespace batch = contact_test_each;
namespace arrays = contact_arrays;
NB_MAKE_OPAQUE(tc::ContactResultVector);

namespace
{
using Links = const std::vector<common::LinkId>&;
using Poses = const batch::TransformBatchIn&;
using Request = const tc::ContactRequest&;
using Fields = arrays::RowFields;

common::VectorIsometry3d unpack(Links ids, Poses input)
{
    if (input.shape(1) != ids.size())
        throw TransformCountMismatchError("Expected one pose per moving object");
    common::VectorIsometry3d out(input.shape(0) * ids.size());
    for (std::size_t i = 0; i < out.size(); ++i)
    {
        auto& matrix = out[i].matrix();
        matrix = Eigen::Map<const RowMajor4d>(input.data() + RowMajor4d::SizeAtCompileTime * i);
        if (const auto defect = rigid_transform_defect(matrix))
            throw std::invalid_argument(*defect);
    }
    return out;
}

template <class Manager>
std::int64_t update(Manager& manager, Links ids, const TransformStackIn& input)
{
    if (input.shape(0) != ids.size())
        throw TransformCountMismatchError("Expected one pose per moving object");
    const auto start = Clock::now();
    common::VectorIsometry3d poses;
    poses.reserve(ids.size());
    for (std::size_t i = 0; i < ids.size(); ++i)
        poses.push_back(stack_isometry(input, i, "poses"));
    manager.setCollisionObjectsTransform(ids, poses);
    return elapsed_ns(start);
}

template <class Range>
nb::tuple pack(Clock::time_point start, const Range& rows)
{
    arrays::ContactBuffers buffers(rows.size());
    arrays::LinkTable table;
    std::size_t row = 0;
    for (const tc::ContactResult& contact : rows)
        buffers.copy_row(row++, contact, table);
    const auto ns = elapsed_ns(start);
    return nb::make_tuple(ns, std::move(buffers).wrap(std::move(table.links)));
}

template <class Run>
nb::tuple contacts(std::size_t count, Run run)
{
    const auto start = Clock::now();
    auto result = run();
    const auto ns = elapsed_ns(start);
    return nb::make_tuple(ns, std::move(result.buffers).wrap(std::move(result.links)),
                          arrays::own<batch::Offsets>(std::move(result.offsets), {count + 1}));
}

template <class Engine, class Manager>
Engine one_shot(const Manager& manager, std::size_t workers, std::size_t count)
{
    if (workers == 0 || count == 0)
        throw std::invalid_argument("Benchmark needs positive worker and sample counts");
    return Engine(manager, std::min(workers, count), batch::RETAINED_ROWS_PER_WORKER, Engine::Pool::SHARED);
}

nb::tuple discrete(const tc::DiscreteContactManager& manager, Links ids, Poses input, Request request,
                   std::size_t workers, bool full)
{
    return contacts(input.shape(0), [&] {
        const auto poses = unpack(ids, input);
        auto engine = one_shot<batch::Engine>(manager, workers, input.shape(0));
        return engine.run(ids, {poses.data()}, input.shape(0), request, full ? Fields::FULL : Fields::LEAN);
    });
}

nb::tuple sweeps(const tc::ContinuousContactManager& manager, Links ids, Poses starts, Poses ends,
                 Request request, std::size_t workers)
{
    if (starts.shape(0) != ends.shape(0))
        throw TransformCountMismatchError("Each start must have an end");
    return contacts(starts.shape(0), [&] {
        const auto first = unpack(ids, starts);
        const auto last = unpack(ids, ends);
        auto engine = one_shot<batch::SweepEngine>(manager, workers, starts.shape(0));
        return engine.run(ids, {first.data(), last.data()}, starts.shape(0), request, Fields::FULL);
    });
}

// A lower-level reference for Robot.contacts_each. Go straight from native FK to
// native collision buffers. Python additionally returns an ordered tuple of Contact objects.
using Rows = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
nb::tuple joint_contacts(const tesseract::environment::Environment& env,
                         const tc::DiscreteContactManager& manager,
                         const std::vector<common::JointId>& joints, const Eigen::Ref<const Rows>& q,
                         Request request, std::size_t workers)
{
    if (joints.size() != static_cast<std::size_t>(q.cols()))
        throw std::invalid_argument("Expected one column per joint");
    const auto count = static_cast<std::size_t>(q.rows());
    return contacts(count, [&] {
        const auto links = manager.getCollisionObjects();
        common::VectorIsometry3d poses;
        poses.reserve(count * links.size());
        for (Eigen::Index i = 0; i < q.rows(); ++i)
        {
            const auto state = env.getState(joints, q.row(i).transpose());
            for (const auto& link : links)
                poses.push_back(state.link_transforms.at(link));
        }
        auto engine = one_shot<batch::Engine>(manager, workers, count);
        return engine.run(links, {poses.data()}, count, request, Fields::LEAN);
    });
}
}  // namespace

void bind_contacts(nb::module_& m)
{
    m.def("update_discrete", &update<tc::DiscreteContactManager>);
    m.def("update_continuous", &update<tc::ContinuousContactManager>);
    m.def("pack_vector", [](const tc::ContactResultVector& v) { return pack(Clock::now(), v); });
    m.def("pack_map", [](const tc::ContactResultMap& map) {
        const auto start = Clock::now();
        std::vector<std::reference_wrapper<const tc::ContactResult>> rows;
        map.flattenWrapperResults(rows);
        return pack(start, rows);
    });
    m.def("discrete", &discrete);
    m.def("sweeps", &sweeps);
    m.def("retained", [](batch::Engine& engine, Links ids, Poses input, Request request, bool full) {
        return contacts(input.shape(0), [&] {
            const auto poses = unpack(ids, input);
            return engine.run(ids, {poses.data()}, input.shape(0), request, full ? Fields::FULL : Fields::LEAN);
        });
    });
    m.def("joint_contacts", &joint_contacts);
}
