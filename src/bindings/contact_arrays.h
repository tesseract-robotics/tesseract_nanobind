#pragma once

// ContactArrays: every ContactResult of a ContactResultMap or ContactResultVector as one set of
// numpy arrays, row r for result r (collision.cpp binds `to_arrays()` on both). Each array owns
// its buffer (a capsule), so it outlives the results, the ContactArrays and any clear().

#include "tesseract_nb.h"
#include "transform_stack.h"

#include <tesseract/collision/types.h>

#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace contact_arrays {

namespace tc = tesseract::collision;
namespace tcommon = tesseract::common;

// The int fields of ContactResult (type_id, shape_id, subshape_id) are copied without
// conversion: an int32 column is exactly as wide as the C++ field.
static_assert(sizeof(int) == sizeof(std::int32_t), "ContactResult's int fields are read as int32");
// cc_type is copied as its enum's underlying type, the narrowest dtype that holds every value.
using CCTypeInt = std::underlying_type_t<tc::ContinuousCollisionType>;
static_assert(std::is_same_v<CCTypeInt, std::uint8_t>, "cc_type column is documented as uint8");

template <class T, class Shape>
using Array = nb::ndarray<nb::numpy, T, Shape, nb::c_contig>;
using Rows = Array<double, nb::shape<-1>>;                   // (n,)
using RowsBool = Array<bool, nb::shape<-1>>;                 // (n,)
using Vectors = Array<double, nb::shape<-1, 3>>;             // (n, 3)
using PairDoubles = Array<double, nb::shape<-1, 2>>;         // (n, 2)
using PairInts = Array<std::int32_t, nb::shape<-1, 2>>;      // (n, 2)
using PairCCTypes = Array<CCTypeInt, nb::shape<-1, 2>>;      // (n, 2)
using PairPoints = Array<double, nb::shape<-1, 2, 3>>;       // (n, 2, 3)
using PairTransforms = Array<double, nb::shape<-1, 2, 4, 4>>;  // (n, 2, 4, 4)

struct ContactArrays {
    Rows distance;
    Vectors normal;
    PairPoints nearest_points;
    PairPoints nearest_points_local;
    PairTransforms transform;
    PairInts type_id;
    PairInts shape_id;
    PairInts subshape_id;
    RowsBool single_contact_point;
    PairDoubles cc_time;
    PairCCTypes cc_type;
    PairTransforms cc_transform;
    PairInts link_index;
    std::vector<tcommon::LinkId> links;
};

// An uninitialized C-order buffer of `count` elements, allocated without the GIL: copy_row
// writes every element of every buffer it sizes, so a zero fill would be written twice.
template <class T>
std::unique_ptr<T[]> new_buffer(std::size_t count) {
    return std::unique_ptr<T[]>(new T[count]);
}

// `data` as an array of `shape` that owns it from here on. Built with the GIL held: the capsule is
// a Python object.
template <class A>
A own(std::unique_ptr<typename A::Scalar[]> data, std::initializer_list<std::size_t> shape) {
    using T = typename A::Scalar;
    T* raw = data.release();
    nb::capsule owner(raw, [](void* p) noexcept { delete[] static_cast<T*>(p); });
    return A(raw, shape, owner);
}

// Gives each distinct link its index in `links`, in order of first appearance.
class LinkTable {
public:
    std::int32_t index(const tcommon::LinkId& link) {
        const auto [it, inserted] = index_of_.try_emplace(link, static_cast<std::int32_t>(links.size()));
        if (inserted) links.push_back(link);
        return it->second;
    }

    std::vector<tcommon::LinkId> links;

private:
    std::unordered_map<tcommon::LinkId, std::int32_t> index_of_;
};

// Which fields a row carries. FULL: every ContactResult field. LEAN: all but the per-pair poses and
// cast fields (transform, cc_time, cc_type, cc_transform), which then have 0 rows: 25 of a row's
// 93 scalars, for a caller that has the poses already and runs a discrete test.
enum class RowFields : std::uint8_t { FULL, LEAN };

// The buffers of n rows of every ContactArrays field (of the LEAN ones only, the rest with 0
// rows, for RowFields::LEAN). Allocated and filled without the GIL (pure C++); wrap() hands them
// to numpy with it.
struct ContactBuffers {
    explicit ContactBuffers(std::size_t rows, RowFields fields = RowFields::FULL)
        : n(rows),
          full_rows(fields == RowFields::FULL ? rows : 0),
          distance(new_buffer<double>(n)),
          normal(new_buffer<double>(3 * n)),
          nearest_points(new_buffer<double>(6 * n)),
          nearest_points_local(new_buffer<double>(6 * n)),
          transform(new_buffer<double>(32 * full_rows)),
          type_id(new_buffer<std::int32_t>(2 * n)),
          shape_id(new_buffer<std::int32_t>(2 * n)),
          subshape_id(new_buffer<std::int32_t>(2 * n)),
          single_contact_point(new_buffer<bool>(n)),
          cc_time(new_buffer<double>(2 * full_rows)),
          cc_type(new_buffer<CCTypeInt>(2 * full_rows)),
          cc_transform(new_buffer<double>(32 * full_rows)),
          link_index(new_buffer<std::int32_t>(2 * n)) {}

    // Row r from `c`; the link ids go through `table`, slot 0 first.
    void copy_row(std::size_t r, const tc::ContactResult& c, LinkTable& table) {
        const std::int32_t link0 = table.index(c.link_ids[0]);
        const std::int32_t link1 = table.index(c.link_ids[1]);
        copy_row(r, c, link0, link1);
    }

    // Row r from `c`, its two links already numbered (link_index[r] = {link0, link1}). Writes only
    // row r of each buffer, so rows may be copied from several threads at once.
    void copy_row(std::size_t r, const tc::ContactResult& c, std::int32_t link0, std::int32_t link1) {
        const bool full = full_rows == n;
        link_index[2 * r] = link0;
        link_index[2 * r + 1] = link1;
        distance[r] = c.distance;
        Eigen::Map<Eigen::Vector3d>(normal.get() + 3 * r) = c.normal;
        single_contact_point[r] = c.single_contact_point;
        for (std::size_t k = 0; k < 2; ++k) {
            const std::size_t rk = 2 * r + k;
            Eigen::Map<Eigen::Vector3d>(nearest_points.get() + 3 * rk) = c.nearest_points[k];
            Eigen::Map<Eigen::Vector3d>(nearest_points_local.get() + 3 * rk) = c.nearest_points_local[k];
            type_id[rk] = c.type_id[k];
            shape_id[rk] = c.shape_id[k];
            subshape_id[rk] = c.subshape_id[k];
            if (full) {
                Eigen::Map<RowMajor4d>(transform.get() + 16 * rk) = c.transform[k].matrix();
                Eigen::Map<RowMajor4d>(cc_transform.get() + 16 * rk) = c.cc_transform[k].matrix();
                cc_time[rk] = c.cc_time[k];
                cc_type[rk] = static_cast<CCTypeInt>(c.cc_type[k]);
            }
        }
    }

    // The arrays, owning these buffers. With the GIL held; leaves this object empty.
    ContactArrays wrap(std::vector<tcommon::LinkId> links) && {
        ContactArrays out;
        out.distance = own<Rows>(std::move(distance), {n});
        out.normal = own<Vectors>(std::move(normal), {n, 3});
        out.nearest_points = own<PairPoints>(std::move(nearest_points), {n, 2, 3});
        out.nearest_points_local = own<PairPoints>(std::move(nearest_points_local), {n, 2, 3});
        out.transform = own<PairTransforms>(std::move(transform), {full_rows, 2, 4, 4});
        out.type_id = own<PairInts>(std::move(type_id), {n, 2});
        out.shape_id = own<PairInts>(std::move(shape_id), {n, 2});
        out.subshape_id = own<PairInts>(std::move(subshape_id), {n, 2});
        out.single_contact_point = own<RowsBool>(std::move(single_contact_point), {n});
        out.cc_time = own<PairDoubles>(std::move(cc_time), {full_rows, 2});
        out.cc_type = own<PairCCTypes>(std::move(cc_type), {full_rows, 2});
        out.cc_transform = own<PairTransforms>(std::move(cc_transform), {full_rows, 2, 4, 4});
        out.link_index = own<PairInts>(std::move(link_index), {n, 2});
        out.links = std::move(links);
        return out;
    }

    std::size_t n;
    std::size_t full_rows;  // n for RowFields::FULL, 0 for LEAN: the rows of the per-pair pose and cast fields
    std::unique_ptr<double[]> distance;
    std::unique_ptr<double[]> normal;
    std::unique_ptr<double[]> nearest_points;
    std::unique_ptr<double[]> nearest_points_local;
    std::unique_ptr<double[]> transform;
    std::unique_ptr<std::int32_t[]> type_id;
    std::unique_ptr<std::int32_t[]> shape_id;
    std::unique_ptr<std::int32_t[]> subshape_id;
    std::unique_ptr<bool[]> single_contact_point;
    std::unique_ptr<double[]> cc_time;
    std::unique_ptr<CCTypeInt[]> cc_type;
    std::unique_ptr<double[]> cc_transform;
    std::unique_ptr<std::int32_t[]> link_index;
};

// One pass over `results` (any range whose elements bind to const ContactResult&), in its order.
// The GIL stays held: a row is a copy of 93 scalars, cheaper than releasing it.
template <class Range>
ContactArrays to_arrays(const Range& results, std::size_t n) {
    ContactBuffers buffers(n);
    LinkTable table;
    std::size_t r = 0;
    for (const tc::ContactResult& c : results) buffers.copy_row(r++, c, table);
    return std::move(buffers).wrap(std::move(table.links));
}

inline ContactArrays to_arrays(const tc::ContactResultVector& results) { return to_arrays(results, results.size()); }

// Row order is flattenCopyResults()'s: upstream's flattenWrapperResults walks the map's buckets and
// each pair's vector in the same order, without copying the results.
inline ContactArrays to_arrays(const tc::ContactResultMap& results) {
    std::vector<std::reference_wrapper<const tc::ContactResult>> rows;
    results.flattenWrapperResults(rows);
    return to_arrays(rows, rows.size());
}

constexpr const char* TO_ARRAYS_DOC =
    "Every result as one ContactArrays: row r of each array is result r.\n\n"
    "Rows follow this container's order: ContactResultMap.flattenCopyResults() order for a map,\n"
    "element order for a vector. Each array is a new C-contiguous copy that owns its buffer: it\n"
    "stays valid after clear(), and writing to it does not change the results. For n results it\n"
    "costs one pass in C++ instead of one Python object per field read.";

inline void bind(nb::module_& m) {
    // A property getter defaults to reference_internal, which an ndarray that already has an owner
    // (its capsule) refuses; `automatic` returns a numpy view of that owned buffer, no copy.
    constexpr auto VIEW_POLICY = nb::rv_policy::automatic;
    nb::class_<ContactArrays>(
        m, "ContactArrays",
        "Every ContactResult of a ContactResultMap or ContactResultVector as arrays, from `to_arrays()`.\n\n"
        "n rows, row r for result r in the container's order. Each array owns its buffer (each read\n"
        "returns a view of that buffer), independent of the results it was read from. A field\n"
        "of the same name on ContactResult reads `results[r].<field>` as `arrays.<field>[r]`;\n"
        "`link_ids` becomes `links` plus `link_index`.\n\n"
        "Slots: column k (axis 1) of every two-slot field describes `link_ids[k]`, the same body\n"
        "for every field of a row. Which body is slot 0 is chosen by the contact manager, not by\n"
        "the binding (see ContactResult.link_ids); resolve a body by `links[link_index[r, k]]`,\n"
        "never by k. `normal[r]` points from slot 0 towards slot 1.")
        .def_prop_ro("distance", [](const ContactArrays& a) { return a.distance; }, VIEW_POLICY,
                     "(n,) float64, m: signed distance between the two nearest points; negative when the "
                     "bodies penetrate.")
        .def_prop_ro("normal", [](const ContactArrays& a) { return a.normal; }, VIEW_POLICY,
                     "(n, 3) float64, world frame, unit vector: points from link slot 0 towards slot 1, the "
                     "direction to move slot 1 to separate the pair.")
        .def_prop_ro("nearest_points", [](const ContactArrays& a) { return a.nearest_points; }, VIEW_POLICY,
                     "(n, 2, 3) float64, world frame, m: [r, k] is the point of link slot k nearest the other.")
        .def_prop_ro("nearest_points_local", [](const ContactArrays& a) { return a.nearest_points_local; }, VIEW_POLICY,
                     "(n, 2, 3) float64, m: nearest_points[r, k] in the frame of link slot k "
                     "(transform[r, k] is that frame's world pose).")
        .def_prop_ro("transform", [](const ContactArrays& a) { return a.transform; }, VIEW_POLICY,
                     "(n, 2, 4, 4) float64, homogeneous, translation in m: [r, k] is the world pose of link "
                     "slot k (for a cast, its start pose).")
        .def_prop_ro("type_id", [](const ContactArrays& a) { return a.type_id; }, VIEW_POLICY,
                     "(n, 2) int32: [r, k] is the type id (the mask id given to addCollisionObject) of link slot k.")
        .def_prop_ro("shape_id", [](const ContactArrays& a) { return a.shape_id; }, VIEW_POLICY,
                     "(n, 2) int32: [r, k] is the index of the shape of link slot k in contact.")
        .def_prop_ro("subshape_id", [](const ContactArrays& a) { return a.subshape_id; }, VIEW_POLICY,
                     "(n, 2) int32: [r, k] is the sub-shape (mesh triangle, octree box) of link slot k; -1 for none.")
        .def_prop_ro("single_contact_point", [](const ContactArrays& a) { return a.single_contact_point; }, VIEW_POLICY,
                     "(n,) bool: True when the checker gave one contact point, so nearest_points[r, 0] == "
                     "nearest_points[r, 1].")
        .def_prop_ro("cc_time", [](const ContactArrays& a) { return a.cc_time; }, VIEW_POLICY,
                     "(n, 2) float64, dimensionless: [r, k] is where in its cast link slot k is in contact, "
                     "0 at its start pose, 1 at its end pose; -1 when slot k was not cast.")
        .def_prop_ro("cc_type", [](const ContactArrays& a) { return a.cc_type; }, VIEW_POLICY,
                     "(n, 2) uint8: [r, k] is the ContinuousCollisionType value of link slot k "
                     "(0 CCType_None, 1 CCType_Time0, 2 CCType_Time1, 3 CCType_Between); "
                     "ContinuousCollisionType(int(v)) gives the enum.")
        .def_prop_ro("cc_transform", [](const ContactArrays& a) { return a.cc_transform; }, VIEW_POLICY,
                     "(n, 2, 4, 4) float64, homogeneous, translation in m: [r, k] is the world end pose of "
                     "the cast of link slot k (identity when slot k was not cast).")
        .def_prop_ro("link_index", [](const ContactArrays& a) { return a.link_index; }, VIEW_POLICY,
                     "(n, 2) int32: links[link_index[r, k]] is link_ids[k] of result r.")
        .def_prop_ro("links",
                     [](const ContactArrays& a) {
                         nb::list items;
                         for (const auto& link : a.links) items.append(nb::cast(link));
                         return nb::typed<nb::tuple, tcommon::LinkId, nb::ellipsis>(nb::tuple(items));
                     },
                     "The distinct links of the results, in order of first appearance (row by row, slot 0 "
                     "before slot 1). A new tuple per read.")
        .def("__repr__", [](const ContactArrays& a) {
            return "ContactArrays(n=" + std::to_string(a.distance.shape(0)) +
                   ", links=" + std::to_string(a.links.size()) + ")";
        });
}

}  // namespace contact_arrays
