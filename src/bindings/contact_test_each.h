#pragma once

// The machinery of DiscreteContactManager.contactTest_each: M configurations of K objects' poses
// checked in one call (docs/user-guide/batched.md, "Contact queries"). Everything here is pure
// C++ and runs without the GIL: the clones, the transform updates, the queries, the canonical
// form and the copy into the result buffers. The binding itself (collision.cpp,
// contact_test_each_binding) checks the arguments and releases the GIL around Batch, so that
// scripts/audit_gil.py, which reads the binding TU, sees the release.

#include "contact_arrays.h"
#include "tesseract_nb.h"
#include "transform_stack.h"

#include <nanobind/stl/pair.h>

#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/types.h>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <numeric>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace contact_test_each {

namespace tc = tesseract::collision;
namespace tcommon = tesseract::common;

// (M, K, 4, 4): K homogeneous transforms per configuration, C order.
using TransformBatchIn = nb::ndarray<nb::numpy, const double, nb::shape<-1, -1, 4, 4>, nb::c_contig>;
using Offsets = nb::ndarray<nb::numpy, std::int64_t, nb::shape<-1>, nb::c_contig>;

// contactTest_each got threads < 1.
struct ThreadCountError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

// Puts link slot 1 in slot 0 and back: every two-slot field swaps, and the normal, which points
// from slot 0 towards slot 1, is negated (exact). The same contact, described from the other body.
inline void swap_slots(tc::ContactResult& c) {
    std::swap(c.link_ids[0], c.link_ids[1]);
    std::swap(c.type_id[0], c.type_id[1]);
    std::swap(c.shape_id[0], c.shape_id[1]);
    std::swap(c.subshape_id[0], c.subshape_id[1]);
    std::swap(c.nearest_points[0], c.nearest_points[1]);
    std::swap(c.nearest_points_local[0], c.nearest_points_local[1]);
    std::swap(c.transform[0], c.transform[1]);
    std::swap(c.cc_time[0], c.cc_time[1]);
    std::swap(c.cc_type[0], c.cc_type[1]);
    std::swap(c.cc_transform[0], c.cc_transform[1]);
    c.normal = -c.normal;
}

// The sort key of a canonical row: the slot 0 and slot 1 names, shape_id and subshape_id of slot
// 0 and slot 1, then distance. With distance last, several rows of one pair and shapes (several
// contacts, ALL) are ordered by distance, not by the order the manager reported them in.
inline auto sort_key(const tc::ContactResult& c) {
    return std::tie(c.link_ids[0].name(), c.link_ids[1].name(), c.shape_id[0], c.shape_id[1], c.subshape_id[0],
                    c.subshape_id[1], c.distance);
}

// The rows of one configuration in canonical form, returned as the order to read them in: row
// order[i] is canonical row i. Slots, in place: slot 0 is the link whose name sorts first. Rows:
// by sort_key; rows equal in all of it keep the manager's order (stable sort). Without this, all
// three would depend on the clone that ran the configuration: a ContactResultMap is an
// unordered_map whose bucket order follows the clone's insertion order, a backend may choose
// slot 0 by its tree's traversal order (Coal does, for two moving objects), and a body of several
// shapes is several broad-phase objects, met in that order too (FCL). The indices are sorted, not
// the rows: a row is 93 scalars and two strings, read once, in this order, into the result
// buffers by Batch::collect (and MSVC's stable_sort refuses ContactResult, C2338).
inline std::vector<std::size_t> canonicalize(tc::ContactResultVector& rows) {
    for (tc::ContactResult& c : rows)
        if (c.link_ids[1].name() < c.link_ids[0].name()) swap_slots(c);
    std::vector<std::size_t> order(rows.size());
    std::iota(order.begin(), order.end(), std::size_t{ 0 });
    std::stable_sort(order.begin(), order.end(),
                     [&rows](std::size_t x, std::size_t y) { return sort_key(rows[x]) < sort_key(rows[y]); });
    return order;
}

// One worker: clones `source`, then takes configurations one at a time from `next` until none is
// left or another worker failed. Pure C++ (a Python validator takes the GIL itself, per call).
// clone() is const and reads `source` only (Coal's shared geometry cache takes its own mutex), so
// the workers clone concurrently.
class Batch {
public:
    Batch(const tc::DiscreteContactManager& source, const std::vector<tcommon::LinkId>& ids,
          const TransformBatchIn& transforms, const tc::ContactRequest& request, contact_arrays::RowFields fields)
        : source_(source),
          ids_(ids),
          transforms_(transforms.data()),
          configurations_(transforms.shape(0)),
          request_(request),
          fields_(fields),
          rows_(configurations_),
          order_(configurations_) {}

    // Runs every configuration on `threads` workers (the calling thread is one of them).
    void run(std::size_t threads) {
        const std::size_t workers = std::min(threads, configurations_);
        std::vector<std::thread> pool;
        pool.reserve(workers > 0 ? workers - 1 : 0);
        try {
            for (std::size_t w = 1; w < workers; ++w) pool.emplace_back([this] { work(); });
        } catch (...) {
            // a thread could not start: stop the started ones before the vector destroys them
            failed_ = true;
            for (std::thread& t : pool) t.join();
            throw;
        }
        if (workers > 0) work();
        for (std::thread& t : pool) t.join();
        // A worker's exception (a Python validator's error) is rethrown here, with every worker
        // joined; its object stays alive in error_ until the GIL is held again.
        if (error_) std::rethrow_exception(error_);
    }

    // Every row, configuration by configuration and in canonical order, into new buffers;
    // offsets[m] is configuration m's first row. The links are numbered in order of first
    // appearance over the whole batch.
    std::pair<contact_arrays::ContactBuffers, std::unique_ptr<std::int64_t[]>> collect() {
        auto offsets = std::make_unique<std::int64_t[]>(configurations_ + 1);
        std::size_t total = 0;
        for (std::size_t m = 0; m < configurations_; ++m) {
            offsets[m] = static_cast<std::int64_t>(total);
            total += rows_[m].size();
        }
        offsets[configurations_] = static_cast<std::int64_t>(total);
        contact_arrays::ContactBuffers buffers(total, fields_);
        std::size_t r = 0;
        for (std::size_t m = 0; m < configurations_; ++m)
            for (const std::size_t i : order_[m]) buffers.copy_row(r++, rows_[m][i], links_);
        rows_.clear();
        order_.clear();
        return {std::move(buffers), std::move(offsets)};
    }

    std::vector<tcommon::LinkId>& links() { return links_.links; }

private:
    void work() {
        try {
            const std::unique_ptr<tc::DiscreteContactManager> manager = source_.clone();
            const std::size_t k_count = ids_.size();
            tcommon::VectorIsometry3d poses(k_count);
            tc::ContactResultMap results;
            for (std::size_t m = next_++; m < configurations_ && !failed_; m = next_++) {
                const double* configuration = transforms_ + 16 * k_count * m;
                for (std::size_t k = 0; k < k_count; ++k)
                    poses[k].matrix() = Eigen::Map<const RowMajor4d>(configuration + 16 * k);
                manager->setCollisionObjectsTransform(ids_, poses);
                manager->contactTest(results, request_);
                results.flattenMoveResults(rows_[m]);
                results.release();  // as a fresh map: no keys kept from this configuration
                order_[m] = canonicalize(rows_[m]);
            }
        } catch (...) {
            const std::scoped_lock lock(error_mutex_);
            if (!error_) error_ = std::current_exception();
            failed_ = true;
        }
    }

    const tc::DiscreteContactManager& source_;
    const std::vector<tcommon::LinkId>& ids_;
    const double* transforms_;
    std::size_t configurations_;
    const tc::ContactRequest& request_;
    contact_arrays::RowFields fields_;
    std::vector<tc::ContactResultVector> rows_;  // rows_[m]: configuration m, written by one worker
    std::vector<std::vector<std::size_t>> order_;  // order_[m]: rows_[m]'s canonical order, the same worker
    std::atomic<std::size_t> next_{ 0 };
    std::atomic<bool> failed_{ false };
    std::mutex error_mutex_;
    std::exception_ptr error_;
    contact_arrays::LinkTable links_;
};

constexpr const char* CONTACT_TEST_EACH_DOC =
    "Contact test at each of M configurations: every configuration's contacts as one ContactArrays.\n\n"
    "Configuration m sets the K objects `ids` to `transforms[m]` and runs contactTest(request);\n"
    "every other object keeps its pose in this manager. The result equals, configuration by\n"
    "configuration, setCollisionObjectsTransform(ids, transforms[m]), contactTest into a fresh\n"
    "ContactResultMap and to_arrays(), in canonical form: in each row, slot 0 is the link whose\n"
    "name sorts first (the slots swapped and the normal negated where the manager chose the\n"
    "other); a configuration's rows are sorted by the two link names, shape_id and subshape_id\n"
    "of both slots, then distance. Rows, slots and ids do not depend on `threads`; the floats only\n"
    "to round-off (on FCL and Coal they can differ in the last bits). FIRST reports one pair in\n"
    "contact, which one depending on the order the broad phase meets them.\n\n"
    "The batch runs on clones of this manager, one per worker thread, which is left unchanged.\n"
    "Workers take configurations one at a time (dynamic scheduling). The GIL is released from the\n"
    "first clone to the last row copied; a Python validator takes it for each pair it judges.\n\n"
    "Args:\n"
    "    ids: K object ids (LinkId or str); an id this manager does not hold is skipped.\n"
    "    transforms: (M, K, 4, 4) float64 world poses, translation in m; [m, k] is ids[k]'s pose\n"
    "        in configuration m.\n"
    "    request: The ContactRequest of every query.\n"
    "    threads: Worker threads, at least 1; more than M runs M.\n"
    "    full: Every field of a row. False (default): a lean row, without transform, cc_time,\n"
    "        cc_type and cc_transform, which have 0 rows: the poses are transforms[m] for ids\n"
    "        and this manager's for the rest, and a discrete test has no cast.\n\n"
    "Returns:\n"
    "    (arrays, offsets): configuration m's contacts are rows offsets[m]:offsets[m + 1] of\n"
    "    every field of arrays; offsets is (M + 1,) int64, offsets[0] == 0.\n\n"
    "Raises:\n"
    "    TransformCountMismatchError: len(ids) is not transforms.shape[1].\n"
    "    NotRotationError: transforms[m, k] is not a rigid transform (named in the message).\n"
    "    ThreadCountError: threads < 1.";

}  // namespace contact_test_each
