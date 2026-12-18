#pragma once

// The machinery of DiscreteContactManager.contactTest_each and ContactTestEach: M configurations
// of K objects' poses checked in one call (docs/user-guide/batched.md, "Contact queries").
// Everything here is pure C++ and runs without the GIL: the clones, the transform updates, the
// queries, the canonical form and the copy into the result buffers. The binding (collision.cpp)
// checks the arguments and releases the GIL around Engine::run, so that scripts/audit_gil.py,
// which reads the binding TU, sees the release.
//
// One engine serves both entry points. ContactTestEach keeps one Engine between calls (its worker
// pool, its clones and their scratch); contactTest_each builds one for the call and drops it. The
// pool is started at the first call of INLINE_BELOW_CONFIGURATIONS or more on two or more threads:
// a smaller call, or a one-thread engine, starts no thread.

#include "contact_arrays.h"
#include "tesseract_nb.h"
#include "transform_stack.h"

#include <nanobind/stl/pair.h>

#include <taskflow/algorithm/for_each.hpp>
#include <taskflow/taskflow.hpp>

#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/types.h>
#include <tesseract/common/collision_margin_data.h>
#include <tesseract/geometry/geometry.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iterator>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

#if defined(__linux__)
#include <sched.h>
#endif

namespace contact_test_each {

namespace tc = tesseract::collision;
namespace tcommon = tesseract::common;
namespace tgeom = tesseract::geometry;

// (M, K, 4, 4): K homogeneous transforms per configuration, C order.
using TransformBatchIn = nb::ndarray<nb::numpy, const double, nb::shape<-1, -1, 4, 4>, nb::c_contig>;
using Offsets = nb::ndarray<nb::numpy, std::int64_t, nb::shape<-1>, nb::c_contig>;

// Configurations a worker claims at a time (Taskflow's dynamic partitioner). A claim is one
// fetch-add on a counter every worker shares; one configuration is a contactTest, microseconds at
// the least, so a chunk of 8 keeps the claim's cache-line traffic small against the work, while
// M = 256 on 18 workers still leaves 32 chunks, enough for the late workers to balance the load.
// A larger chunk starves workers at small M; a smaller one makes the counter the hot spot.
constexpr std::size_t CHUNK_CONFIGURATIONS = 8;

// Below this many configurations a call runs them on the calling thread, on worker 0's clone and
// buffers, and wakes no worker. 64 configurations are 8 chunks: fewer leave most of 8 or more
// workers idle (M = 16 is 2 chunks), so the wake-up and the join, tens of microseconds on a loaded
// machine, buy at most a 2-way split of a few hundred microseconds of work.
constexpr std::size_t INLINE_BELOW_CONFIGURATIONS = 64;

// Bytes between two workers' state: Apple Silicon's cache line is 128 B, x86's 64 B with the
// adjacent-line prefetcher pulling pairs, so 128 keeps two workers off one line on both.
constexpr std::size_t WORKER_STRIDE_BYTES = 128;

// Rows a worker may hold in a call and keep reserved for the next (the default; ContactTestEach
// takes retained_rows). A row in a worker's scratch is a whole ContactResult
// (sizeof about 784 B on 64-bit, against about 161 B for a lean output row: the scratch is about 5x
// the lean output, up to 10x reserved after geometric growth). 2^16 rows are about 51 MB per worker;
// a worker that held more rows than that in a call frees them after the copy, so a single huge batch
// does not pin gigabytes for the handle's life. The decision is on the rows held, not on the
// capacity: capacity is up to twice the rows after geometric growth, and a capacity test would free
// and regrow, at every call, a worker that holds between half the bound and the bound. Re-growing
// costs one allocation per doubling, against more than 65536 contact tests' worth of rows: nothing
// measurable.
constexpr std::size_t RETAINED_ROWS_PER_WORKER = std::size_t{ 1 } << 16;

// The largest thread count accepted. Above every machine's hardware threads today (the largest
// two-socket servers have 512), and below where std::thread creation runs into default per-process
// thread limits; a typo such as threads=100000 is refused instead of reaching tf::Executor, whose
// constructor can terminate the process when a thread fails to start with others already running.
constexpr long THREADS_MAX = 1024;

// The CPUs this process may run on: the affinity mask on Linux (taskset, cpusets, a container's
// cpuset), else the hardware concurrency; 0 where neither is known. CPU quotas (cgroup cpu.max,
// docker --cpus) are not seen: under a quota pass threads explicitly.
inline std::size_t usable_cpus() {
#if defined(__linux__)
    cpu_set_t set;
    CPU_ZERO(&set);
    if (sched_getaffinity(0, sizeof(set), &set) == 0) return static_cast<std::size_t>(CPU_COUNT(&set));
#endif
    return std::thread::hardware_concurrency();
}

// contactTest_each or ContactTestEach got threads < 1.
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

// The sort key of a canonical row, without distance: the slot 0 and slot 1 names, shape_id and
// subshape_id of slot 0 and slot 1.
inline auto sort_key(const tc::ContactResult& c) {
    return std::tie(c.link_ids[0].name(), c.link_ids[1].name(), c.shape_id[0], c.shape_id[1], c.subshape_id[0],
                    c.subshape_id[1]);
}

// Distance, the last key: several rows of one pair and shapes (several contacts, ALL) are ordered
// by distance, not by the order the manager reported them in. A total order: a NaN (a backend's
// degenerate case) sorts after every number and ties with NaN, where operator< would break
// std::sort's strict weak ordering. The row itself is returned as the manager gave it.
inline bool distance_before(double a, double b) { return !std::isnan(a) && (std::isnan(b) || a < b); }

inline bool row_before(const tc::ContactResult& a, const tc::ContactResult& b) {
    const auto ka = sort_key(a);
    const auto kb = sort_key(b);
    if (ka != kb) return ka < kb;
    return distance_before(a.distance, b.distance);
}

// Rows [begin, rows.size()) of one configuration in canonical form; order[begin, rows.size())
// becomes the order to read them in (order[begin + i] is canonical row i), and must have that
// size already. Slots, in place: slot 0 is the link whose name sorts first. Rows: by sort_key,
// then by position, so that rows equal in all of the key keep the manager's order (all such rows
// are one pair's, from one ContactResultMap entry, in the order the manager added them). Without
// this, all three would depend on the clone that ran the configuration: a ContactResultMap is an
// unordered_map whose bucket order follows the clone's insertion history, a backend may choose
// slot 0 by its tree's traversal order (Coal does, for two moving objects), and a body of several
// shapes is several broad-phase objects, met in that order too (FCL). Indices are sorted, not
// rows: a row is 93 scalars and two strings, read once, in this order, by Engine::collect (and
// MSVC's sort refuses ContactResult, C2338). std::sort on a total key, not std::stable_sort: the
// latter takes a temporary buffer from the heap at every call.
inline void canonicalize(tc::ContactResultVector& rows, std::vector<std::size_t>& order, std::size_t begin) {
    for (std::size_t i = begin; i < rows.size(); ++i)
        if (rows[i].link_ids[1].name() < rows[i].link_ids[0].name()) swap_slots(rows[i]);
    const auto first = order.begin() + static_cast<std::ptrdiff_t>(begin);
    std::iota(first, order.end(), begin);
    std::sort(first, order.end(), [&rows](std::size_t x, std::size_t y) {
        if (row_before(rows[x], rows[y])) return true;
        if (row_before(rows[y], rows[x])) return false;
        return x < y;
    });
}

// What a clone copies from its manager that the DiscreteContactManager interface lets a reader
// see, recorded to tell, at the next call, whether the manager changed since: the objects (their
// order, enabled flags, geometry, shape poses and world poses), the active set, the margins and
// the contact-allowed validator. An object's type id (addCollisionObject's mask_id) has no getter
// on the interface: removing an object and adding it back under its name with the same geometry
// objects and shape poses but another type id is not seen, and the clones keep the old one.
// Geometry and validator are compared by identity, through weak
// pointers: an expired one keeps its control block, so a new object never compares equal to it,
// and dropping a record never destroys a geometry or a validator (one held by Python would need
// the GIL).
class ManagerRecord {
public:
    enum class Change : std::uint8_t {
        NONE,       // the clones are the manager
        POSES,      // only world poses differ: applied to the clones
        STRUCTURE,  // anything else: the clones are rebuilt
    };

    void take(const tc::DiscreteContactManager& manager) {
        objects_ = manager.getCollisionObjects();
        state_.clear();
        state_.reserve(objects_.size());
        poses_.clear();
        poses_.reserve(objects_.size());
        for (const tcommon::LinkId& id : objects_) {
            Object& object = state_.emplace_back();
            object.enabled = manager.isCollisionObjectEnabled(id);
            for (const auto& geometry : manager.getCollisionObjectGeometries(id))
                object.geometries.emplace_back(geometry);
            object.shape_poses = manager.getCollisionObjectGeometriesTransforms(id);
            poses_.push_back(manager.getCollisionObjectsTransform(id));
        }
        active_ = manager.getActiveCollisionObjects();
        const tcommon::CollisionMarginData& margins = manager.getCollisionMarginData();
        default_margin_ = margins.getDefaultCollisionMargin();
        pair_margins_ = margins.getCollisionMarginPairData().getCollisionMargins();
        validator_ = manager.getContactAllowedValidator();
    }

    Change compare(const tc::DiscreteContactManager& manager) const {
        if (manager.getCollisionObjects() != objects_) return Change::STRUCTURE;
        for (std::size_t i = 0; i < objects_.size(); ++i) {
            const Object& object = state_[i];
            if (manager.isCollisionObjectEnabled(objects_[i]) != object.enabled) return Change::STRUCTURE;
            const auto& geometries = manager.getCollisionObjectGeometries(objects_[i]);
            if (geometries.size() != object.geometries.size()) return Change::STRUCTURE;
            for (std::size_t s = 0; s < geometries.size(); ++s)
                if (!same_object(object.geometries[s], geometries[s])) return Change::STRUCTURE;
            if (!same_poses(manager.getCollisionObjectGeometriesTransforms(objects_[i]), object.shape_poses))
                return Change::STRUCTURE;
        }
        if (manager.getActiveCollisionObjects() != active_) return Change::STRUCTURE;
        // Exactly: CollisionMarginData::operator== compares with a 1e-5 relative-and-absolute
        // tolerance (tesseract common, collision_margin_data.cpp), and a margin moved by less would
        // leave the clones on the old one. The maxima derive from these two, so they follow.
        const tcommon::CollisionMarginData& margins = manager.getCollisionMarginData();
        if (margins.getDefaultCollisionMargin() != default_margin_) return Change::STRUCTURE;
        if (margins.getCollisionMarginPairData().getCollisionMargins() != pair_margins_) return Change::STRUCTURE;
        if (!same_object(validator_, manager.getContactAllowedValidator())) return Change::STRUCTURE;
        for (std::size_t i = 0; i < objects_.size(); ++i)
            if (manager.getCollisionObjectsTransform(objects_[i]).matrix() != poses_[i].matrix())
                return Change::POSES;
        return Change::NONE;
    }

    const std::vector<tcommon::LinkId>& objects() const { return objects_; }
    const tcommon::VectorIsometry3d& poses() const { return poses_; }

private:
    struct Object {
        bool enabled = false;
        std::vector<std::weak_ptr<const tgeom::Geometry>> geometries;
        tcommon::VectorIsometry3d shape_poses;
    };

    template <class T>
    static bool same_object(const std::weak_ptr<T>& recorded, const std::shared_ptr<T>& current) {
        return !recorded.owner_before(current) && !current.owner_before(recorded);
    }

    static bool same_poses(const tcommon::VectorIsometry3d& a, const tcommon::VectorIsometry3d& b) {
        return a.size() == b.size() &&
               std::equal(a.begin(), a.end(), b.begin(), [](const Eigen::Isometry3d& x, const Eigen::Isometry3d& y) {
                   return x.matrix() == y.matrix();
               });
    }

    std::vector<tcommon::LinkId> objects_;
    std::vector<Object> state_;  // state_[i]: objects_[i]
    tcommon::VectorIsometry3d poses_;  // poses_[i]: objects_[i]'s world pose
    std::unordered_set<tcommon::LinkId> active_;
    double default_margin_ = 0.0;
    tcommon::PairsCollisionMarginData pair_margins_;
    std::weak_ptr<const tcommon::ContactAllowedValidator> validator_;
};

// One call's rows: the result buffers, (M + 1) offsets (configuration m's rows are
// offsets[m]:offsets[m + 1]) and the links the rows' link_index refers to.
struct Collected {
    contact_arrays::ContactBuffers buffers;
    std::unique_ptr<std::int64_t[]> offsets;
    std::vector<tcommon::LinkId> links;
};

// Counters for the tests (ContactTestEach._stats).
struct Stats {
    std::size_t clones_built;     // over the engine's life
    std::size_t clones_live;      // after the last call
    std::size_t scratch_growths;  // in the last call: times a per-worker buffer had to grow
    std::size_t workers_used;     // in the last call: workers that ran at least one chunk
    std::int64_t tests_ns;        // in the last call: wall time of the contact tests (all workers)
    std::int64_t collect_ns;      // in the last call: wall time of the row copy (the caller alone)
};

// A worker pool bound to one manager, with one clone of it per worker, kept between calls.
//
// Cache: every call but the first compares the manager with the record taken when the clones were
// built (ManagerRecord; O(objects) per call, set and map comparisons included: microseconds at a
// few hundred objects, worth measuring at tens of thousands). Objects added, removed, enabled or
// disabled, geometry or shape poses replaced, the active set, the margins or the validator
// changed: the clones are dropped and rebuilt, each by its worker, on its first chunk. Only world
// poses changed, or the ids differ from the last call's (whose objects the clones left at that
// call's last configuration): every clone is reset to the manager's poses on its first chunk.
// Nothing else a clone holds is visible through the DiscreteContactManager interface, so nothing
// else is compared. The manager must not change while a call runs (as for clone()).
//
// Per-configuration loop, allocation-free once warm: each worker keeps its poses, its
// ContactResultMap (its keys and vectors kept between configurations: flattenMoveResults empties
// the vectors and keeps their capacity, as ContactResultMap::clear() does; never release()), a
// staging vector, and the rows and read order of every configuration it ran this call, appended.
// A buffer grows geometrically and keeps its capacity between calls, unless the worker held more
// than retained_rows rows in the call; every growth is counted (Stats::scratch_growths). What
// contactTest allocates inside the backend is the backend's.
//
// Calls are serialized: one at a time per engine (a mutex), so several Python threads may share a
// handle. Different engines run at once.
class Engine {
public:
    Engine(const tc::DiscreteContactManager& source, std::size_t threads,
           std::size_t retained_rows = RETAINED_ROWS_PER_WORKER)
      : source_(source), threads_(threads), retained_rows_(retained_rows) {
        workers_.reserve(threads_);
        for (std::size_t w = 0; w < threads_; ++w) workers_.push_back(std::make_unique<Worker>());
    }

    std::size_t threads() const { return threads_; }

    std::size_t retained_rows() const { return retained_rows_; }

    // Whether the worker pool runs (it starts at the first call that needs it).
    bool pool_started() const { return pool_started_.load(); }

    Stats stats() const {
        return { clones_built_.load(), clones_live_.load(), scratch_growths_.load(), workers_used_.load(),
                 tests_ns_.load(),     collect_ns_.load() };
    }

    // Every configuration, then every row into new buffers. ids and request are the caller's and
    // outlive the call; transforms points at configurations * ids.size() row-major 4x4 matrices.
    Collected run(const std::vector<tcommon::LinkId>& ids, const double* transforms, std::size_t configurations,
                  const tc::ContactRequest& request, contact_arrays::RowFields fields) {
        const std::scoped_lock lock(mutex_);
        synchronize(ids);
        ids_ = &ids;
        transforms_ = transforms;
        request_ = &request;
        spans_.resize(configurations);
        for (const auto& worker : workers_) {
            worker->rows.clear();
            worker->order.clear();
            worker->growths = 0;
            worker->used = false;
        }
        failed_ = false;
        const auto started = std::chrono::steady_clock::now();
        if (configurations > 0 && (configurations < INLINE_BELOW_CONFIGURATIONS || threads_ == 1)) {
            run_chunk(0, 0, configurations);
        } else if (configurations > 0) {
            if (!executor_) {
                executor_.emplace(threads_);
                pool_started_ = true;
            }
            tf::Taskflow flow;
            flow.for_each_by_index(
                tf::IndexRange<std::size_t>(0, configurations, 1),
                [this](tf::IndexRange<std::size_t> range) {
                    run_chunk(static_cast<std::size_t>(executor_->this_worker_id()), range.begin(), range.end());
                },
                tf::DynamicPartitioner(CHUNK_CONFIGURATIONS));
            executor_->run(flow).wait();
        }
        const auto tested = std::chrono::steady_clock::now();
        tests_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(tested - started).count();
        std::size_t growths = 0;
        std::size_t used = 0;
        std::size_t live = 0;
        for (const auto& worker : workers_) {
            growths += worker->growths;
            used += worker->used ? 1 : 0;
            live += worker->clone ? 1 : 0;
        }
        scratch_growths_ = growths;
        workers_used_ = used;
        clones_live_ = live;
        // A worker's exception (a Python validator's error) is rethrown here, every worker idle;
        // its object lives in the exception until the GIL is held again.
        if (error_) std::rethrow_exception(std::exchange(error_, nullptr));
        Collected collected = collect(configurations, fields);
        collect_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - tested)
                          .count();
        return collected;
    }

private:
    // The per-worker state, one cache line apart from the next worker's.
    struct alignas(WORKER_STRIDE_BYTES) Worker {
        std::unique_ptr<tc::DiscreteContactManager> clone;
        std::uint64_t generation = 0;  // the engine's generation_ the clone's poses are at
        tcommon::VectorIsometry3d poses;
        tc::ContactResultMap results;
        tc::ContactResultVector staging;  // one configuration's rows, moved out of results
        tc::ContactResultVector rows;  // every configuration's rows of this call, appended
        std::vector<std::size_t> order;  // order[i]: the row to read i-th (canonicalize)
        std::size_t growths = 0;
        bool used = false;
    };

    // Configuration m's rows: the worker's rows read through order[begin, begin + count).
    struct Span {
        std::size_t worker = 0;
        std::size_t begin = 0;
        std::size_t count = 0;
    };

    // The first call takes the record (no clone exists yet: each is cloned from the manager as it
    // is then); a later call compares the manager with it. One O(objects) pass per call, without
    // the GIL.
    void synchronize(const std::vector<tcommon::LinkId>& ids) {
        const auto change = recorded_ ? record_.compare(source_) : ManagerRecord::Change::STRUCTURE;
        recorded_ = true;
        switch (change) {
            case ManagerRecord::Change::STRUCTURE:
                record_.take(source_);
                for (const auto& worker : workers_) worker->clone.reset();
                ++generation_;
                break;
            case ManagerRecord::Change::POSES:
                record_.take(source_);
                ++generation_;
                break;
            case ManagerRecord::Change::NONE:
                break;
        }
        if (ids != last_ids_) {
            last_ids_ = ids;
            ++generation_;
        }
    }

    // Grows `v` to hold `size` elements, geometrically, counting the growth.
    template <class V>
    static void reserve_counted(V& v, std::size_t size, std::size_t& growths) {
        if (v.capacity() >= size) return;
        v.reserve((std::max)(size, 2 * v.capacity()));  // parenthesised: windows.h's max macro
        ++growths;
    }

    // Configurations [begin, end) on worker w: a Taskflow worker, or the caller as worker 0.
    void run_chunk(std::size_t w, std::size_t begin, std::size_t end) {
        if (failed_) return;
        Worker& worker = *workers_[w];
        try {
            if (!worker.clone) {
                worker.clone = source_.clone();
                worker.generation = generation_;
                ++clones_built_;
            } else if (worker.generation != generation_) {
                worker.clone->setCollisionObjectsTransform(record_.objects(), record_.poses());
                worker.generation = generation_;
            }
            worker.used = true;
            const std::size_t k_count = ids_->size();
            if (worker.poses.size() != k_count) {
                reserve_counted(worker.poses, k_count, worker.growths);
                worker.poses.resize(k_count);
            }
            for (std::size_t m = begin; m < end && !failed_; ++m) test(worker, w, m);
        } catch (...) {
            // The query was unwound part way: the contacts it had added stay in the map and the
            // clone's state is the backend's guess. Both go; the next call clones afresh.
            worker.results.clear();
            worker.clone.reset();
            const std::scoped_lock lock(error_mutex_);
            if (!error_) error_ = std::current_exception();
            failed_ = true;
        }
    }

    // Configuration m on `worker` (number w). No allocation here once the buffers are warm.
    void test(Worker& worker, std::size_t w, std::size_t m) {
        const std::size_t k_count = ids_->size();
        const double* configuration = transforms_ + 16 * k_count * m;
        for (std::size_t k = 0; k < k_count; ++k)
            worker.poses[k].matrix() = Eigen::Map<const RowMajor4d>(configuration + 16 * k);
        worker.clone->setCollisionObjectsTransform(*ids_, worker.poses);
        worker.clone->contactTest(worker.results, *request_);
        const auto count = static_cast<std::size_t>(worker.results.count());
        reserve_counted(worker.staging, count, worker.growths);
        worker.results.flattenMoveResults(worker.staging);
        const std::size_t begin = worker.rows.size();
        reserve_counted(worker.rows, begin + count, worker.growths);
        reserve_counted(worker.order, begin + count, worker.growths);
        std::move(worker.staging.begin(), worker.staging.end(), std::back_inserter(worker.rows));
        worker.order.resize(begin + count);
        canonicalize(worker.rows, worker.order, begin);
        spans_[m] = { w, begin, count };
    }

    // Every row, configuration by configuration and in canonical order; the links are numbered in
    // order of first appearance over the whole batch. Empties the workers' rows, keeping capacity.
    Collected collect(std::size_t configurations, contact_arrays::RowFields fields) {
        auto offsets = std::make_unique<std::int64_t[]>(configurations + 1);
        std::size_t total = 0;
        for (std::size_t m = 0; m < configurations; ++m) {
            offsets[m] = static_cast<std::int64_t>(total);
            total += spans_[m].count;
        }
        offsets[configurations] = static_cast<std::int64_t>(total);
        contact_arrays::ContactBuffers buffers(total, fields);
        contact_arrays::LinkTable links;
        std::size_t r = 0;
        for (std::size_t m = 0; m < configurations; ++m) {
            const Span& span = spans_[m];
            const Worker& worker = *workers_[span.worker];
            for (std::size_t i = span.begin; i < span.begin + span.count; ++i)
                buffers.copy_row(r++, worker.rows[worker.order[i]], links);
        }
        for (const auto& worker : workers_) {
            const std::size_t held = worker->rows.size();
            worker->rows.clear();
            if (held > retained_rows_) {
                tc::ContactResultVector().swap(worker->rows);
                std::vector<std::size_t>().swap(worker->order);
            }
        }
        return { std::move(buffers), std::move(offsets), std::move(links.links) };
    }

    const tc::DiscreteContactManager& source_;
    std::size_t threads_;
    std::size_t retained_rows_;  // a worker that held more rows in a call frees its rows after it
    std::vector<std::unique_ptr<Worker>> workers_;  // workers_[w]: Taskflow worker w's; [0] also the caller's
    std::optional<tf::Executor> executor_;  // threads_ workers, started by the first parallel call
    std::atomic<bool> pool_started_{ false };
    ManagerRecord record_;
    bool recorded_ = false;  // record_ taken (by the first call)
    std::vector<tcommon::LinkId> last_ids_;
    std::uint64_t generation_ = 0;  // bumped when the clones' poses must be reset
    std::mutex mutex_;  // one call at a time

    // The current call's: set before the workers start, read by them
    const std::vector<tcommon::LinkId>* ids_ = nullptr;
    const double* transforms_ = nullptr;
    const tc::ContactRequest* request_ = nullptr;
    std::vector<Span> spans_;  // spans_[m]: configuration m's rows, written by the worker that ran it
    std::atomic<bool> failed_{ false };
    std::mutex error_mutex_;
    std::exception_ptr error_;

    // Read by stats() without the lock: a call may be running
    std::atomic<std::size_t> clones_built_{ 0 };
    std::atomic<std::size_t> clones_live_{ 0 };
    std::atomic<std::size_t> scratch_growths_{ 0 };
    std::atomic<std::size_t> workers_used_{ 0 };
    std::atomic<std::int64_t> tests_ns_{ 0 };
    std::atomic<std::int64_t> collect_ns_{ 0 };
};

constexpr const char* CONTACT_TEST_EACH_DOC =
    "Contact test at each of M configurations: every configuration's contacts as one ContactArrays.\n\n"
    "Configuration m sets the K objects `ids` to `transforms[m]` and runs contactTest(request);\n"
    "every other object keeps its pose in this manager. The result equals, configuration by\n"
    "configuration, setCollisionObjectsTransform(ids, transforms[m]), contactTest into a fresh\n"
    "ContactResultMap and to_arrays(), in canonical form: in each row, slot 0 is the link whose\n"
    "name sorts first (the slots swapped and the normal negated where the manager chose the\n"
    "other); a configuration's rows are sorted by the two link names, shape_id and subshape_id\n"
    "of both slots, then distance (NaN last); rows equal in all of these keep the manager's\n"
    "order. On Bullet and Coal the result does not depend on `threads`, bit for bit. FCL does\n"
    "not reproduce itself: the same loop on two clones differs by up to ~5e-7 m in distance, so\n"
    "its floats, and the order of one pair's rows closer than that, can vary between calls.\n"
    "FIRST reports one pair in contact, which one depending on the order the broad phase meets\n"
    "them.\n\n"
    "The batch runs on clones of this manager, one per worker thread, which is left unchanged.\n"
    "Workers claim configurations in chunks of ContactTestEach.chunk (dynamic scheduling); fewer\n"
    "than ContactTestEach.inline_below configurations run on the calling thread alone. The\n"
    "GIL is released from the first clone to the last row copied; a Python validator takes it\n"
    "for each pair it judges. This call builds its workers and clones and drops them after; to\n"
    "keep them between calls, use ContactTestEach(manager), which gives the same result.\n\n"
    "Args:\n"
    "    ids: K object ids (LinkId or str); an id this manager does not hold is skipped.\n"
    "    transforms: (M, K, 4, 4) float64 world poses, translation in m; [m, k] is ids[k]'s pose\n"
    "        in configuration m.\n"
    "    request: The ContactRequest of every query.\n"
    "    threads: Worker threads, 1 to 1024; more than M runs M. The default is 1: this call\n"
    "        starts its threads and drops them, so it parallelises only when asked; the handle,\n"
    "        which keeps its pool, defaults to every usable CPU.\n"
    "    full: Every field of a row. False (default): a lean row, without transform, cc_time,\n"
    "        cc_type and cc_transform, which have 0 rows: the poses are transforms[m] for ids\n"
    "        and this manager's for the rest, and a discrete test has no cast.\n\n"
    "Returns:\n"
    "    (arrays, offsets): configuration m's contacts are rows offsets[m]:offsets[m + 1] of\n"
    "    every field of arrays; offsets is (M + 1,) int64, offsets[0] == 0.\n\n"
    "Raises:\n"
    "    TransformCountMismatchError: len(ids) is not transforms.shape[1].\n"
    "    NotRotationError: transforms[m, k] is not a rigid transform (named in the message).\n"
    "    ThreadCountError: threads outside 1 to 1024.";

constexpr const char* CONTACT_TEST_EACH_CLASS_DOC =
    "contactTest_each with its worker pool and manager clones kept between calls.\n\n"
    "Bound to one DiscreteContactManager, which it keeps alive. Owns a pool of `threads` worker\n"
    "threads and, once a worker has run, that worker's clone of the manager and its buffers.\n"
    "run() gives what manager.contactTest_each gives for the same arguments.\n\n"
    "Every run() first compares the manager with what the clones were built from. Objects added,\n"
    "removed, enabled or disabled, their geometry or shape poses, the active set, the margins or\n"
    "the contact-allowed validator changed: the clones are rebuilt. Only object poses changed:\n"
    "they are applied to the clones. An object's type id cannot be read from the manager: one\n"
    "removed and added back with the same geometry objects but another type id is not seen.\n"
    "The manager must not be changed while a run() is under way. A worker whose query raised\n"
    "(a Python validator's error) drops its clone. The pool's threads do not survive os.fork():\n"
    "make the handle in the process that uses it.\n\n"
    "Calls on one handle run one at a time (several Python threads may share it); calls on\n"
    "different handles run at once. A Python validator must not call run() on the handle that\n"
    "is running it: the inner call waits for the outer one, which waits for the validator.\n\n"
    "A worker keeps the capacity of its buffers between calls: once warm, the per-configuration\n"
    "loop allocates nothing outside the backend's contactTest. A worker holds a whole\n"
    "ContactResult (~784 B) per row until the copy, about 5x the lean output row (up to 10x\n"
    "reserved); a worker that held more than retained_rows rows in a call frees them after it,\n"
    "and one at or below the bound keeps its capacity. For a very large batch, several run()\n"
    "calls bound the peak.\n\n"
    "Args:\n"
    "    manager: The manager whose objects, poses and settings every run() uses.\n"
    "    threads: Worker threads, 1 to 1024. None (default): the CPUs this process may run on\n"
    "        (its affinity mask on Linux, else the hardware concurrency). CPU quotas (cgroup\n"
    "        cpu.max, docker --cpus) are not seen: under a quota pass threads. Capped at 1024.\n"
    "    retained_rows: Rows a worker may hold in one call and keep reserved for the next\n"
    "        (default 65536, about 51 MB per worker); 0 frees every worker's rows after each call.\n\n"
    "Raises:\n"
    "    ThreadCountError: threads outside 1 to 1024, or threads None and the usable CPU count\n"
    "        unknown.";

constexpr const char* CONTACT_TEST_EACH_RUN_DOC =
    "Contact test at each of M configurations, on the kept workers and clones.\n\n"
    "Same arguments, result and errors as DiscreteContactManager.contactTest_each, without\n"
    "`threads` (the handle's).";

}  // namespace contact_test_each
