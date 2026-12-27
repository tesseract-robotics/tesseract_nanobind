#pragma once

// Both contact managers' contactTest_each and the discrete ContactTestEach handle: M independent
// configurations or sweeps of K objects in one call (docs/user-guide/batched.md, "Contact queries").
// Everything here is pure C++ and runs without the GIL: the clones, the transform updates, the
// queries, the canonical form and the copy into the result buffers. The binding (collision.cpp)
// checks the arguments and releases the GIL around Engine::run, so that scripts/audit_gil.py,
// which reads the binding TU, sees the release.
//
// ContactTestEach keeps one Engine between calls (its own
// executor, its clones and their scratch); contactTest_each builds one for the call (its clones)
// and runs it on the process-wide executor (shared_executor). An executor is started at the first
// call of INLINE_BELOW_CONFIGURATIONS or more on two or more lanes: a smaller call, or a one-lane
// engine, runs on the calling thread and starts no thread.
//
// Shared state: the clones share the manager's geometry (Coal's coal::CollisionGeometry, Bullet's
// btCollisionShape, FCL's fcl::CollisionGeometry) and validators. The clones are built on the
// calling thread before any lane runs (Engine::build_clones), and the discrete query path only
// reads what they share. In the pinned sources (scripts/native_stack.py), for Coal:
// tesseract_collision_coal coal_utils.cpp createShapePrimitive computes a geometry's local AABB
// once, before it enters the geometry cache (:453), and objects are built over it without
// recomputing it (:1968); a clone copy-constructs each coal::CollisionObject, which shares cgeom,
// and writes only its own world AABB (cloneFrom, :2056-2080); coal::CollisionObject::computeAABB
// reads cgeom->aabb_local (coal collision_object.h:275-290). Convex neighbours and support warm
// starts are built with the geometry, GJK/EPA state lives in each manager, scratch is
// thread_local, and the lazily built SDF data is behind std::call_once. Bullet and FCL: the same
// shape (docs/user-guide/batched.md, "Contact queries"). So no geometry is copied per lane and the
// query path takes no lock. For continuous queries, each Bullet clone builds its own cast shapes
// (makeCastCollisionObject) and each Coal clone builds its own cast objects. The mutable relative
// motion belongs to these wrappers, not the underlying geometry.

#include "contact_arrays.h"
#include "tesseract_nb.h"
#include "transform_stack.h"

#include <nanobind/stl/pair.h>

#include <taskflow/algorithm/for_each.hpp>
#include <taskflow/taskflow.hpp>

#include <tesseract/collision/coal/coal_discrete_managers.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/types.h>
#include <tesseract/common/collision_margin_data.h>
#include <tesseract/geometry/geometry.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <vector>

#if defined(__linux__)
#include <sched.h>
#endif
#if !defined(_WIN32)
#include <unistd.h>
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

struct UnregisteredCollisionObjectError : std::out_of_range {
    using std::out_of_range::out_of_range;
};

// Bullet's Simple managers crash when asked to test a scene with no objects (#615).
// An empty set of pose updates alone says nothing about contacts in the scene.
inline bool empty_scene(const std::vector<tcommon::LinkId>& objects,
                        const std::vector<tcommon::LinkId>& updates = {}) {
    if (!objects.empty()) return false;
    if (!updates.empty())
        throw UnregisteredCollisionObjectError("Cannot update '" + updates.front().name() +
                                               "': the contact manager has no registered collision objects");
    return true;
}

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

    // A continuous batch never keeps clones between calls. It needs only the link table.
    void take(const tc::ContinuousContactManager& manager) { objects_ = manager.getCollisionObjects(); }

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

// A contact named a link the manager does not hold: a backend broke the interface's contract.
struct UnknownContactLinkError : std::logic_error {
    using std::logic_error::logic_error;
};

// How a lane claims its next configurations from the shared counter.
enum class Schedule : std::uint8_t {
    DYNAMIC,  // `chunk` configurations at a time
    GUIDED,   // max(chunk, remaining / (2 * lanes)) at a time: large claims first, `chunk` at the end
};

// Counters for the tests and the benchmark (ContactTestEach._stats).
struct Stats {
    std::size_t clones_built = 0;     // over the engine's life
    std::size_t clones_live = 0;      // after the last call
    std::size_t scratch_growths = 0;  // in the last call: times a per-lane buffer had to grow
    std::size_t workers_used = 0;     // in the last call: lanes that ran at least one configuration
    std::int64_t clone_ns = 0;        // in the last call: wall time of the clones built before the lanes start
    std::int64_t tests_ns = 0;        // in the last call: wall time from the start to the last lane's last test
    std::int64_t collect_ns = 0;      // in the last call: wall time of the numbering and the row copy
    std::vector<std::int64_t> lane_finish_ns;  // in the last call: per used lane, its last test's end
    std::vector<std::int64_t> lane_busy_ns;    // in the last call: per used lane, time inside its chunks
};

// The process-wide executor of both contactTest_each methods, built at the first call
// that runs on more than one thread, with one worker per usable CPU; a call's `threads` bounds its
// lanes, not this pool. Never destroyed: a child of os.fork() inherits the object but not its
// threads, so destroying it there would wait on threads that do not exist; the child builds its
// own (the pid check) and the parent's copy stays unreferenced. Windows has no fork.
inline tf::Executor& shared_executor() {
    static std::mutex mutex;
    static tf::Executor* executor = nullptr;
#if !defined(_WIN32)
    static pid_t owner = 0;
    const std::scoped_lock lock(mutex);
    if (executor == nullptr || owner != getpid()) {
        executor = new tf::Executor((std::max)(usable_cpus(), std::size_t{ 1 }));
        owner = getpid();
    }
#else
    const std::scoped_lock lock(mutex);
    if (executor == nullptr) executor = new tf::Executor((std::max)(usable_cpus(), std::size_t{ 1 }));
#endif
    return *executor;
}

// The batch engine: `lanes` lanes, each with its own clone of one manager and its own scratch,
// run as tasks of a Taskflow executor (the engine's own, or the process-wide one).
//
// A call is one task graph: `lanes` test tasks, one numbering task, `lanes` copy tasks.
//   1. Test. Each lane claims configurations from a shared counter (Schedule; one successful CAS
//      per claim) and, for each, poses its clone, runs contactTest into its ContactResultMap, puts the
//      rows in canonical form (an index sort, canonicalize) and appends them to its scratch. For
//      every row it also records which manager objects the two links are and where in the batch
//      each object first appears.
//   2. Number. One task, O(M + lanes * objects): the offsets by an exclusive prefix sum of the
//      configurations' row counts, the links numbered in order of first appearance over the
//      batch (a min over the lanes' records, then a sort), the output buffers allocated.
//   3. Copy. The lanes claim configurations again and copy each one's rows to rows
//      offsets[m]:offsets[m + 1] of the output: disjoint rows, no lock.
// The rows of one configuration come from the one lane that ran it, so neither the lane count
// nor the schedule changes the output (Stats aside).
//
// Lanes, not Taskflow's for_each_index: a lane's state is indexed by the lane, so the engine
// runs on any executor, the process-wide one included, with exactly `lanes`-way parallelism;
// for_each_index's partitioners run on every worker of the executor and give no index a task
// can own state by except the worker id. The claim loop is the dynamic (or guided) partitioner.
//
// Cache: every call but the first compares the manager with the record taken when the clones
// were built (ManagerRecord; O(objects) per call). Objects added, removed, enabled or disabled,
// geometry or shape poses replaced, the active set, the margins or the validator changed: the
// clones are dropped and rebuilt. Only world poses changed, or the ids differ from the last
// call's: every clone is reset to the manager's poses by its lane, on its first claim. The
// manager must not change while a call runs (as for clone()).
//
// Clones are built on the calling thread, before the graph runs (build_clones): one per lane that
// can get work, min(lanes, ceil(M / chunk)), so the manager is only ever read by that thread, and
// whatever clone() computes on the geometry the clones share is computed before any query runs.
//
// Who touches what during a call (the graph's edges, test tasks -> numbering -> copy tasks, and
// executor.run().wait() order the phases; the private pool coordinates its first two claims):
//   member                        written by                       read by
//   source_, record_,             calling thread, before the graph calling thread; record_ and
//     object_index_, generation_,                                  object_index_ also by lanes
//     ids_, transforms_, request_,                                 (read-only)
//     configurations_, fields_,
//     schedule_, chunk_, active_lanes_
//   lane_state_[l] (clone, poses, lane l in phase 1                lane l; numbering (first_seen,
//     results, staging, rows,     (calling thread: build_clones,   used); every copy task (rows,
//     order, objects, first_seen) begin_call, finish_call)         order, objects), after phase 1
//   next_test_, next_copy_        lanes: compare-exchange (atomic) lanes
//   spans_[m]                     the one lane that claimed m      numbering, copy tasks
//   failed_                       any task (atomic: a hint; the    every task, to stop early
//                                 error itself is error_)
//   error_                        any task, under error_mutex_     calling thread, after the graph
//   first_, seen_, link_of_,      numbering                        copy tasks; calling thread
//     collected_, tested_
//   stats_, clones_built_,        calling thread, under mutex_     stats(), under mutex_
//     clone_ns_
// The geometry and validators the clones share are read by every lane and written by none: see
// the head of this file.
//
// Per-configuration loop, allocation-free once warm: each lane keeps its poses, its
// ContactResultMap (flattenMoveResults empties its vectors and keeps their capacity, as
// ContactResultMap::clear() does; never release()), a staging vector, and the rows, read order
// and object indices of every configuration it ran this call, appended. A buffer grows
// geometrically and never shrinks inside a call; after the call, a lane that held more than
// retained_rows rows frees them (the handle's policy). Every growth is counted
// (Stats::scratch_growths). What contactTest allocates inside the backend is the backend's.
//
// Calls are serialized: one at a time per engine (a mutex), so several Python threads may share
// a handle. Different engines run at once, on the process-wide executor too.
template <class Manager>
class BatchEngine {
    static constexpr bool SWEEP = std::is_same_v<Manager, tc::ContinuousContactManager>;
    static constexpr std::size_t ENDPOINTS = SWEEP ? 2 : 1;

public:
    using Transforms = std::array<const double*, ENDPOINTS>;

    // Where the lanes run when a call runs more than one.
    enum class Pool : std::uint8_t {
        OWN,     // the engine's own executor of `lanes` workers, built at the first such call (ContactTestEach)
        SHARED,  // shared_executor() (contactTest_each)
    };

    BatchEngine(const Manager& source, std::size_t lanes,
                std::size_t retained_rows = RETAINED_ROWS_PER_WORKER, Pool pool = Pool::OWN)
      : source_(source), lanes_(lanes), retained_rows_(retained_rows), pool_(pool) {
        lane_state_.reserve(lanes_);
        for (std::size_t l = 0; l < lanes_; ++l) lane_state_.push_back(std::make_unique<Lane>());
    }

    std::size_t threads() const { return lanes_; }

    std::size_t retained_rows() const { return retained_rows_; }

    // Whether this engine's own executor runs (it starts at the first call that needs it).
    bool pool_started() const {
        const std::scoped_lock lock(mutex_);
        return own_.has_value();
    }

    // The claim policy, for the benchmark (ContactTestEach._set_schedule).
    void set_schedule(Schedule schedule, std::size_t chunk) {
        const std::scoped_lock lock(mutex_);
        schedule_ = schedule;
        chunk_ = (std::max)(chunk, std::size_t{ 1 });
    }

    Stats stats() const {
        const std::scoped_lock lock(mutex_);
        return stats_;
    }

    // Every configuration, then every row into new buffers. ids and request are the caller's and
    // outlive the call. Each endpoint has configurations * ids.size() row-major 4x4 matrices.
    Collected run(const std::vector<tcommon::LinkId>& ids, Transforms transforms, std::size_t configurations,
                  const tc::ContactRequest& request, contact_arrays::RowFields fields) {
        const std::scoped_lock lock(mutex_);
        synchronize(ids);
        // Synchronize first so a handle drops its old clones when the last object disappears.
        if (empty_scene(record_.objects(), ids)) {
            stats_ = Stats{};
            stats_.clones_built = clones_built_;
            // Value initialization gives one zero offset per boundary, even for zero samples.
            return { contact_arrays::ContactBuffers(0, fields),
                     std::make_unique<std::int64_t[]>(configurations + 1), {} };
        }
        ids_ = &ids;
        transforms_ = transforms;
        request_ = &request;
        configurations_ = configurations;
        fields_ = fields;
        spans_.resize(configurations);
        for (const auto& lane : lane_state_) lane->begin_call();
        next_test_ = 0;
        next_copy_ = 0;
        failed_ = false;
        collected_.reset();
        tested_ = Clock::time_point{};
        const bool inline_call = configurations < INLINE_BELOW_CONFIGURATIONS || lanes_ == 1;
        // Lanes that can get work: one per chunk at most (a guided claim is a chunk or more).
        // For a nonempty batch, count the first chunk separately so even SIZE_MAX cannot wrap the sum.
        active_lanes_ = configurations == 0 ? 0
                        : inline_call       ? 1
                                            : (std::min)(lanes_, 1 + (configurations - 1) / chunk_);
        build_clones();
        started_ = Clock::now();
        if (inline_call) {
            run_tests(0);
            number();
            run_copies();
        } else {
            tf::Executor& executor = executor_for_call();
            build_flow();
            // From a worker of the same executor (a Python validator calling contactTest_each),
            // corun keeps that worker working instead of blocking it.
            if (executor.this_worker_id() >= 0)
                executor.corun(*flow_);
            else
                executor.run(*flow_).wait();
        }
        finish_call();
        // A lane's exception (a Python validator's error) is rethrown here, every lane idle; its
        // object lives in the exception until the GIL is held again.
        if (error_) std::rethrow_exception(std::exchange(error_, nullptr));
        Collected collected = std::move(*collected_);
        collected_.reset();
        return collected;
    }

private:
    using Clock = std::chrono::steady_clock;

    // (configuration, 2 * canonical row + slot): where in the batch a link is first met, in the
    // order the output rows are numbered.
    using FirstSeen = std::pair<std::uint64_t, std::uint64_t>;
    static constexpr FirstSeen NEVER_SEEN{ (std::numeric_limits<std::uint64_t>::max)(),
                                           (std::numeric_limits<std::uint64_t>::max)() };

    // One lane's state, one cache line apart from the next lane's.
    struct alignas(WORKER_STRIDE_BYTES) Lane {
        std::unique_ptr<Manager> clone;
        std::uint64_t generation = 0;  // the engine's generation_ the clone's poses are at
        std::array<tcommon::VectorIsometry3d, ENDPOINTS> poses;
        tc::ContactResultMap results;
        tc::ContactResultVector staging;  // one configuration's rows, moved out of results
        tc::ContactResultVector rows;  // every configuration's rows of this call, appended
        std::vector<std::size_t> order;  // order[i]: the row to read i-th (canonicalize)
        std::vector<std::array<std::int32_t, 2>> objects;  // objects[i]: canonical row i's links, as object indices
        std::vector<FirstSeen> first_seen;  // first_seen[o]: object o's first appearance in this lane's rows
        std::size_t growths = 0;
        bool used = false;
        Clock::time_point finished{};
        std::int64_t busy_ns = 0;

        void query(const tc::ContactRequest& request) {
            if constexpr (!SWEEP) {
                // A repeated pose can land on any lane. Seed the narrow phase from the
                // current geometry even when this row updates no transforms (#567).
                if (auto* coal = dynamic_cast<tc::tesseract_collision_coal::CoalDiscreteBVHManager*>(clone.get())) {
                    coal->contactTestIndependent(results, request);
                    return;
                }
            }
            clone->contactTest(results, request);
        }

        void begin_call() {
            rows.clear();
            order.clear();
            objects.clear();
            growths = 0;
            used = false;
            busy_ns = 0;
        }
    };

    // Configuration m's rows: the lane's rows read through order[begin, begin + count).
    struct Span {
        std::size_t lane = 0;
        std::size_t begin = 0;
        std::size_t count = 0;
    };

    // A fast worker can finish a whole batch before Taskflow schedules a second lane. Let it
    // process its first chunk immediately, then give the second claim to another worker.
    // Only a handle can promise a peer: its executor runs one graph at a time with a worker
    // per lane. Waiting on the shared executor could deadlock concurrent or nested calls.
    struct PrivatePool {
        explicit PrivatePool(std::size_t lanes) : executor(lanes) {}

        void wait_for_peer(const std::atomic<std::size_t>& next, std::size_t first_end) {
            const auto claimed = [&next, first_end] { return next.load(std::memory_order_relaxed) > first_end; };
            if (claimed()) return;
            std::unique_lock lock(mutex);
            peer.wait(lock, claimed);
        }

        void notify_first() {
            // Pair with the waiter's predicate check so a notification cannot be lost.
            const std::scoped_lock lock(mutex);
            peer.notify_one();
        }

        std::mutex mutex;
        std::condition_variable peer;
        tf::Executor executor;
    };

    tf::Executor& executor_for_call() {
        if (pool_ == Pool::SHARED) return shared_executor();
        if (!own_) own_.emplace(lanes_);
        return own_->executor;
    }

    // lanes test tasks -> one numbering task -> lanes copy tasks; built once, run at every call.
    void build_flow() {
        if (flow_) return;
        flow_.emplace();
        tf::Task numbering = flow_->emplace([this] { number(); });
        for (std::size_t l = 0; l < lanes_; ++l) {
            tf::Task tests = flow_->emplace([this, l] { run_tests(l); });
            tf::Task copies = flow_->emplace([this] { run_copies(); });
            tests.precede(numbering);
            numbering.precede(copies);
        }
    }

    // The first call takes the record (no clone exists yet: each is cloned from the manager as it
    // is then); a later call compares the manager with it. One O(objects) pass per call.
    void synchronize(const std::vector<tcommon::LinkId>& ids) {
        auto change = ManagerRecord::Change::STRUCTURE;
        if constexpr (!SWEEP) {
            if (recorded_) change = record_.compare(source_);
            recorded_ = true;
        }
        switch (change) {
            case ManagerRecord::Change::STRUCTURE:
                record_.take(source_);
                for (const auto& lane : lane_state_) lane->clone.reset();
                object_index_.clear();
                for (std::size_t o = 0; o < record_.objects().size(); ++o)
                    object_index_.emplace(record_.objects()[o], static_cast<std::int32_t>(o));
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

    std::size_t claim_size(std::size_t remaining) const {
        return schedule_ == Schedule::GUIDED ? (std::max)(chunk_, remaining / (2 * lanes_)) : chunk_;
    }

    // Claims the next configurations [begin, end) from `next`; false when none are left.
    bool claim(std::atomic<std::size_t>& next, std::size_t& begin, std::size_t& end) const {
        std::size_t current = next.load(std::memory_order_relaxed);
        std::size_t take = 0;
        do {
            if (current >= configurations_) return false;
            take = claim_size(configurations_ - current);
        } while (!next.compare_exchange_weak(current, current + take, std::memory_order_relaxed));
        begin = current;
        end = (std::min)(current + take, configurations_);
        return true;
    }

    // Every active lane's missing clone, on the calling thread, one after the other, before any lane
    // runs: no worker ever calls source_.clone(), so the manager is read by one thread at a time
    // and the geometry the clones share is not written during the batch (clone() is where a
    // backend may compute shared data, such as a local AABB). A clone takes the manager's current
    // world poses, so it is at generation_ already.
    void build_clones() {
        const auto start = Clock::now();
        std::size_t built = 0;
        for (std::size_t l = 0; l < active_lanes_; ++l) {
            Lane& lane = *lane_state_[l];
            if (lane.clone) continue;
            lane.clone = source_.clone();
            lane.generation = generation_;
            ++built;
            ++clones_built_;
        }
        clone_ns_ = built == 0 ? 0 : std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count();
    }

    // Phase 1 on lane l: claims configurations until none are left. A lane past active_lanes_ has
    // no clone and leaves at once.
    void run_tests(std::size_t l) {
        if (l >= active_lanes_) return;
        Lane& lane = *lane_state_[l];
        const bool need_peer = own_ && active_lanes_ > 1;
        std::size_t begin = 0;
        std::size_t end = 0;
        try {
            while (!failed_ && claim(next_test_, begin, end)) {
                const auto chunk_start = Clock::now();
                if (!lane.used) {
                    // The second claim starts at the end of the first, even for guided claims.
                    // Signal before prepare() or a validator can throw.
                    if (need_peer && begin == claim_size(configurations_)) own_->notify_first();
                    prepare(lane);
                }
                for (std::size_t m = begin; m < end && !failed_; ++m) test(lane, l, m);
                lane.finished = Clock::now();
                lane.busy_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(lane.finished - chunk_start).count();
                if (begin == 0 && need_peer) own_->wait_for_peer(next_test_, end);
            }
        } catch (...) {
            // The query was unwound part way: the contacts it had added stay in the map and the
            // clone's state is the backend's guess. Both go; the next call clones afresh.
            lane.results.clear();
            lane.clone.reset();
            fail(std::current_exception());
        }
    }

    // A lane's first claim in a call: its clone (built by build_clones) re-posed if the manager's
    // poses or the ids changed since, its buffers sized. Writes only the lane's own state.
    void prepare(Lane& lane) {
        lane.used = true;
        if (lane.generation != generation_) {
            lane.clone->setCollisionObjectsTransform(record_.objects(), record_.poses());
            lane.generation = generation_;
        }
        const std::size_t k_count = ids_->size();
        for (auto& poses : lane.poses) {
            if (poses.size() == k_count) continue;
            reserve_counted(poses, k_count, lane.growths);
            poses.resize(k_count);
        }
        const std::size_t object_count = record_.objects().size();
        reserve_counted(lane.first_seen, object_count, lane.growths);
        lane.first_seen.assign(object_count, NEVER_SEEN);
    }

    // Configuration m on `lane` (number l). No allocation here once the buffers are warm.
    void test(Lane& lane, std::size_t l, std::size_t m) {
        const std::size_t k_count = ids_->size();
        for (std::size_t e = 0; e < ENDPOINTS; ++e)
            for (std::size_t k = 0; k < k_count; ++k)
                lane.poses[e][k].matrix() = Eigen::Map<const RowMajor4d>(transforms_[e] + 16 * (m * k_count + k));
        if constexpr (SWEEP)
            lane.clone->setCollisionObjectsTransform(*ids_, lane.poses[0], lane.poses[1]);
        else
            lane.clone->setCollisionObjectsTransform(*ids_, lane.poses[0]);
        lane.query(*request_);
        const auto count = static_cast<std::size_t>(lane.results.count());
        reserve_counted(lane.staging, count, lane.growths);
        lane.results.flattenMoveResults(lane.staging);
        const std::size_t begin = lane.rows.size();
        reserve_counted(lane.rows, begin + count, lane.growths);
        reserve_counted(lane.order, begin + count, lane.growths);
        reserve_counted(lane.objects, begin + count, lane.growths);
        std::move(lane.staging.begin(), lane.staging.end(), std::back_inserter(lane.rows));
        lane.order.resize(begin + count);
        canonicalize(lane.rows, lane.order, begin);
        lane.objects.resize(begin + count);
        for (std::size_t i = 0; i < count; ++i) {
            const tc::ContactResult& row = lane.rows[lane.order[begin + i]];
            for (std::size_t k = 0; k < 2; ++k) {
                const auto found = object_index_.find(row.link_ids[k]);
                if (found == object_index_.end())
                    throw UnknownContactLinkError("contactTest_each: a contact names link '" + row.link_ids[k].name() +
                                                  "', which the manager does not hold");
                const std::int32_t object = found->second;
                lane.objects[begin + i][k] = object;
                const FirstSeen seen{ m, 2 * i + k };
                if (seen < lane.first_seen[static_cast<std::size_t>(object)])
                    lane.first_seen[static_cast<std::size_t>(object)] = seen;
            }
        }
        spans_[m] = { l, begin, count };
    }

    // Phase 2, one task: offsets, link numbering, output buffers.
    void number() {
        if (failed_) return;
        try {
            const auto numbering_start = Clock::now();
            tested_ = numbering_start;
            auto offsets = std::make_unique<std::int64_t[]>(configurations_ + 1);
            std::size_t total = 0;
            for (std::size_t m = 0; m < configurations_; ++m) {
                offsets[m] = static_cast<std::int64_t>(total);
                total += spans_[m].count;
            }
            offsets[configurations_] = static_cast<std::int64_t>(total);
            // Object o's first appearance over the batch: the least over the lanes' records.
            const std::size_t object_count = record_.objects().size();
            first_.assign(object_count, NEVER_SEEN);
            for (const auto& lane : lane_state_)
                if (lane->used)
                    for (std::size_t o = 0; o < object_count; ++o)
                        first_[o] = (std::min)(first_[o], lane->first_seen[o]);
            seen_.clear();
            for (std::size_t o = 0; o < object_count; ++o)
                if (first_[o] != NEVER_SEEN) seen_.push_back(static_cast<std::int32_t>(o));
            std::sort(seen_.begin(), seen_.end(), [this](std::int32_t a, std::int32_t b) {
                return first_[static_cast<std::size_t>(a)] < first_[static_cast<std::size_t>(b)];
            });
            link_of_.assign(object_count, -1);
            std::vector<tcommon::LinkId> links;
            links.reserve(seen_.size());
            for (std::size_t j = 0; j < seen_.size(); ++j) {
                link_of_[static_cast<std::size_t>(seen_[j])] = static_cast<std::int32_t>(j);
                links.push_back(record_.objects()[static_cast<std::size_t>(seen_[j])]);
            }
            collected_.emplace(Collected{ contact_arrays::ContactBuffers(total, fields_), std::move(offsets),
                                          std::move(links) });
        } catch (...) {
            fail(std::current_exception());
        }
    }

    // Phase 3 on one lane: claims configurations and copies their rows to the output.
    void run_copies() {
        if (failed_ || !collected_) return;
        contact_arrays::ContactBuffers& buffers = collected_->buffers;
        const std::int64_t* offsets = collected_->offsets.get();
        std::size_t begin = 0;
        std::size_t end = 0;
        while (claim(next_copy_, begin, end))
            for (std::size_t m = begin; m < end; ++m) {
                const Span& span = spans_[m];
                const Lane& lane = *lane_state_[span.lane];
                auto r = static_cast<std::size_t>(offsets[m]);
                for (std::size_t i = span.begin; i < span.begin + span.count; ++i, ++r) {
                    const auto& objects = lane.objects[i];
                    buffers.copy_row(r, lane.rows[lane.order[i]], link_of_[static_cast<std::size_t>(objects[0])],
                                     link_of_[static_cast<std::size_t>(objects[1])]);
                }
            }
    }

    void fail(std::exception_ptr error) {
        const std::scoped_lock lock(error_mutex_);
        if (!error_) error_ = std::move(error);
        failed_ = true;
    }

    // After the graph, every lane idle: the stats, then the release policy.
    void finish_call() {
        const auto done = Clock::now();
        Stats stats;
        stats.clones_built = clones_built_;
        stats.clone_ns = clone_ns_;
        for (const auto& lane : lane_state_) {
            stats.scratch_growths += lane->growths;
            stats.clones_live += lane->clone ? 1 : 0;
            if (!lane->used) continue;
            ++stats.workers_used;
            stats.lane_finish_ns.push_back(
                std::chrono::duration_cast<std::chrono::nanoseconds>(lane->finished - started_).count());
            stats.lane_busy_ns.push_back(lane->busy_ns);
        }
        const auto tested = tested_ == Clock::time_point{} ? done : tested_;  // phase 2 did not run: a lane failed
        stats.tests_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(tested - started_).count();
        stats.collect_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(done - tested).count();
        stats_ = std::move(stats);
        for (const auto& lane : lane_state_) {
            if (lane->rows.size() <= retained_rows_) continue;
            tc::ContactResultVector().swap(lane->rows);
            std::vector<std::size_t>().swap(lane->order);
            std::vector<std::array<std::int32_t, 2>>().swap(lane->objects);
        }
    }

    const Manager& source_;
    std::size_t lanes_;
    std::size_t retained_rows_;  // a lane that held more rows in a call frees them after it
    Pool pool_;
    std::vector<std::unique_ptr<Lane>> lane_state_;  // lane_state_[l]: lane l's; [0] also the inline path's
    std::optional<PrivatePool> own_;  // lanes_ workers, started by the first parallel call
    std::optional<tf::Taskflow> flow_;  // the call graph, built by the first parallel call
    Schedule schedule_ = Schedule::DYNAMIC;
    std::size_t chunk_ = CHUNK_CONFIGURATIONS;
    ManagerRecord record_;
    bool recorded_ = false;  // record_ taken (by the first call)
    std::unordered_map<tcommon::LinkId, std::int32_t> object_index_;  // record_.objects() position
    std::vector<tcommon::LinkId> last_ids_;
    std::uint64_t generation_ = 0;  // bumped when the clones' poses must be reset
    std::size_t clones_built_ = 0;  // build_clones(), on the calling thread
    std::int64_t clone_ns_ = 0;  // build_clones() of the last call: wall time of the clones it built
    mutable std::mutex mutex_;  // one call at a time; stats() and the accessors wait for it
    Stats stats_;

    // The current call's: set before the lanes start, read by them
    const std::vector<tcommon::LinkId>* ids_ = nullptr;
    Transforms transforms_{};
    const tc::ContactRequest* request_ = nullptr;
    std::size_t configurations_ = 0;
    std::size_t active_lanes_ = 0;  // lanes [0, active_lanes_) have a clone and may claim work
    contact_arrays::RowFields fields_ = contact_arrays::RowFields::LEAN;
    Clock::time_point started_{};
    Clock::time_point tested_{};  // set by number(): the end of phase 1; zero until then
    std::atomic<std::size_t> next_test_{ 0 };  // the next unclaimed configuration, phase 1
    std::atomic<std::size_t> next_copy_{ 0 };  // the same, phase 3
    std::vector<Span> spans_;  // spans_[m]: configuration m's rows, written by the lane that ran it
    std::vector<FirstSeen> first_;  // number(): first_[o], object o's first appearance
    std::vector<std::int32_t> seen_;  // number(): the objects met, in order of first appearance
    std::vector<std::int32_t> link_of_;  // number(): link_of_[o], object o's index in links
    std::optional<Collected> collected_;  // number(): the output, filled by phase 3
    std::atomic<bool> failed_{ false };
    std::mutex error_mutex_;
    std::exception_ptr error_;
};

using Engine = BatchEngine<tc::DiscreteContactManager>;
using SweepEngine = BatchEngine<tc::ContinuousContactManager>;

constexpr const char* CONTACT_TEST_EACH_DOC =
    "Check M discrete configurations of the same scene in one call.\n\n"
    "For configuration m, a clone sets the K objects in `ids` to `transforms[m]` and runs\n"
    "`contactTest`. Other objects keep their poses. The original manager stays unchanged.\n"
    "Only the supplied poses are checked. For swept motion between samples, use\n"
    "`checkTrajectory` with a continuous manager.\n\n"
    "Slot 0 holds the link whose name sorts first. Swapping the slots also reverses the\n"
    "normal. Within a configuration, rows sort by link names, shape and subshape IDs, then\n"
    "distance (NaN last). Ties keep the manager's order. With `ALL`, the Bullet and Coal\n"
    "tests give identical rows across thread counts. FCL clones can differ slightly in\n"
    "distance, points and normals, so close distances can change the order within a pair.\n"
    "With `FIRST`, the broad phase determines which contact is reported.\n\n"
    "Workers claim chunks of `ContactTestEach.chunk` configurations on a shared pool.\n"
    "With one thread or fewer than `ContactTestEach.inline_below` configurations, the\n"
    "caller runs the batch inline. The GIL is released from cloning through the final\n"
    "copy. A Python validator reacquires it for each callback. To reuse clones and\n"
    "buffers between calls, keep a `ContactTestEach` handle.\n\n"
    "Args:\n"
    "    ids: K object ids (LinkId or str). A populated manager skips unknown ids. An empty\n"
    "        manager requires no ids and returns empty contacts with M + 1 zero offsets.\n"
    "    transforms: (M, K, 4, 4) float64 world poses, translation in m; [m, k] is ids[k]'s pose\n"
    "        in configuration m.\n"
    "    request: The ContactRequest of every query.\n"
    "    threads: Maximum parallelism, 1 to 1024 (default 1). The pool size and number of\n"
    "        chunks also bound how many workers can run concurrently.\n"
    "    full: Include all fields. By default `transform`, `cc_time`, `cc_type` and\n"
    "        `cc_transform` have zero rows.\n\n"
    "Returns:\n"
    "    A `ContactArrays` and an int64 array of M + 1 offsets starting at zero. Slice\n"
    "    `arrays.distance[offsets[m]:offsets[m + 1]]` for configuration m. Equal adjacent\n"
    "    offsets mean no contacts were reported. The link table spans the whole batch.\n\n"
    "Raises:\n"
    "    TransformCountMismatchError: len(ids) is not transforms.shape[1].\n"
    "    NotRotationError: transforms[m, k] is not a rigid transform (named in the message).\n"
    "    UnregisteredCollisionObjectError: ids supplied to an empty manager.\n"
    "    ThreadCountError: threads outside 1 to 1024.";

constexpr const char* SWEEP_TEST_EACH_DOC =
    "Check M independent sweeps of K collision objects in input order.\n\n"
    "Sweep m sets the objects to starts[m] and ends[m] with the two-pose overload of\n"
    "setCollisionObjectsTransform and calls contactTest once. No sweep joins adjacent rows.\n"
    "The manager stays unchanged. Workers use private clones and the same dynamic scheduling\n"
    "as DiscreteContactManager.contactTest_each. Keep the manager and inputs unchanged until\n"
    "the call returns. The GIL is released for the batch, except for Python callbacks.\n\n"
    "Args:\n"
    "    ids: K moving object IDs (LinkId or str), in column order. An empty manager requires\n"
    "        no ids and returns empty contacts with M + 1 zero offsets.\n"
    "    starts: (M, K, 4, 4) float64 start poses in the world frame, translation in metres.\n"
    "    ends: (M, K, 4, 4) float64 end poses in the same frame and order.\n"
    "    request: ContactRequest used for every sweep.\n"
    "    threads: Maximum workers, 1 to 1024. Defaults to 1. Small batches run inline.\n\n"
    "Returns:\n"
    "    (arrays, offsets) with all ContactArrays fields and (M + 1,) int64 offsets. Sweep m\n"
    "    occupies rows offsets[m]:offsets[m + 1]. Each pair is ordered by link name, including\n"
    "    both slots of transform, cc_time, cc_type and cc_transform. The normal points from\n"
    "    slot 0 to slot 1. A free sweep repeats the preceding offset.\n\n"
    "Raises:\n"
    "    TransformCountMismatchError: The sweep counts differ or either width differs from len(ids).\n"
    "    NotRotationError: A start or end pose is invalid. The message names its indices.\n"
    "    UnregisteredCollisionObjectError: ids supplied to an empty manager.\n"
    "    ThreadCountError: threads outside 1 to 1024.";

constexpr const char* CONTACT_TEST_EACH_CLASS_DOC =
    "contactTest_each with its worker pool and manager clones kept between calls.\n\n"
    "Bound to one DiscreteContactManager, which it keeps alive. Owns a pool of `threads` worker\n"
    "threads (started by the first run() that needs it), one clone of the manager per worker a\n"
    "run() could give work to (built by the calling thread before the workers start), and each\n"
    "worker's buffers.\n"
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
