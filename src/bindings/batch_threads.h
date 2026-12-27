#pragma once

#include "tesseract_nb.h"

#include <algorithm>
#include <functional>
#include <thread>

#if defined(__linux__)
#include <sched.h>
#endif

namespace tf {
class Taskflow;
}

namespace batch {

// Bound typos before constructing a pool. This is the existing contact manager limit.
constexpr long THREADS_MAX = 1024;

// Called with the GIL held. Use the same Python exception across extension modules, where
// the C++ exception translators are separate (see raise_not_rotation in transform_stack.h).
inline std::size_t checked_threads(long threads, const char* name) {
    if (threads < 1 || threads > THREADS_MAX) {
        const nb::object type = nb::module_::import_("tesseract_robotics.collision").attr("ThreadCountError");
        PyErr_Format(type.ptr(), "%s: threads must be 1 to %ld, got %ld", name, THREADS_MAX, threads);
        throw nb::python_error();
    }
    return static_cast<std::size_t>(threads);
}

// A Linux cpuset can restrict this process to a subset of the machine's CPUs.
inline std::size_t usable_cpus() {
#if defined(__linux__)
    cpu_set_t set;
    CPU_ZERO(&set);
    if (sched_getaffinity(0, sizeof(set), &set) == 0) return static_cast<std::size_t>(CPU_COUNT(&set));
#endif
    return std::thread::hardware_concurrency();
}

// Aim for about 100 us of work per worker before waking the pool. Typical rows
// take roughly 0.4 us for FK, 13 ns for composition and 1-2 ns for a vector norm. Round to
// powers of two. These are scheduling thresholds, independent of validation and results.
constexpr std::size_t KINEMATICS_ROWS_PER_WORKER = 256;
constexpr std::size_t TRANSFORM_ROWS_PER_WORKER = 8192;
constexpr std::size_t VECTOR_ROWS_PER_WORKER = 65536;

// The extensions are separate shared libraries. A header-local pool would give each
// DLL its own workers. _common publishes these two blocking operations once, without
// starting threads. Each module resolves the named capsule at import, under the GIL.
using Range = std::function<void(std::size_t, std::size_t)>;
struct Executor {
    void (*run)(tf::Taskflow&);
    void (*parallel_ranges)(std::size_t, std::size_t, const Range&);
};
constexpr const char* EXECUTOR_NAME = "tesseract_robotics.common._common._batch_executor";

// Keep the pointer local to each extension, like nanobind's singleton cache. GCC can
// coalesce an inline function's static initialization guard across ELF modules while
// keeping the guarded pointer local. The second module then skips initialization.
NB_HIDDEN inline const Executor* imported_executor = nullptr;

NB_HIDDEN inline void import_executor(nb::handle common) {
    const nb::object capsule = common.attr("_batch_executor");
    void* ptr = PyCapsule_GetPointer(capsule.ptr(), EXECUTOR_NAME);
    if (!ptr) throw nb::python_error();
    imported_executor = static_cast<const Executor*>(ptr);
}

NB_HIDDEN inline const Executor& shared_executor() {
    if (!imported_executor) throw std::logic_error("batch executor not registered at module import");
    return *imported_executor;
}

template <class Run>
void ranges(std::size_t count, std::size_t limit, std::size_t rows_per_worker, const Run& run) {
    if (limit == 1 || count < 2 * rows_per_worker)
        run(0, count);
    else
        shared_executor().parallel_ranges(count, (std::min)(limit, count / rows_per_worker), run);
}

template <class Run>
void rows(std::size_t count, std::size_t limit, std::size_t rows_per_worker, const Run& run) {
    ranges(count, limit, rows_per_worker, [&](std::size_t begin, std::size_t end) {
        for (std::size_t i = begin; i < end; ++i) run(i);
    });
}

}  // namespace batch
