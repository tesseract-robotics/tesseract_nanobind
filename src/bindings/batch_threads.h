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

// Linux affinity includes cpusets but not CPU time quotas such as cgroup cpu.max.
inline std::size_t usable_cpus() {
#if defined(__linux__)
    cpu_set_t set;
    CPU_ZERO(&set);
    if (sched_getaffinity(0, sizeof(set), &set) == 0) return static_cast<std::size_t>(CPU_COUNT(&set));
#endif
    return std::thread::hardware_concurrency();
}

// Resolve None at call time, before releasing the GIL. The extension modules have
// separate C++ exception translators, so raise the same Python error in each.
inline std::size_t checked_threads(std::optional<long> threads, const char* name) {
    if (!threads) {
        const auto available = usable_cpus();
        if (available) return (std::min)(available, static_cast<std::size_t>(THREADS_MAX));
    } else if (*threads >= 1 && *threads <= THREADS_MAX) {
        return static_cast<std::size_t>(*threads);
    }

    const nb::object type = nb::module_::import_("tesseract_robotics.collision").attr("ThreadCountError");
    if (threads)
        PyErr_Format(type.ptr(), "%s: threads must be 1 to %ld, got %ld", name, THREADS_MAX, *threads);
    else
        PyErr_Format(type.ptr(), "%s: the usable CPU count is unknown; pass threads", name);
    throw nb::python_error();
}

// Wake the pool at roughly 200 us of serial work (FK ~0.4 us per row, composition
// ~13 ns, vector norm ~1-2 ns). Once awake, the whole pool can take part.
constexpr std::size_t KINEMATICS_PARALLEL_ROWS = 512;
constexpr std::size_t TRANSFORM_PARALLEL_ROWS = 16384;
constexpr std::size_t VECTOR_PARALLEL_ROWS = 131072;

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
void ranges(std::size_t count, std::size_t limit, std::size_t parallel_rows, const Run& run) {
    if (limit == 1 || count < parallel_rows)
        run(0, count);
    else
        shared_executor().parallel_ranges(count, (std::min)(limit, count), run);
}

template <class Run>
void rows(std::size_t count, std::size_t limit, std::size_t parallel_rows, const Run& run) {
    ranges(count, limit, parallel_rows, [&](std::size_t begin, std::size_t end) {
        for (std::size_t i = begin; i < end; ++i) run(i);
    });
}

}  // namespace batch
