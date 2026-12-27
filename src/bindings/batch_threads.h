#pragma once

#include "tesseract_nb.h"

#include <algorithm>
#include <functional>
#include <future>
#include <thread>
#include <vector>

#if defined(__linux__)
#include <sched.h>
#endif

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

// Aim for about 100 us of work per worker before paying for thread startup. Typical rows
// take roughly 0.4 us for FK, 13 ns for composition and 1-2 ns for a vector norm. Round to
// powers of two. These are scheduling thresholds, independent of validation and results.
constexpr std::size_t KINEMATICS_ROWS_PER_WORKER = 256;
constexpr std::size_t TRANSFORM_ROWS_PER_WORKER = 8192;
constexpr std::size_t VECTOR_ROWS_PER_WORKER = 65536;

// Each worker owns a contiguous range and any scratch it needs. Keep the first range on
// the caller. Joining in input order reports the first failing range, and futures from
// launch::async join on destruction even during unwinding. Workers never touch Python.
inline void parallel_ranges(std::size_t count, std::size_t limit,
                            const std::function<void(std::size_t, std::size_t)>& run) {
    const std::size_t cpus = usable_cpus();
    const std::size_t lanes = cpus == 0 ? limit : (std::min)(limit, cpus);
    const std::size_t width = count / lanes;
    const std::size_t extra = count % lanes;
    const auto boundary = [=](std::size_t i) { return i * width + (std::min)(i, extra); };
    std::vector<std::future<void>> tasks;
    tasks.reserve(lanes - 1);
    for (std::size_t i = 1; i < lanes; ++i)
        tasks.push_back(std::async(std::launch::async, std::cref(run), boundary(i), boundary(i + 1)));
    run(0, boundary(1));
    for (auto& task : tasks) task.get();
}

template <class Run>
void ranges(std::size_t count, std::size_t limit, std::size_t rows_per_worker, const Run& run) {
    if (limit == 1 || count < 2 * rows_per_worker)
        run(0, count);
    else
        parallel_ranges(count, (std::min)(limit, count / rows_per_worker), run);
}

template <class Run>
void rows(std::size_t count, std::size_t limit, std::size_t rows_per_worker, const Run& run) {
    ranges(count, limit, rows_per_worker, [&](std::size_t begin, std::size_t end) {
        for (std::size_t i = begin; i < end; ++i) run(i);
    });
}

}  // namespace batch
