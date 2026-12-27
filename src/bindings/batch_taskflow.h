#pragma once

// The one-shot executor lives in _common. Only this module builds the pool and
// submits graphs to it, including graphs built by the collision extension.
#include "batch_threads.h"

#include <taskflow/taskflow.hpp>

#include <exception>
#include <mutex>
#include <vector>

#if !defined(_WIN32)
#include <unistd.h>
#endif

namespace batch {

// One pool per process, created at the first parallel call. As for contactTest_each,
// never join a parent's threads in a forked child. The inherited pool has no workers
// there and cannot be destroyed. Windows has no fork.
inline tf::Executor& taskflow_executor() {
    static std::mutex mutex;
    static tf::Executor* executor = nullptr;
    const std::scoped_lock lock(mutex);
#if !defined(_WIN32)
    static pid_t owner = 0;
    if (owner != getpid()) {
        executor = nullptr;
        owner = getpid();
    }
#endif
    if (!executor) executor = new tf::Executor((std::max)(usable_cpus(), std::size_t{ 1 }));
    return *executor;
}

// A Python contact validator may enter another batch from a worker of this very
// pool. Keep that worker available to its child graph, even if all workers nest.
inline void run_and_wait(tf::Executor& executor, tf::Taskflow& graph) {
    if (executor.this_worker_id() >= 0)
        executor.corun(graph);
    else
        executor.run(graph).get();
}

inline void parallel_ranges(std::size_t count, std::size_t limit, const Range& run) {
    tf::Executor& executor = taskflow_executor();
    const std::size_t lanes = (std::min)(limit, executor.num_workers());
    if (lanes == 1) return run(0, count);
    const std::size_t width = count / lanes;
    const std::size_t extra = count % lanes;
    const auto boundary = [=](std::size_t i) { return i * width + (std::min)(i, extra); };

    // Let every range finish, even if a later range fails first. Each task owns its
    // output rows, scratch and exception slot. The joined graph is the read barrier.
    std::vector<std::exception_ptr> errors(lanes);
    tf::Taskflow graph;
    for (std::size_t i = 0; i < lanes; ++i) {
        graph.emplace([&, i] {
            try {
                run(boundary(i), boundary(i + 1));
            } catch (...) {
                errors[i] = std::current_exception();
            }
        });
    }
    run_and_wait(executor, graph);
    for (const auto& error : errors)
        if (error) std::rethrow_exception(error);
}

inline void bind_batch_executor(nb::module_& common) {
    static const Executor executor{ [](tf::Taskflow& graph) { run_and_wait(taskflow_executor(), graph); },
                                    parallel_ranges };
    common.attr("_batch_executor") = nb::capsule(&executor, EXECUTOR_NAME);
    import_executor(common);
}

}  // namespace batch
