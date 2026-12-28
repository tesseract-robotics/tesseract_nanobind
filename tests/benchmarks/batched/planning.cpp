// Time one wave of independent, prebuilt task graphs on the same executor Python uses.
// The input programs, task nodes and data storage have already been constructed in both paths.
#include "timing.h"

#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/vector.h>
#include <tesseract/task_composer/task_composer_context.h>
#include <tesseract/task_composer/task_composer_executor.h>
#include <tesseract/task_composer/task_composer_future.h>
#include <tesseract/task_composer/task_composer_node.h>
#include <stdexcept>

namespace tc = tesseract::task_composer;

namespace
{
using Contexts = std::vector<std::shared_ptr<tc::TaskComposerContext>>;
using Tasks = std::vector<const tc::TaskComposerNode*>;

nb::tuple execute(tc::TaskComposerExecutor& executor, const Tasks& tasks, const Contexts& contexts)
{
    if (tasks.empty() || tasks.size() != contexts.size() ||
        tasks.size() > static_cast<std::size_t>(executor.getWorkerCount()))
        throw std::invalid_argument("Expected one context per task and at most one task per worker");

    std::int64_t elapsed;
    {
        nb::gil_scoped_release release;
        const auto start = Clock::now();
        std::vector<std::unique_ptr<tc::TaskComposerFuture>> runs;
        runs.reserve(tasks.size());
        try
        {
            for (std::size_t i = 0; i < tasks.size(); ++i)
                runs.push_back(executor.run(*tasks[i], contexts[i]));
        }
        catch (...)
        {
            // Submitted tasks borrow their nodes until they finish, even if a later launch fails.
            for (const auto& run : runs)
                run->wait();
            throw;
        }
        for (const auto& run : runs)
            run->wait();
        elapsed = elapsed_ns(start);
    }
    return nb::make_tuple(elapsed, contexts);
}
}  // namespace

void bind_planning(nb::module_& m)
{
    m.def("execute", &execute);
}
