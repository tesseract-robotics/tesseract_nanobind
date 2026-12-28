#pragma once

#include <nanobind/nanobind.h>
#include <chrono>
#include <cstdint>

namespace nb = nanobind;
using Clock = std::chrono::steady_clock;

inline std::int64_t elapsed_ns(Clock::time_point start)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count();
}

// The kernel must return a materialized value. No lazy Eigen expressions cross the clock.
template <class Kernel>
nb::tuple time_native(Kernel kernel)
{
    const auto start = Clock::now();
    auto result = kernel();
    const auto ns = elapsed_ns(start);
    return nb::make_tuple(ns, std::move(result));
}
