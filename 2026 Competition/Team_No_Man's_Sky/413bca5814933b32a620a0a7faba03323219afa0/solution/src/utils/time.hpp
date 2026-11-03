#pragma once

#include <chrono>
#include <iostream>

namespace straple {

using TimePoint = std::chrono::steady_clock::time_point;
using Milliseconds = std::chrono::milliseconds;
using Nanoseconds = std::chrono::nanoseconds;

TimePoint get_now();

class Timer {
    TimePoint start;

public:
    Timer();

    [[nodiscard]] uint64_t get_ms() const;

    [[nodiscard]] uint64_t get_ns() const;

    void reset();
};

}
