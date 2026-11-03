#pragma once

#include <cstring>

namespace DPFork::ExecutorStageRuntime {

inline constexpr char kEnvironmentVariable[] = "LORR_EXEC";

inline bool enabled_from_value(const char* value) {
    return value != nullptr && std::strcmp(value, "stage") == 0;
}

inline bool should_use_stage_kernel(bool enabled, int stage_trace_level) {
    return enabled && stage_trace_level == 0;
}

}  // namespace DPFork::ExecutorStageRuntime
