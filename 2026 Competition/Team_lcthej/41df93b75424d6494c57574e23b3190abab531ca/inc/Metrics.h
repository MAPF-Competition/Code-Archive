#pragma once

#include "ActionModel.h"
#include "Plan.h"
#include "SharedEnv.h"

#include <chrono>
#include <string>
#include <vector>

namespace lorr_metrics {

// Lightweight JSONL metrics for local experiment diagnostics.
// Metrics are completely disabled unless LORR_METRICS_ENABLE is truthy.
bool enabled();
int interval();

class ScopedTimer
{
public:
    ScopedTimer();
    long long elapsed_us() const;
private:
    std::chrono::steady_clock::time_point start_;
};

void record_runtime(const char* component,
                    const char* event,
                    const SharedEnvironment* env,
                    long long elapsed_us,
                    bool used_default,
                    bool used_sillm,
                    bool used_sota,
                    bool fallback_to_default);

void record_schedule(const char* component,
                     const char* event,
                     const SharedEnvironment* env,
                     const std::vector<int>& proposed_schedule);

void record_plan(const char* component,
                 const char* event,
                 const SharedEnvironment* env,
                 const Plan& plan);

void record_process_new_plan(const char* component,
                             const char* event,
                             const SharedEnvironment* env,
                             const Plan& plan,
                             const std::vector<std::vector<Action>>& staged_actions,
                             std::size_t predicted_state_count);

void record_commands(const char* component,
                     const char* event,
                     const SharedEnvironment* env,
                     const std::vector<ExecutionCommand>& commands);

void record_fallback(const char* component,
                     const char* from,
                     const char* to,
                     const SharedEnvironment* env);

} // namespace lorr_metrics
