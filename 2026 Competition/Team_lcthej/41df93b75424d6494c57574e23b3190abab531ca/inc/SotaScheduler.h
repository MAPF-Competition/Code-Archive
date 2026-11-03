#pragma once

#include "SharedEnv.h"
#include "SotaContext.h"

#include <vector>

namespace sota {

enum class SchedulerAssignmentMode {
    None,
    SmallMatching,
    MediumSpatialBuckets,
    LargeRegionLocal,
    TimeGuardOnly,
    FallbackOnly
};

const char* scheduler_assignment_mode_name(SchedulerAssignmentMode mode);

struct SchedulerRunSummary {
    SchedulerAssignmentMode mode = SchedulerAssignmentMode::None;
    int agents_considered = 0;
    int tasks_considered = 0;
    int assignments_preserved = 0;
    int assignments_added = 0;
    int invalid_inputs_removed = 0;
    bool used_context_distance = false;
    bool hit_time_guard = false;
};

class SotaScheduler {
public:
    bool initialize(int preprocess_time_limit, SharedEnvironment* env) noexcept;
    bool plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env) noexcept;
    void observe_schedule(const std::vector<int>& proposed_schedule, SharedEnvironment* env) noexcept;
    const SchedulerRunSummary& last_run_summary() const noexcept { return last_run_; }
private:
    SchedulerRunSummary last_run_;
};

} // namespace sota
