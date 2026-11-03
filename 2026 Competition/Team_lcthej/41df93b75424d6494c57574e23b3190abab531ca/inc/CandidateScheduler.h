#pragma once

#include "CandidateConfig.h"
#include "SharedEnv.h"

#include <string>
#include <vector>

namespace lorr_candidate {

struct SchedulerFastV1Result {
    bool used_candidate = false;
    bool fallback = true;
    std::string reason;
    int agents_considered = 0;
    int tasks_considered = 0;
    int preserved_assignments = 0;
    int assignments_added = 0;
    int tasks_evaluated = 0;
    bool swap_enabled = false;
    bool swap_applied = false;
    bool hit_time_guard = false;
};

bool scheduler_fast_v1_plan(const CandidateConfig& config,
                            int time_limit_ms,
                            SharedEnvironment* env,
                            const std::vector<int>& fallback_schedule,
                            std::vector<int>& proposed_schedule,
                            SchedulerFastV1Result* result = nullptr) noexcept;

bool scheduler_schedule_is_valid(const SharedEnvironment* env,
                                 const std::vector<int>& proposed_schedule,
                                 std::string* reason = nullptr) noexcept;

} // namespace lorr_candidate
