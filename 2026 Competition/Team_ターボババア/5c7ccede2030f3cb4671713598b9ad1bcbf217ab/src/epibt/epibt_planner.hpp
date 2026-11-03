#pragma once

// 2026 start-kit hook for the vendored EPIBT (NMS 2024) planner.
// See src/epibt/LICENSE (MIT, Copyright (c) 2024 No Man's Sky).

#include <Plan.h>
#include <SharedEnv.h>

namespace epibt {

    // Decides once per run whether EPIBT handles this map. True for the 2026
    // maze / random / room / warehouse families (by map_name substring, with a
    // rows/cols fallback); false for city / game / iron and anything unknown,
    // which stay on the existing fallback planner.
    bool is_epibt_map(const SharedEnvironment *env);

    // Preprocessing: builds map/graph/guidance/heuristic-matrix/operations.
    void initialize(SharedEnvironment *env, int preprocess_time_limit);

    // One planning episode: runs the PIBTS portfolio until
    // plan_start_time + (time_limit - 50) ms and emits
    // min(5, min_planner_communication_time / (action_time * max_counter) + 1)
    // actions per agent into plan.actions.
    void plan(SharedEnvironment *env, int time_limit, Plan &plan);

}// namespace epibt
