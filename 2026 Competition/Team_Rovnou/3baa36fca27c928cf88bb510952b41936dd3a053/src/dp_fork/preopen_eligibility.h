#pragma once
// ============================================================================
// PRE-OPEN REMATCH ELIGIBILITY (docs S0b PREOPEN_REMATCH_SPEC.md §6)
//
// `preopen_eligible(env)` is the small, testable free function that decides
// whether the map is a valid target for the maze pre-open errand rematch.
// It is checked together with the (default-OFF) PreopenRematchGate::enabled(env)
// at the sanctioned insertion point (src/TaskScheduler.cpp:228):
//
//     if (PreopenRematchGate::enabled(env) && preopen_eligible(env)) {
//         g_preopen_rematch.rematch(env, sched, endtime);   // atomic
//         return;
//     }
//
// It is placed in the GLOBAL namespace so the unqualified call above resolves
// from refine_assignments (which lives in the global namespace).
//
// Maze/room retain their original size ceiling. The explicit default-OFF
// experiment additionally admits random, fulfill, and boston so those maps can
// use this exact same refine-stage implementation. Iron/orz remain excluded.
// Every admitted map is below 250000 cells, keeping the exact BFS regime.
// The CUSTOM-route requirement is already guaranteed because refine_assignments
// only runs on the CUSTOM path.
// ============================================================================

#include <cstddef>
#include <cstring>

#include "map_config.h"  // DPFork::has_maze_wall_signature / has_room_wall_signature
                         // (+ SharedEnvironment via SharedEnv.h)

// SPEC §6 ceilings.
inline constexpr int kPreopenAgentCeiling = 512;
inline constexpr std::size_t kPreopenExactCellCeiling = 250000;

inline bool preopen_explicit_parallel_target(const SharedEnvironment* env) {
    const DPFork::MapConfig config = DPFork::identify_map(env);
    if (config.name == nullptr) return false;
    return std::strcmp(config.name, "random") == 0 ||
           std::strcmp(config.name, "fulfill") == 0 ||
           std::strcmp(config.name, "boston") == 0;
}

inline bool preopen_eligible(const SharedEnvironment* env) {
    if (env == nullptr) return false;
    const bool bounded_maze_or_room =
        (DPFork::has_maze_wall_signature(env) ||
         DPFork::has_room_wall_signature(env)) &&
        env->num_of_agents <= kPreopenAgentCeiling;
    return env->map.size() <= kPreopenExactCellCeiling &&
           (bounded_maze_or_room || preopen_explicit_parallel_target(env));
}
