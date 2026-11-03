#pragma once
// Bridge from gg_solver's Lacam MapWeights candidates to the PRODUCTION
// StaticGuide consumer. Candidates are written as LORRW001 base-flow
// artifacts -- the exact format load_artifact() accepts behind
// LORR_STATIC_GUIDE=on + LORR_STATIC_GUIDE_FILE -- so every fitness run
// exercises the same composite read (live + lambda*base/100) that a per-map
// pin would ship. MapWeights cost 1 is the neutral traversal cost, so base
// counts are (w - 1): a uniform candidate is an all-zero field and behaves
// OFF-identically under the composite read.

#include <string>
#include <vector>

#include "SharedEnv.h"
#include "map_weights.h"
#include "static_guidance.h"

namespace LorrGgSolver {

inline std::vector<DefaultPlanner::Int4> weights_to_base_field(
        const DPFork::Lacam::MapWeights& weights, int cells) {
    std::vector<DefaultPlanner::Int4> field(
        static_cast<std::size_t>(cells > 0 ? cells : 0),
        DefaultPlanner::Int4{{0, 0, 0, 0}});
    for (int cell = 0; cell < cells; ++cell) {
        for (int dir = 0; dir < 4; ++dir) {
            const int w = weights.move(cell, dir);
            field[static_cast<std::size_t>(cell)].d[dir] = w > 1 ? w - 1 : 0;
        }
    }
    return field;
}

inline DPFork::StaticGuide::SaveResult save_static_candidate(
        const std::string& path, int rows, int cols,
        const std::vector<DefaultPlanner::Int4>& field) {
    // save_artifact only reads rows/cols/map.size() from the environment, so
    // a minimal stub keeps the tool off the framework's runtime state.
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.map.assign(
        static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols), 0);
    return DPFork::StaticGuide::save_artifact(path, env, field, 0u);
}

// Fail-closed engagement receipt: a candidate whose artifact the production
// loader did not accept must never be scored (planner.cpp prints exactly
// "[GUIDE_BAKE] load=ok bucket=N" on a successful load).
inline bool log_reports_guide_load_ok(const std::string& log_text) {
    return log_text.find("[GUIDE_BAKE] load=ok") != std::string::npos;
}

}  // namespace LorrGgSolver
