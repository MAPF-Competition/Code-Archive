#pragma once

#include "RuntimeConfig.h"
#include "SharedEnv.h"

#include <cstdlib>

namespace optsvr {

inline int random_lane_degree(const SharedEnvironment* env, int loc) {
    if (env == nullptr || loc < 0 || loc >= static_cast<int>(env->map.size()) ||
        env->map[loc] != 0) return 0;
    const int r = loc / env->cols;
    const int c = loc % env->cols;
    int degree = 0;
    if (r > 0 && env->map[loc - env->cols] == 0) degree++;
    if (r + 1 < env->rows && env->map[loc + env->cols] == 0) degree++;
    if (c > 0 && env->map[loc - 1] == 0) degree++;
    if (c + 1 < env->cols && env->map[loc + 1] == 0) degree++;
    return degree;
}

// Whether an edge follows the configured alternating direction. Edges touching
// obstacle/boundary-adjacent cells are neutral so soft lanes do not penalize
// necessary detours and hard lanes keep the obstacle map strongly connected.
inline bool random_lane_move_preferred(const SharedEnvironment* env, int from, int to) {
    if (env == nullptr || from < 0 || to < 0 ||
        from >= static_cast<int>(env->map.size()) ||
        to >= static_cast<int>(env->map.size()) ||
        env->map[from] != 0 || env->map[to] != 0) return false;

    const int fr = from / env->cols;
    const int fc = from % env->cols;
    const int tr = to / env->cols;
    const int tc = to % env->cols;
    if (std::abs(fr - tr) + std::abs(fc - tc) != 1) return false;

    if (random_lane_degree(env, from) < 4 || random_lane_degree(env, to) < 4) {
        return true;
    }
    const int axis_mode = cfg().random_lane_axis_mode;
    if (fr == tr) {
        if (axis_mode == 2) return true;
        const bool east = (fr % 2 == 0) == cfg().random_lane_row_even_east;
        return east ? (tc > fc) : (tc < fc);
    }
    if (axis_mode == 1) return true;
    const bool north = (fc % 2 == 0) == cfg().random_lane_col_even_north;
    return north ? (tr < fr) : (tr > fr);
}

// Alternating one-way grid in open areas. When hard mode is disabled all valid
// moves remain available; random_lane_move_preferred can still guide soft cost.
inline bool random_lane_move_allowed(const SharedEnvironment* env, int from, int to) {
    if (!cfg().random_lane_hard_enabled) return true;
    return random_lane_move_preferred(env, from, to);
}

} // namespace optsvr
