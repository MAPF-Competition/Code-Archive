#pragma once
// [STALL] DEV-only diagnostic. Identifies, within a sampled tick window, the
// agents that are STALLING (cell unchanged for >= kStallMin consecutive ticks)
// and WHERE, read from the EXACT live positions (env->curr_states) — NOT from
// actualPaths reconstruction (which carries a known convention bug). Pure read +
// stderr; gated by LORR_STALL_WIN="lo:hi" (default OFF => prod/eval inert).
//
//   [STALL]    t=<tick> a=<id> loc=(x,y) cell=<c> stuck=<ticks> door=<0|1>
//              goal=(gx,gy)        goal=(-1,-1) => unassigned (cap/idle) stall
//   [STALLTOP] window=lo:hi, then the hottest stall cells with a door flag —
//              answers "do stalls concentrate at the 1-wide doors?".
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <utility>
#include <vector>

#include "SharedEnv.h"

namespace DPFork {
namespace StallProbe {

// Parse LORR_STALL_WIN once. Returns true (and lo/hi) when the probe is enabled.
inline bool window(int& lo, int& hi) {
    static int s_lo = -1, s_hi = -1, s_parsed = 0;
    if (!s_parsed) {
        s_parsed = 1;
        if (const char* e = std::getenv("LORR_STALL_WIN")) {
            int a = 0, b = 0;
            if (std::sscanf(e, "%d:%d", &a, &b) == 2 && b >= a) { s_lo = a; s_hi = b; }
        }
    }
    lo = s_lo;
    hi = s_hi;
    return s_lo >= 0;
}

// LORR_FLEET_DUMP=1 (default OFF, prod-inert): inside the stall window, ALSO
// emit a [FLEET] line for EVERY agent each tick (not just the stalled ones), so
// the full fleet can be visualized. Positions come from env->curr_states (exact
// live pose), so there is no actualPaths decode ambiguity. Parsed once.
inline bool fleet_enabled() {
    static int s_on = -1;
    if (s_on < 0) {
        const char* e = std::getenv("LORR_FLEET_DUMP");
        s_on = (e != nullptr && (e[0] == '1' || e[0] == 'o' || e[0] == 'O')) ? 1 : 0;
    }
    return s_on == 1;
}

// A passable cell pinched by obstacles on either opposite axis = a 1-wide
// chokepoint (the "door" the room-bottleneck hypothesis points at).
inline bool is_door(const SharedEnvironment* env, int loc) {
    const int n = static_cast<int>(env->map.size());
    const int cols = env->cols;
    if (loc < 0 || loc >= n || env->map[loc] != 0) return false;
    auto wall = [&](int c) { return c < 0 || c >= n || env->map[c] != 0; };
    return (wall(loc - 1) && wall(loc + 1)) || (wall(loc - cols) && wall(loc + cols));
}

// Called once per real tick from plan(). Tracks per-agent same-cell streaks
// across all ticks (so the streak is accurate at window entry) and logs only
// inside [lo, hi].
inline void tick(SharedEnvironment* env) {
    int lo, hi;
    if (!window(lo, hi)) return;

    const int n = env->num_of_agents;
    static std::vector<int> last_loc, streak;
    static std::map<int, long long> cell_stall_ticks;  // loc -> stalled agent-ticks
    if (static_cast<int>(last_loc.size()) != n) {
        last_loc.assign(n, -1);
        streak.assign(n, 0);
    }

    // The REAL simulator tick: env->curr_timestep is reset to 0 by the planner's
    // own rollout bookkeeping at plan() entry, so it is NOT the window key; the
    // framework tick is system_timestep (the same field plan() uses for prof_tick).
    const int t = env->system_timestep;
    const int kStallMin = 5;  // >= 5 consecutive same-cell ticks counts as stalled
    const bool in_win = (t >= lo && t <= hi);
    // Per-tick activity aggregate (the "what is the fleet DOING this tick?" view).
    int moving = 0, waiting = 0, stalled = 0, assigned = 0;
    const bool dump_fleet = fleet_enabled();  // LORR_FLEET_DUMP=1: emit ALL agents
    for (int i = 0; i < n; i++) {
        const int loc = env->curr_states[i].location;
        const bool moved = (loc != last_loc[i]);
        streak[i] = moved ? 0 : streak[i] + 1;
        last_loc[i] = loc;

        if (!in_win) continue;
        const bool is_assigned = !env->goal_locations[i].empty();
        if (is_assigned) ++assigned;
        if (moved) ++moving; else ++waiting;
        if (streak[i] >= kStallMin) ++stalled;

        // [FLEET] full per-agent snapshot (every agent in the window) for
        // congestion + scheduler/executor visualization (tools/congest_viz.py).
        // moved = executor GO/STOP this tick; assigned + goal = scheduler state
        // (the agent's current task target cell, -1 when cap-idle/unassigned).
        if (dump_fleet && loc >= 0) {
            const int fgoal = env->goal_locations[i].empty()
                                  ? -1
                                  : env->goal_locations[i].front().first;
            std::fprintf(stderr,
                         "[FLEET] t=%d a=%d x=%d y=%d moved=%d assigned=%d stuck=%d gx=%d gy=%d\n",
                         t, i, loc % env->cols, loc / env->cols,
                         moved ? 1 : 0, is_assigned ? 1 : 0, streak[i],
                         fgoal < 0 ? -1 : fgoal % env->cols,
                         fgoal < 0 ? -1 : fgoal / env->cols);
        }

        if (streak[i] < kStallMin || loc < 0) continue;

        const int x = loc % env->cols, y = loc / env->cols;
        const int goal = env->goal_locations[i].empty()
                             ? -1
                             : env->goal_locations[i].front().first;
        const int gx = goal < 0 ? -1 : goal % env->cols;
        const int gy = goal < 0 ? -1 : goal / env->cols;
        std::fprintf(stderr,
                     "[STALL] t=%d a=%d loc=(%d,%d) cell=%d stuck=%d door=%d goal=(%d,%d)\n",
                     t, i, x, y, loc, streak[i], is_door(env, loc) ? 1 : 0, gx, gy);
        cell_stall_ticks[loc] += 1;
    }

    if (in_win) {
        std::fprintf(stderr,
                     "[TICKACT] t=%d agents=%d moving=%d waiting=%d stalled=%d assigned=%d unassigned=%d\n",
                     t, n, moving, waiting, stalled, assigned, n - assigned);
    }

    if (t == hi) {
        std::vector<std::pair<long long, int>> v;
        v.reserve(cell_stall_ticks.size());
        for (const auto& kv : cell_stall_ticks) v.emplace_back(kv.second, kv.first);
        std::sort(v.rbegin(), v.rend());
        std::fprintf(stderr,
                     "[STALLTOP] window=%d:%d hottest stall cells (cell stall_ticks door xy):\n",
                     lo, hi);
        for (int k = 0; k < static_cast<int>(v.size()) && k < 20; k++) {
            const int loc = v[k].second;
            std::fprintf(stderr, "[STALLTOP] cell=%d stall_ticks=%lld door=%d xy=(%d,%d)\n",
                         loc, v[k].first, is_door(env, loc) ? 1 : 0,
                         loc % env->cols, loc / env->cols);
        }
    }
}

}  // namespace StallProbe
}  // namespace DPFork
