#pragma once
// ============================================================================
// src/dp_fork/winner_gate.h -- the production gate for the ARCHITECTURE-B winner
// LNS (winner_lns.h). LORR_WLNS, default OFF. UNLIKE the lns_gate (EPIBT init +
// windowed-cost-to-go WindowedLns = -65% on warehouse), this gate is fully
// self-contained and flow-INDEPENDENT: it plans complete space-time paths to the
// goal with soft collisions + sum-of-path-cost, exactly the winners' core. It is
// meant to be measured with LORR_FW=off (the frank_wolfe budget is instead spent
// on this anytime LNS) AND against LORR_FW=on, to settle whether a real winner-
// style LNS can match/beat our flow engine.
//
// Emission: the LNS produces collision-MINIMISED (soft) paths. We commit only
// the leading num_steps; for each committed step we verify the joint config is
// vertex/swap collision-free and emit actions up to the first colliding step
// (the rest wait), so the framework only ever receives legal moves.
// ============================================================================

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "async_refine.h"
#include "SharedEnv.h"
#include "TrajLNS.h"
#include "coop_lns.h"
#include "delay_state.h"
#include "epibt_core.h"
#include "lacam_prod.h"
#include "lacam_search.h"
#include "lacam_state.h"
#include "lane_field.h"
#include "map_weights.h"
#include "parallel_lns.h"
#include "pibt.h"
#include "weighted_dist.h"
#include "winner_lns.h"

namespace DPFork {
namespace WGate {

namespace L = ::DPFork::Lacam;

inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_WLNS");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}
inline int window_cfg() {
    static const int v = [] {
        const char* p = std::getenv("LORR_WLNS_WINDOW");
        return p != nullptr ? std::atoi(p) : 16;
    }();
    return v < 2 ? 2 : v;
}
inline bool log_enabled() {
    static const bool v = std::getenv("LORR_WLNS_LOG") != nullptr;
    return v;
}
// LORR_WLNS_MW: bake the STATIC highway map_weights into the weighted cost-to-go
// (the winners' congestion mechanism). FW can be off -- the budget then funds the
// LNS instead of frank_wolfe. LORR_WLNS_MW_PENALTY tunes the counter-lane cost.
inline bool mw_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_WLNS_MW");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}
inline int mw_penalty() {
    static const int v = [] {
        const char* p = std::getenv("LORR_WLNS_MW_PENALTY");
        return p != nullptr ? std::atoi(p) : 5;
    }();
    return v < 1 ? 1 : v;
}
inline const char* weights_file_path() {
    const char* p = std::getenv("LORR_WLNS_W_FILE");
    return (p != nullptr && p[0] != '\0') ? p : nullptr;
}
inline bool weights_file_enabled() {
    return weights_file_path() != nullptr;
}
inline bool guidance_weights_enabled() {
    return weights_file_enabled() || mw_enabled();
}
inline bool lane_weights_available(const L::Grid& grid) {
    if (!LaneField::enabled() || !LaneField::instance().built()) return false;
    const LaneField::Stats& st = LaneField::instance().stats();
    return st.rows == grid.rows && st.cols == grid.cols;
}
inline std::string guidance_weights_key(const L::Grid& grid) {
    const char* path = weights_file_path();
    if (path != nullptr) return std::string("file:") + path;
    if (!mw_enabled()) return "uniform";
    if (lane_weights_available(grid)) {
        const LaneField::Stats& st = LaneField::instance().stats();
        return std::string("lane:") + std::to_string(st.rows) + "x" +
               std::to_string(st.cols) + ":" +
               std::to_string(LaneField::against_penalty());
    }
    return "highway:" + std::to_string(mw_penalty());
}
inline L::MapWeights build_guidance_weights(const L::Grid& grid) {
    const char* path = weights_file_path();
    if (path != nullptr) return L::MapWeights::load(path, grid);
    if (!mw_enabled()) return L::make_uniform_weights(grid);
    if (lane_weights_available(grid)) {
        return L::make_lane_field_weights(grid, LaneField::instance());
    }
    return L::make_highway_weights(grid, mw_penalty());
}
// LORR_WLNS_MW_EDGE (default ON when MW is on): also charge the STATIC highway
// move weight as the per-move PENALTY in the LNS objective + A* repair edge cost,
// not only in the cost-to-go heuristic. With frank_wolfe BANNED, this is the
// FW-INDEPENDENT congestion-spread: agents prefer the one-way lanes instead of
// concentrating on shortest paths (the measured conf=0 gridlock, cost ~2.6M).
inline bool mw_edge_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_WLNS_MW_EDGE");
        return !(p != nullptr &&
                 (std::strcmp(p, "0") == 0 || std::strcmp(p, "off") == 0));
    }();
    return v;
}

namespace detail {
inline long long us_until(const std::chrono::steady_clock::time_point& t) {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               t - std::chrono::steady_clock::now())
        .count();
}
// Elapsed-step shift between the cached paths and the true current config: the
// s in [1,maxs] where the MOST agents sit exactly at prev[i][s] (the framework
// plans asynchronously, so the committed displacement is not a fixed num_steps).
inline int align_shift(const std::vector<WLns::Path>& prev,
                       const L::Config& starts, int maxs, int& match_out) {
    const int n = static_cast<int>(starts.size());
    int best_s = -1, best_m = -1;
    for (int s = 1; s <= maxs; ++s) {
        int m = 0;
        for (int i = 0; i < n; ++i)
            if (s < static_cast<int>(prev[i].size()) &&
                prev[i][s].loc == starts[i].loc && prev[i][s].ori == starts[i].ori)
                ++m;
        if (m > best_m) {
            best_m = m;
            best_s = s;
        }
    }
    match_out = best_m;
    return best_s;
}
inline int clamp_pct(int pct) {
    if (pct < 0) return 0;
    if (pct > 100) return 100;
    return pct;
}
inline bool warm_accept(int match, int n, int min_pct) {
    if (n <= 0 || match < 0) return false;
    return static_cast<long long>(match) * 100 >=
           static_cast<long long>(n) * clamp_pct(min_pct);
}
inline int warm_min_pct() {
    static const int v = [] {
        const char* p = std::getenv("LORR_WLNS_WARM_PCT");
        return clamp_pct(p != nullptr ? std::atoi(p) : 50);
    }();
    return v;
}
// Budget-starvation guard for the LaCAM seed (used by plan()): seed_from_lacam
// hands solve_windowed budget_us = (remaining)/2, and that wall check is DISABLED
// when budget_us == 0 -- the search then runs to lacam_exp_cap() (~2000 expansions
// ~= 2.2s at 2500 agents), overrunning the per-step deadline (the framework then
// forces wait-ticks). So when the upstream flow/guide setup consumed the per-step
// budget, the O(N) LaCAM seed MUST be skipped in favour of the cheap conf=0 PIBT
// rollout. The seed is viable only when its budget is strictly positive AND clears
// `floor_us`; budget==0 is never viable (even with floor 0), which is what makes
// the unbounded-search path unreachable.
inline bool lacam_seed_viable(long long seed_budget_us, long long floor_us) {
    return seed_budget_us > 0 && seed_budget_us >= floor_us;
}
inline L::State apply_action(const L::Grid& g, const L::State& s, Action action) {
    L::State next = s;
    if (action == Action::CR) {
        next.ori = L::rotate_cw(s.ori);
    } else if (action == Action::CCR) {
        next.ori = L::rotate_ccw(s.ori);
    } else if (action == Action::FW) {
        const int fwd = g.forward_cell(s.loc, s.ori);
        if (fwd >= 0) next.loc = fwd;
    }
    return next;
}
inline std::vector<WLns::Path> paths_from_actions(
    const L::Grid& g, const L::Config& starts,
    const std::vector<std::vector<Action>>& rows, int window) {
    const int n = static_cast<int>(starts.size());
    std::vector<WLns::Path> paths(
        n, WLns::Path(static_cast<std::size_t>(window + 1)));
    for (int i = 0; i < n; ++i) {
        L::State cur = starts[i];
        paths[i][0] = cur;
        const int len = i < static_cast<int>(rows.size())
                            ? static_cast<int>(rows[i].size())
                            : 0;
        for (int t = 1; t <= window; ++t) {
            if (t <= len) cur = apply_action(g, cur, rows[i][t - 1]);
            paths[i][t] = cur;
        }
    }
    return paths;
}
inline bool build_lacam_hint(const std::vector<WLns::Path>& prev,
                             const std::vector<int>& prev_goals,
                             const L::Config& starts,
                             const std::vector<int>& goals,
                             const std::vector<std::uint8_t>& frozen,
                             int warm_shift, int window,
                             L::Solution& hint, int& hinted_agents) {
    const int n = static_cast<int>(starts.size());
    hinted_agents = 0;
    hint.assign(static_cast<std::size_t>(window + 1),
                L::Config(n, L::State{-1, 0}));
    for (int i = 0; i < n; ++i) hint[0][i] = starts[i];
    if (warm_shift < 1 || static_cast<int>(prev.size()) != n) return false;
    for (int i = 0; i < n; ++i) {
        const int plast = static_cast<int>(prev[i].size()) - 1;
        const bool goal_same =
            i < static_cast<int>(prev_goals.size()) && prev_goals[i] == goals[i];
        const bool matched =
            !frozen[i] && goal_same && warm_shift <= plast &&
            prev[i][warm_shift].loc == starts[i].loc &&
            prev[i][warm_shift].ori == starts[i].ori;
        if (!matched) continue;
        ++hinted_agents;
        for (int t = 1; t <= window; ++t) {
            const int src = warm_shift + t;
            hint[static_cast<std::size_t>(t)][i] =
                (src <= plast) ? prev[i][src] : prev[i][plast];
        }
    }
    return hinted_agents > 0;
}
// Is the transition config[t-1] -> config[t] a legal, collision-free joint move?
inline bool step_ok(const L::Grid& g, const std::vector<L::State>& prev,
                    const std::vector<L::State>& cur, std::vector<int>& seen,
                    int stamp) {
    const int n = static_cast<int>(prev.size());
    for (int i = 0; i < n; ++i) {
        const L::State& a = prev[i];
        const L::State& b = cur[i];
        const bool legal =
            (a == b) ||
            (a.loc == b.loc && (b.ori == L::rotate_cw(a.ori) ||
                                b.ori == L::rotate_ccw(a.ori))) ||
            (b.ori == a.ori && b.loc == g.forward_cell(a.loc, a.ori));
        if (!legal) return false;
        if (b.loc < 0 || b.loc >= g.cells()) return false;
        if (seen[b.loc] == stamp) return false;  // vertex collision
        seen[b.loc] = stamp;
    }
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j)
            if (prev[i].loc == cur[j].loc && prev[j].loc == cur[i].loc &&
                prev[i].loc != cur[i].loc)
                return false;  // head-on swap
    return true;
}
}  // namespace detail

// `actions` must be empty (caller resized to num_agents). episode_deadline is
// the hard per-episode wall deadline. dummy_goals supplies a target for agents
// with an empty goal list (parking).
inline bool heur_gp() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_WLNS_HEUR");
        return p != nullptr && std::strcmp(p, "gp") == 0;
    }();
    return v;
}
inline bool epibt_init_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_WLNS_INIT");
        return p != nullptr && std::strcmp(p, "epibt") == 0;
    }();
    return v;
}
inline int epibt_init_ms() {
    static const int v = [] {
        const char* p = std::getenv("LORR_WLNS_EPIBT_MS");
        const int ms = p != nullptr ? std::atoi(p) : 100;
        return ms < 1 ? 1 : ms;
    }();
    return v;
}
// Tolerance reserved BEFORE the framework's per-tick deadline so plan() RETURNS
// before min_comm_time -- the winners' device (SYSU end_time = start + time_limit
// - pibt_time - TOLERANCE; LaCAM3 !is_expired(deadline)). Without it our improve
// runs to the deadline -> "planner timeout" EVERY tick -> the late/stale plan is
// applied async + agents idle. LORR_WLNS_TOL_MS, default 25ms.
inline long long wlns_tol_us() {
    static const long long v = [] {
        const char* p = std::getenv("LORR_WLNS_TOL_MS");
        long long ms = p != nullptr ? std::atoll(p) : 25;
        return (ms < 0 ? 0 : ms) * 1000;
    }();
    return v;
}
// Winners' invariant: NEVER carry a conf>0 solution into the improve loop / emit
// (Kitty GlobalManager.cpp:153-221 rejects any repair that is not collision-free
// vs the global table; LaCAM2/PIBT seeds are conf=0 by construction). A warm
// carry that is NOT collision-free is replaced by the conf=0 PIBT rollout, so
// `best` stays conf=0 BY CONSTRUCTION -> committed is never 0 (kills the
// agent-stall that masks throughput, the committed==0 ~50% we measured). Default
// ON; LORR_WLNS_VALIDSEED=0 to A/B the effect.
inline bool valid_seed() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_WLNS_VALIDSEED");
        return !(p != nullptr &&
                 (std::strcmp(p, "0") == 0 || std::strcmp(p, "off") == 0));
    }();
    return v;
}
// LORR_WLNS_LACAM (default OFF): seed WinnerLns from a COMPLETE windowed LaCAM*
// solve instead of the PIBT rollout (winners' pillar 2). LaCAM* is complete, so
// its seed is conf=0 AND solves the PIBT-hard swaps a greedy rollout leaves --
// the refinement-preserving conf=0 the raw-PIBT fallback could not give.
inline bool lacam_seed_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_WLNS_LACAM");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}
// Hard expansion backstop for the LaCAM* seed so it can NEVER run unbounded (if
// the per-tick budget is ~0 because setup ate it, budget_us alone won't bound the
// search). The PIBT-greedy path is ~window expansions; backtracking adds a few.
// LORR_WLNS_LACAM_EXP, default 2000.
inline long long lacam_exp_cap() {
    static const long long v = [] {
        const char* p = std::getenv("LORR_WLNS_LACAM_EXP");
        long long n = p != nullptr ? std::atoll(p) : 2000;
        return n < 1 ? 1 : n;
    }();
    return v;
}
// LORR_WLNS_LACAM_FAST (default ON under the LaCAM gate): use LaCAM as a
// conf=0 horizon seed, then hand the remaining budget to WinnerLns. OFF keeps
// the older behavior where LaCAM consumes its seed budget as an anytime
// high-level improver before WinnerLns runs.
inline bool lacam_fast_seed() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_WLNS_LACAM_FAST");
        return !(p != nullptr &&
                 (std::strcmp(p, "0") == 0 || std::strcmp(p, "off") == 0));
    }();
    return v;
}
// LORR_PLNS_COOP (default OFF): use the COOPERATIVE parallel LNS (coop_lns.h, one
// shared incumbent + periodic gossip so iterations COMPOUND) instead of the island
// seed-race (parallel_lns.h, redundant best-of-N). Both gated under LORR_PLNS.
inline bool coop_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_PLNS_COOP");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}
// Gossip interval (us): each worker improves the pulled incumbent for this long
// before pushing it back and pulling the latest. Smaller = more gossip (improvements
// propagate sooner) + more lock/copy overhead. LORR_PLNS_COOP_SYNC_MS, default 30ms.
inline long long coop_sync_us() {
    static const long long v = [] {
        const char* p = std::getenv("LORR_PLNS_COOP_SYNC_MS");
        long long ms = p != nullptr ? std::atoll(p) : 30;
        return (ms < 1 ? 1 : ms) * 1000;
    }();
    return v;
}
// Floor (microseconds) below which the LaCAM seed is skipped for the cheap PIBT
// rollout (see detail::lacam_seed_viable). Default 10ms: enough for the hint-
// guided greedy descent to reach the window, and -- combined with the strictly-
// positive check in lacam_seed_viable -- guarantees the budget_us==0 unbounded-
// search path can never be entered. LORR_WLNS_LACAM_FLOOR_MS.
inline long long lacam_seed_floor_us() {
    static const long long v = [] {
        const char* p = std::getenv("LORR_WLNS_LACAM_FLOOR_MS");
        long long ms = p != nullptr ? std::atoll(p) : 10;
        return (ms < 0 ? 0 : ms) * 1000;
    }();
    return v;
}
inline bool plns_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_PLNS");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}
// LORR_ASYNC: run the ensure()+PLNS refine on a PERSISTENT BACKGROUND thread
// (async_refine.h) instead of synchronously inside plan(). plan() then emits the
// seed in O(1) and returns FAST -- the expensive cost-to-go ensure (the measured
// 200-445ms warehouse spike) and the improve never cross the per-tick deadline.
// Requires LORR_PLNS (it is the async form of the parallel refine).
inline bool async_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_ASYNC");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Hand-off slot between plan() and the async refine Body. plan() writes the
// problem (grid points at plan()'s function-static grid -- stable, safe to share)
// + the seed; the Body snapshots it under the lock, refines lock-free, and writes
// the result back (read by plan() in Stage 2). One mutex guards both directions.
struct AsyncRefineSlot {
    std::mutex m;
    const L::Grid* grid = nullptr;
    std::vector<int> goals;
    std::vector<std::uint8_t> frozen;
    L::MapWeights weights;
    std::vector<WLns::Path> seed;
    std::vector<int> replan;
    WLns::WLnsConfig cfg;
    long long budget_us = 0;
    int threads = 1;
    bool has_in = false;
    std::vector<WLns::Path> out_plan;
    std::vector<int> out_goals;
    long long out_gen = -1;  // R3: generation id of the published out_plan, so
                             // plan() can tell a FRESH bg result from a stale
                             // re-copy (log-only here; gen-gated adoption = R4).
    bool has_out = false;
};
// Process-global async refiner + hand-off slot (live for the whole episode;
// shared between plan() (warm read + submit) and the background Body).
inline AsyncRefineSlot& async_slot() {
    static AsyncRefineSlot s;
    return s;
}
inline DPFork::AsyncRefiner& async_refiner() {
    static DPFork::AsyncRefiner r;
    return r;
}
inline int plns_threads() {
    static const int v = [] {
        const char* p = std::getenv("LORR_PLNS_THREADS");
        // Default 32 (NMS ships THREADS=32), CAPPED at hardware_concurrency below:
        // -> 24 on the 24-thread remote bench (Ryzen 9 3900X), 32 on a >=32-thread
        // production submission machine. LORR_PLNS_THREADS overrides for sweeps.
        int t = p != nullptr ? std::atoi(p) : 32;
        if (t < 1) t = 1;
        const unsigned hw = std::thread::hardware_concurrency();
        if (hw > 0 && t > static_cast<int>(hw)) t = static_cast<int>(hw);
        return t;
    }();
    return v;
}
inline bool wlns_reuse_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_WLNS_REUSE");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}
inline bool pp_repair_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_WLNS_REPAIR");
        return p != nullptr && std::strcmp(p, "pp") == 0;
    }();
    return v;
}

// Seed a WinnerLns from a COMPLETE windowed LaCAM* solve (winners' pillar 2).
// LaCAM* is complete, so its windowed plan is ALWAYS collision-free (conf=0) and
// solves the PIBT-hard swaps a greedy rollout leaves. Transpose the per-timestep
// Solution (vector<Config>) to per-agent Paths (padded to the window) and seed
// via init_from. Falls back to the PIBT rollout if LaCAM* returns nothing.
inline void seed_from_lacam(WLns::WinnerLns& lns, const L::Grid& grid,
                            const std::vector<int>& goals, const L::CostToGo& h,
                            const std::vector<std::uint8_t>& frozen,
                            const L::Config& starts, int window,
                            std::uint32_t seed, long long budget_us,
                            const L::Solution* hint_plan = nullptr,
                            int hint_agents = 0) {
    const auto t0 = std::chrono::steady_clock::now();
    L::LacamSearch lac(grid, goals, seed, {}, frozen, h);
    const long long cap = lacam_exp_cap();
    const bool fast = lacam_fast_seed();
    const L::WindowedResult wr =
        lac.solve_windowed(starts, window, cap, budget_us, hint_plan, fast);
    const long long us = std::chrono::duration_cast<std::chrono::microseconds>(
                             std::chrono::steady_clock::now() - t0)
                             .count();
    const int len = static_cast<int>(wr.plan.size());
    // #2 instrument (gate the warehouse-scale viability of the LaCAM* seed): did
    // it reach the window depth with a real h-drop, INSIDE budget, not cap-bound?
    // R2: emit at a LOW RATE even without LORR_WLNS_LOG so a vanilla scored run
    // proves seed health (reached/init_h/best_h/hint_*) -- genuine engagement
    // fields, not a task delta. seed_from_lacam runs once per tick on the main
    // thread, so this function-local counter ~= the tick index (single-threaded).
    static int s_seedlog = 0;
    const bool seedlog = log_enabled() || s_seedlog < 3 || (s_seedlog % 50) == 0;
    ++s_seedlog;
    if (seedlog)
        std::fprintf(stderr,
                     "[LACAMSEED n=%d win=%d exp=%lld depth=%d init_h=%d "
                     "best_h=%d reached=%d us=%lld budget=%lld cap=%lld "
                     "hint_agents=%d hint_hits=%lld hint_checks=%lld "
                     "first_depth_exp=%lld first_depth_us=%lld fast=%d]\n",
                     static_cast<int>(starts.size()), window, wr.expansions,
                     len > 0 ? len - 1 : 0, wr.init_h, wr.best_h,
                     wr.all_reached ? 1 : 0, us, budget_us, cap, hint_agents,
                     wr.hint_hits, wr.hint_checks, wr.first_full_depth_exp,
                     wr.first_full_depth_us, fast ? 1 : 0);
    if (len == 0) {
        lns.init(starts);  // budget exhausted before any config -> PIBT fallback
        return;
    }
    const int N = static_cast<int>(starts.size());
    std::vector<WLns::Path> sp(N,
                               WLns::Path(static_cast<std::size_t>(window + 1)));
    for (int i = 0; i < N; ++i)
        for (int t = 0; t <= window; ++t)
            sp[i][static_cast<std::size_t>(t)] =
                (t < len) ? wr.plan[static_cast<std::size_t>(t)][i]
                          : wr.plan[static_cast<std::size_t>(len - 1)][i];
    lns.init_from(sp, {});
}

inline void plan(std::vector<std::vector<Action>>& actions,
                 SharedEnvironment* env, int num_steps,
                 const std::vector<int>& dummy_goals, DefaultPlanner::TrajLNS* trajLNS,
                 const std::chrono::steady_clock::time_point& episode_deadline) {
    const int n = env->num_of_agents;
    if (n <= 0 || num_steps <= 0) return;

    static L::Grid grid;
    if (grid.cells() != static_cast<int>(env->map.size()))
        grid = L::grid_from_env(env);

    L::Config starts(n);
    std::vector<int> goals(n);
    std::vector<std::uint8_t> frozen(n, 0);
    for (int i = 0; i < n; ++i) {
        int ori = env->start_states[i].orientation;
        if (ori < 0 || ori > 3) ori = 0;
        starts[i] = L::State{env->start_states[i].location, ori};
        int g = env->goal_locations[i].empty()
                    ? (i < static_cast<int>(dummy_goals.size()) ? dummy_goals[i]
                                                                : starts[i].loc)
                    : env->goal_locations[i].front().first;
        if (g < 0 || g >= grid.cells() || env->map[g] != 0) g = starts[i].loc;
        goals[i] = g;
        frozen[i] = DelayState::is_frozen_agent(i) ? 1 : 0;
    }

    const int window = num_steps > window_cfg() ? num_steps : window_cfg();
    WLns::WLnsConfig cfg;
    cfg.window = window;
    cfg.pp_repair = pp_repair_enabled();
    static std::uint32_t s_call = 0;
    ++s_call;
    // WINNER MECHANISM (LORR_WLNS_MW): bake the static highway map_weights into
    // the cost-to-go via a weighted Dijkstra. Passing it as the CostToGo `h`
    // propagates congestion-awareness to BOTH the PIBT init (pibt_ uses h_) and
    // the LNS sum-of-loss objective (hcost/path_cost use h_) -- RAPID/SYSU's
    // weighted HeuristicTable, with NO runtime frank_wolfe. Built once per map
    // (weights are static) and must outlive `lns` (its CostToGo captures it).
    static std::unique_ptr<L::WeightedDist> s_wd;
    static int s_wd_cells = -1;
    static std::string s_wd_key;
    const bool weights_on = guidance_weights_enabled();
    const std::string weights_key = guidance_weights_key(grid);
    if (weights_on &&
        (s_wd_cells != grid.cells() || s_wd_key != weights_key)) {
        s_wd = std::make_unique<L::WeightedDist>(
            grid, build_guidance_weights(grid));
        s_wd_cells = grid.cells();
        s_wd_key = weights_key;
    }
    if (!weights_on) {
        s_wd.reset();
        s_wd_cells = -1;
        s_wd_key.clear();
    }
    L::CostToGo h = (weights_on && s_wd) ? s_wd->cost_to_go()
                                         : L::orient_cost_to_go(env);
    static std::unique_ptr<WLns::WinnerLns> s_lns;
    static int s_lns_cells = -1, s_lns_n = -1, s_lns_window = -1;
    const std::uint32_t lns_seed = s_call * 2654435761u + 1u;
    std::unique_ptr<WLns::WinnerLns> lns_owned;
    WLns::WinnerLns* lns_ptr = nullptr;
    if (wlns_reuse_enabled()) {
        if (!s_lns || s_lns_cells != grid.cells() || s_lns_n != n ||
            s_lns_window != window) {
            s_lns = std::make_unique<WLns::WinnerLns>(grid, goals, h, frozen,
                                                      lns_seed, cfg);
            s_lns_cells = grid.cells();
            s_lns_n = n;
            s_lns_window = window;
        } else {
            s_lns->reset_problem(goals, h, frozen, lns_seed, cfg);
        }
        lns_ptr = s_lns.get();
    } else {
        // Measured regression on warehouse2500: PathTable default fresh reached
        // 486 tasks, persistent reset still dropped to 453. Keep reset as an
        // explicit experiment, not production default.
        lns_owned = std::make_unique<WLns::WinnerLns>(grid, goals, h, frozen,
                                                      lns_seed, cfg);
        lns_ptr = lns_owned.get();
    }
    WLns::WinnerLns& lns = *lns_ptr;
    // #5: inject the flow-guided get_gp_h (needs LORR_FW=on so the guide paths
    // are flow-optimised). Tests whether flow guidance helps the SEQUENTIAL-PP
    // repair where it gridlocked the joint-DP WindowedLns (194).
    if (heur_gp() && trajLNS != nullptr) {
        DefaultPlanner::TrajLNS* tl = trajLNS;
        lns.set_agent_heuristic([tl](int a, int loc, int /*ori*/) -> int {
            return DPFork::get_gp_h(*tl, a, loc);
        });
    }
    // The winners' flow mechanism (REPULSION): bake the frank_wolfe flow field
    // into the objective's per-move edge cost (head-on opposing-flow + vertex
    // congestion, default search.cpp:110-121 form), so sum-of-cost minimisation
    // SPREADS agents. Needs LORR_FW=on so the flow is populated; LORR_WLNS_CONG.
    static const bool cong_on = std::getenv("LORR_WLNS_CONG") != nullptr;
    static const int cong_beta = [] {
        const char* p = std::getenv("LORR_WLNS_CONG_BETA");
        return p != nullptr ? std::atoi(p) : 100;  // percent
    }();
    if (cong_on && trajLNS != nullptr) {
        std::vector<DefaultPlanner::Int4>* fl = &trajLNS->flow;
        const int beta = cong_beta;
        lns.set_congestion([fl, beta](int from, int dir, int to) -> long long {
            // COUNTERFLOW congestion = the 1145 engine's core signal (default
            // search.cpp:110): opposing traffic on the edge being entered. Sparse
            // (0 unless head-on) so it does not over-detour off popular cells the
            // way vertex-popularity did. Caller applies it only on non-goal moves.
            const auto& F = *fl;
            const long long op =
                static_cast<long long>(F[from].d[dir] + 1) * F[to].d[(dir + 2) & 3];
            return op * beta / 100;
        });
    }
    // STATIC HIGHWAY congestion (FW=off spread, LORR_WLNS_MW_EDGE). The FW branch
    // above is dead when frank_wolfe is banned (flow field empty), so the per-move
    // edge cost stayed unit and the A* repair concentrated on shortest paths ->
    // conf=0 gridlock. Charge the static highway move weight (penalty on the
    // counter-lane) so the objective + repair SPREAD agents onto the one-way aisles.
    // Built once per map; the no-capture lambda reads the function-local static.
    static L::MapWeights s_mw_edge;
    static int s_mw_edge_cells = -1;
    static std::string s_mw_edge_key;
    if (weights_on && mw_edge_enabled() &&
        (s_mw_edge_cells != grid.cells() || s_mw_edge_key != weights_key)) {
        s_mw_edge = build_guidance_weights(grid);
        s_mw_edge_cells = grid.cells();
        s_mw_edge_key = weights_key;
    }
    if (weights_on && mw_edge_enabled()) {
        lns.set_congestion([](int from, int dir, int /*to*/) -> long long {
            return static_cast<long long>(s_mw_edge.move(from, dir)) - 1;
        });
    }

    // PERSISTENCE (winners' LNSSolver.cpp:177): carry last tick's improved paths,
    // shift them by the elapsed steps, and re-plan only the agents whose goal
    // changed or who diverged (delay) -- the rest keep their refined conf=0
    // sub-plan. This turns the per-tick cost from O(N) PIBT-init (which blows the
    // 2500-agent budget) into O(replan), and lets refinement COMPOUND across
    // ticks. The cache is per (map, team-size); a stale one is dropped.
    static std::vector<WLns::Path> g_prev;
    static std::vector<int> g_prev_goals;
    static int g_prev_n = -1;
    if (g_prev_n != n) {
        g_prev.clear();
        g_prev_goals.clear();
        g_prev_n = n;
    }
    // ASYNC Stage 2 (execute-while-planning): adopt the BACKGROUND-refined plan
    // as g_prev BEFORE the warm path, so this tick's seed warms from the plan the
    // bg improved during the previous tick's wall. The align_shift below validates
    // it against the advanced starts (a stale/invalid refine just fails warm and
    // falls back to the cold seed -- no correctness risk).
    if (async_enabled() && plns_enabled()) {
        AsyncRefineSlot& slot = async_slot();
        std::lock_guard<std::mutex> lk(slot.m);
        if (slot.has_out && static_cast<int>(slot.out_plan.size()) == n) {
            g_prev = slot.out_plan;
            g_prev_goals = slot.out_goals;
            // R3 (observability only -- behavior UNCHANGED): prove whether the
            // execute-while-planning feature ever publishes a FRESH bg-refined
            // plan. adopted=1 with out_gen ADVANCING => a genuine bg result was
            // carried; a sticky out_gen (fresh=0) => the same plan re-copied
            // because the bg never finished a new generation (the measured
            // async warehouse-0 hypothesis). Gen-GATED adoption is Batch 2/R4.
            static long long last_adopted_gen = -2;
            const bool fresh = slot.out_gen != last_adopted_gen;
            if (log_enabled() || fresh)
                std::fprintf(stderr,
                             "[ASYNCADOPT adopted=1 out_gen=%lld last=%lld "
                             "fresh=%d n=%d]\n",
                             slot.out_gen, last_adopted_gen, fresh ? 1 : 0, n);
            last_adopted_gen = slot.out_gen;
        } else {
            // async on but nothing published yet this tick -- low-rate so a
            // vanilla run can PROVE "async never fired" without LORR_WLNS_LOG.
            static int s_noadopt = 0;
            if (log_enabled() || s_noadopt < 3 || (s_noadopt % 100) == 0)
                std::fprintf(stderr,
                             "[ASYNCADOPT adopted=0 has_out=%d out_size=%d "
                             "n=%d]\n",
                             slot.has_out ? 1 : 0,
                             static_cast<int>(slot.out_plan.size()), n);
            ++s_noadopt;
        }
    }
    int warm_shift = -1, warm_match = -1, warm_replan = -1;
    bool warm = false;
    bool init_done = false;
    std::vector<int> carried_replan;
    L::Solution lacam_hint;
    int lacam_hint_agents = 0;
    bool lacam_hint_used = false;
    if (lacam_seed_enabled() && !g_prev.empty()) {
        warm_shift = detail::align_shift(g_prev, starts, window, warm_match);
        if (warm_shift >= 1 &&
            detail::warm_accept(warm_match, n, detail::warm_min_pct())) {
            lacam_hint_used = detail::build_lacam_hint(
                g_prev, g_prev_goals, starts, goals, frozen, warm_shift, window,
                lacam_hint, lacam_hint_agents);
            warm_replan = n - lacam_hint_agents;
        }
    }
    // #1 fix: when LaCAM* seeds, SKIP the PIBT warm/cold init entirely -- it is
    // overwritten below and only wastes the per-tick budget the LaCAM* seed needs.
    if (!lacam_seed_enabled() && epibt_init_enabled()) {
        std::vector<std::vector<Action>> seed_actions(
            static_cast<std::size_t>(n));
        const long long seed_remain_us = detail::us_until(episode_deadline);
        int seed_ms = static_cast<int>(seed_remain_us / 1000);
        if (seed_ms < 0) seed_ms = 0;
        seed_ms = std::min(seed_ms, epibt_init_ms());
        DPFork::EPIBT::core().plan(seed_ms, seed_actions, env, window,
                                   dummy_goals, trajLNS);
        lns.init_from(detail::paths_from_actions(grid, starts, seed_actions,
                                                 window),
                      {});
        init_done = true;
    } else if (!lacam_seed_enabled() && !g_prev.empty()) {
        warm_shift = detail::align_shift(g_prev, starts, window, warm_match);
        // The global match gate is PROTECTIVE, not a bug (measured: removing it
        // made committed=0 explode 20->89/93, tasks 646->609). When alignment is
        // poor, falling back to a fresh conf=0 PIBT init beats a warm seeded with
        // ~1000 replan agents (high residual conflict -> committed=0). Default
        // remains the measured-safe 50%; LORR_WLNS_WARM_PCT sweeps stricter gates.
        if (warm_shift >= 1 &&
            detail::warm_accept(warm_match, n, detail::warm_min_pct())) {
            std::vector<WLns::Path> seed(n);
            std::vector<int> replan;
            for (int i = 0; i < n; ++i) {
                seed[i].assign(static_cast<std::size_t>(window + 1), starts[i]);
                const int plast = static_cast<int>(g_prev[i].size()) - 1;
                const bool goal_same =
                    i < static_cast<int>(g_prev_goals.size()) &&
                    g_prev_goals[i] == goals[i];
                const bool matched =
                    !frozen[i] && goal_same && warm_shift <= plast &&
                    g_prev[i][warm_shift].loc == starts[i].loc &&
                    g_prev[i][warm_shift].ori == starts[i].ori;
                if (matched)
                    for (int t = 1; t <= window; ++t) {
                        const int src = warm_shift + t;
                        seed[i][t] = (src <= plast) ? g_prev[i][src] : g_prev[i][plast];
                    }
                else
                    replan.push_back(i);
            }
            warm_replan = static_cast<int>(replan.size());
            lns.init_from(seed, replan);
            carried_replan = replan;
            warm = true;
        }
    }
    if (!lacam_seed_enabled() && !warm && !init_done) lns.init(starts);
    // COMPLETE conf=0 seed (winners' pillar 2, LORR_WLNS_LACAM): override the
    // PIBT/warm seed with a windowed LaCAM* solve -- complete -> always conf=0 AND
    // solves PIBT-hard swaps (the refinement-preserving conf=0 the raw-PIBT
    // fallback could not give). Half the per-tick budget funds the seed, the rest
    // funds improve. (cold seed for now; warm-start hint is the next step.)
    if (lacam_seed_enabled()) {
        long long sr = detail::us_until(episode_deadline) - wlns_tol_us();
        if (sr < 0) sr = 0;
        // BUGFIX (budget-starvation guard): when the upstream flow/guide setup ate
        // the per-step budget, sr/2 collapses toward 0; seed_from_lacam would then
        // pass budget_us==0 to solve_windowed, DISABLING its wall check, so the
        // search runs to lacam_exp_cap() (~2.2s @2500), overrunning the per-step
        // deadline (the framework then forces wait-ticks). Below the floor, skip
        // the O(N) LaCAM seed and fall back to the cheap conf=0 PIBT rollout (the
        // dimension-reduced warm carry is the next step). LORR_WLNS_LACAM_FLOOR_MS.
        if (detail::lacam_seed_viable(sr / 2, lacam_seed_floor_us())) {
            seed_from_lacam(lns, grid, goals, h, frozen, starts, window,
                            s_call * 2654435761u + 7u, sr / 2,
                            lacam_hint_used ? &lacam_hint : nullptr,
                            lacam_hint_agents);
            warm = lacam_hint_used;
        } else {
            if (log_enabled() || s_call <= 3 || (s_call % 50) == 0)
                std::fprintf(stderr,
                             "[LACAMSEED n=%d SKIP budget=%lld floor=%lld]\n", n,
                             sr / 2, lacam_seed_floor_us());
            lns.init(starts);  // starved -> cheap conf=0 PIBT rollout, NEVER the
                               // unbounded LaCAM search
            warm = false;
        }
    } else if (valid_seed() && warm && lns.conflicts() != 0) {
        // conf=0-by-construction safety net (no LaCAM): drop a non-collision-free
        // warm carry for the conf=0 PIBT rollout (regresses by losing refinement,
        // hence kept behind VALIDSEED -- LaCAM is the real fix).
        lns.init(starts);
        carried_replan.clear();
        warm = false;
    }

    // LORR_WLNS_BUDGET_MS caps the improve budget for a throughput-vs-budget sweep:
    // >=0 caps to that many ms (0 = init-only, the "does anytime buy anything?"
    // baseline); -1/unset = no cap. This is the direct test of anytime efficacy.
    static const long long s_cap_ms = [] {
        const char* p = std::getenv("LORR_WLNS_BUDGET_MS");
        return p != nullptr ? std::atoll(p) : -1LL;
    }();
    long long remain = detail::us_until(episode_deadline) - wlns_tol_us();
    if (remain < 0) remain = 0;
    if (s_cap_ms >= 0 && s_cap_ms * 1000 < remain) remain = s_cap_ms * 1000;
    WLns::WLnsResult r;
    WLns::PLnsResult pr;
    std::vector<WLns::Path> plns_paths;
    // ASYNC (LORR_ASYNC): hand the ensure()+PLNS refine to a PERSISTENT
    // background thread so plan() emits the seed in O(1) and never blocks on the
    // cost-to-go ensure (the measured 200-445ms warehouse spike) or the improve.
    const bool async_on = async_enabled() && plns_enabled() && remain > 1000;
    const bool use_plns = plns_enabled() && remain > 1000 && !async_on;
    const auto t_improve0 = std::chrono::steady_clock::now();  // PHASE timing
    if (async_on) {
        if (!async_refiner().running()) {
            async_refiner().start([](long long bgen, const std::atomic<bool>& cancel) {
                AsyncRefineSlot& slot = async_slot();
                const L::Grid* g;
                std::vector<int> bgoals;
                std::vector<std::uint8_t> bfrozen;
                L::MapWeights bw;
                std::vector<WLns::Path> bseed;
                std::vector<int> breplan;
                WLns::WLnsConfig blc;
                long long bbud;
                int bthr;
                {
                    std::lock_guard<std::mutex> lk(slot.m);
                    if (!slot.has_in) return;
                    g = slot.grid;
                    bgoals = slot.goals;
                    bfrozen = slot.frozen;
                    bw = slot.weights;
                    bseed = slot.seed;
                    breplan = slot.replan;
                    blc = slot.cfg;
                    bbud = slot.budget_us;
                    bthr = slot.threads;
                }
                if (g == nullptr || cancel.load(std::memory_order_relaxed)) return;
                static WLns::SealedCellHeuristic bg_h;  // bg-thread-only
                bg_h.ensure(*g, bgoals, bw);  // the expensive spike, off-path
                if (cancel.load(std::memory_order_relaxed)) return;
                WLns::PLnsConfig pc;
                pc.threads = bthr;
                pc.lns = blc;
                WLns::ParallelLns plns(*g, bgoals, bg_h.cost_to_go(), bfrozen,
                                       0x9e3779b9u, pc);
                WLns::PLnsResult pr = plns.solve_from(bseed, breplan, bbud);
                if (cancel.load(std::memory_order_relaxed)) return;
                {
                    std::lock_guard<std::mutex> lk(slot.m);
                    slot.out_plan = std::move(pr.paths);
                    slot.out_goals = bgoals;
                    slot.out_gen = bgen;  // R3: stamp the generation so plan()
                                          // can prove a FRESH bg result vs a
                                          // stale re-copy (log-only; R4 gates
                                          // adoption on it).
                    slot.has_out = true;
                }
            });
        }
        {
            AsyncRefineSlot& slot = async_slot();
            std::lock_guard<std::mutex> lk(slot.m);
            slot.grid = &grid;  // plan()'s function-static grid (stable)
            slot.goals = goals;
            slot.frozen = frozen;
            slot.weights = weights_on ? build_guidance_weights(grid)
                                      : L::make_uniform_weights(grid);
            slot.seed = lns.paths();
            slot.replan = carried_replan;
            slot.cfg = cfg;
            slot.budget_us = remain;
            slot.threads = plns_threads();
            slot.has_in = true;
        }
        async_refiner().submit();
        if (log_enabled())
            std::fprintf(stderr, "[ASYNC n=%d threads=%d budget_us=%lld]\n", n,
                         plns_threads(), remain);
    }
    if (use_plns) {
        WLns::PLnsConfig pcfg;
        pcfg.threads = plns_threads();
        pcfg.lns = cfg;
        const L::MapWeights weights =
            weights_on ? build_guidance_weights(grid) : L::make_uniform_weights(grid);
        // PERSISTENT shared sealed heuristic (fix: was a per-worker, per-tick COLD
        // WeightedDist that burned the whole budget recomputing every goal's
        // Dijkstra instead of improving -- random400 collapsed 714->169). Built
        // once and warmed INCREMENTALLY; READ-ONLY during the race so all workers
        // share ONE warm table (matching arm A's static s_wd amortisation). Reset
        // on map change.
        static WLns::SealedCellHeuristic s_psh;
        static int s_psh_cells = -1;
        if (s_psh_cells != grid.cells()) {
            s_psh = WLns::SealedCellHeuristic{};
            s_psh_cells = grid.cells();
        }
        s_psh.ensure(grid, goals, weights);
        if (coop_enabled()) {
            // COOPERATIVE parallel LNS (coop_lns.h): N workers share ONE incumbent
            // and gossip improvements so iterations COMPOUND -- scaling the measured
            // "tasks grow with improve iterations" lever (single-thread 0->351 as
            // the improve budget grows) across cores. The island seed-race
            // (parallel_lns.h) is redundant (24t<=1t); this is the cooperative fix.
            WLns::CoopLns coop(grid, goals, s_psh.cost_to_go(), frozen,
                               s_call * 2654435761u + 1u, plns_threads(), cfg,
                               coop_sync_us());
            if (heur_gp() && trajLNS != nullptr) {
                DefaultPlanner::TrajLNS* tl = trajLNS;
                coop.set_agent_heuristic([tl](int a, int loc, int /*ori*/) -> int {
                    return DPFork::get_gp_h(*tl, a, loc);
                });
            }
            if (weights_on && mw_edge_enabled())
                coop.set_congestion([](int from, int dir, int /*to*/) -> long long {
                    return static_cast<long long>(s_mw_edge.move(from, dir)) - 1;
                });
            WLns::CoopResult cr = coop.solve_from(lns.paths(), carried_replan, remain);
            if (log_enabled())
                std::fprintf(stderr,
                             "[COOP n=%d threads=%d remain_us=%lld iters=%lld "
                             "syncs=%lld pushes=%lld cost=%lld->%lld]\n",
                             n, cr.threads, remain, cr.total_iters,
                             cr.total_syncs, cr.total_pushes, cr.init_cost,
                             cr.best_cost);
            r.iters = cr.total_iters;
            r.init_conf = cr.init_conf;
            r.best_conf = cr.best_conf;
            r.init_cost = cr.init_cost;
            r.best_cost = cr.best_cost;
            plns_paths = std::move(cr.paths);
        } else {
        WLns::ParallelLns plns(grid, goals, s_psh.cost_to_go(), frozen,
                               s_call * 2654435761u + 1u, pcfg);
        if (heur_gp() && trajLNS != nullptr) {
            DefaultPlanner::TrajLNS* tl = trajLNS;
            plns.set_agent_heuristic([tl](int a, int loc, int /*ori*/) -> int {
                return DPFork::get_gp_h(*tl, a, loc);
            });
        }
        if (cong_on && trajLNS != nullptr) {
            std::vector<DefaultPlanner::Int4>* fl = &trajLNS->flow;
            const int beta = cong_beta;
            plns.set_congestion([fl, beta](int from, int dir, int to) -> long long {
                const auto& F = *fl;
                const long long op =
                    static_cast<long long>(F[from].d[dir] + 1) *
                    F[to].d[(dir + 2) & 3];
                return op * beta / 100;
            });
        }
        // STATIC HIGHWAY congestion for the parallel workers (FW=off spread,
        // LORR_WLNS_MW_EDGE) -- same static highway penalty as the single-thread
        // path; ParallelLns forwards set_congestion to every worker.
        if (weights_on && mw_edge_enabled()) {
            plns.set_congestion([](int from, int dir, int /*to*/) -> long long {
                return static_cast<long long>(s_mw_edge.move(from, dir)) - 1;
            });
        }
        pr = plns.solve_from(lns.paths(), carried_replan, remain);
        // DIAGNOSTIC (#1-rule: confirm the 24-thread cap with a LOG FIELD, not the
        // audit hypothesis): split the per-worker wall into setup (construct +
        // per-worker O(cells*window) PathTable alloc + init) vs improve. If
        // setup_us_max dominates remain, the cap is per-tick worker allocation
        // (fix = persistent worker pool), NOT the replan set.
        if (log_enabled())
            std::fprintf(stderr,
                         "[PLNS n=%d threads=%d remain_us=%lld setup_us_max=%lld "
                         "improve_us_max=%lld iters=%lld]\n",
                         n, pr.threads, remain, pr.setup_us_max,
                         pr.improve_us_max, pr.total_iters);
        plns_paths = std::move(pr.paths);
        // surface the parallel result in the [WLNS] log (was left at 0 -> the
        // "iters=0" earlier was a logging gap, not necessarily zero work).
        r.iters = pr.total_iters;
        r.init_conf = pr.init_conf;
        r.best_conf = pr.best_conf;
        r.init_cost = pr.init_cost;
        r.best_cost = pr.best_cost;
        }  // end else (island ParallelLns)
    } else if (remain > 1000 && !async_on) {
        r = lns.improve(remain);  // budget>0 required (time-gated)
    }
    // PHASE timing: actual improve wall vs its budget, with the anytime EFFECT
    // (init_cost -> best_cost) and iters/accepts -- shows whether the improve step
    // is doing useful work and how much of the per-tick wall it eats vs the seed.
    if (log_enabled()) {
        const long long imp_us =
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - t_improve0)
                .count();
        std::fprintf(stderr,
                     "[PHASE n=%d improve_us=%lld budget_us=%lld iters=%lld "
                     "acc=%lld rej=%lld cost=%lld->%lld pt=%d]\n",
                     n, imp_us, remain, use_plns ? pr.total_iters : r.iters,
                     use_plns ? 0LL : r.accepts, use_plns ? 0LL : r.rejects,
                     use_plns ? pr.init_cost : r.init_cost,
                     use_plns ? pr.best_cost : r.best_cost,
                     use_plns ? pr.threads : 1);
    }
    const std::vector<WLns::Path>& paths =
        use_plns ? plns_paths : lns.paths();  // best-so-far solution
    g_prev = paths;          // carry the improved solution to the next tick
    g_prev_goals = goals;

    // Emit the leading num_steps actions of each agent's path. The LNS drives
    // collisions toward 0; the FEW residual ones are left to the framework's
    // simulator (a colliding move is held, the agent stays), instead of stalling
    // ALL agents the moment one pair conflicts (the truncate-to-0 bug). We count
    // how many steps are globally collision-free purely for the diagnostic.
    // ASYNC-IDLE FIX: emit MORE than num_steps. The framework executes committed
    // steps WHILE the next plan() runs (CompetitionSystem.cpp:225-231); our anytime
    // improve spends the full budget (~0.6s ~= 10 ticks), so committing only
    // num_steps(=4) leaves agents IDLE the remaining ticks of each plan cycle
    // (measured plan_calls=93, committed=4, makespan=1000 -> ~60% idle -> 646 vs
    // default 1144). Emitting the whole planned window buffers the executor; the
    // next plan replaces the unused tail, so there is no staleness cost.
    // LORR_WLNS_EMIT overrides the emit length (-1/unset = full window).
    static const int s_emit = [] {
        const char* p = std::getenv("LORR_WLNS_EMIT");
        return p != nullptr ? std::atoi(p) : -1;
    }();
    // MEASURED: emitting more than num_steps did NOT help (emit 4->8->16 = 633->
    // 620->602; longer committed blocks go stale). So default = num_steps; the
    // knob stays for experiments. The 646 cap is plan QUALITY, not async idle.
    const int emit_n = (s_emit > 0) ? (s_emit < window ? s_emit : window) : num_steps;
    std::vector<int> seen(grid.cells(), -1);
    int committed = 0;
    bool clean = true;
    std::vector<L::State> prev(n), cur(n);
    for (int i = 0; i < n; ++i) prev[i] = paths[i][0];
    for (int t = 1; t <= emit_n; ++t) {
        for (int i = 0; i < n; ++i) {
            cur[i] = paths[i][t];
            actions[static_cast<std::size_t>(i)].push_back(static_cast<Action>(
                static_cast<int>(L::action_of(prev[i], cur[i]))));
        }
        if (clean && detail::step_ok(grid, prev, cur, seen, t))
            ++committed;
        else
            clean = false;
        prev = cur;
    }
    for (int i = 0; i < n; ++i)
        if (actions[static_cast<std::size_t>(i)].empty())
            actions[static_cast<std::size_t>(i)].push_back(Action::W);

    if (log_enabled()) {
        std::fprintf(stderr,
                     "[WLNS n=%d steps=%d win=%d remain=%lldus iters=%lld "
                     "acc=%lld rej=%lld rb=%lld du=%lld pp=%lld pf=%lld "
                     "conf=%lld->%lld cost=%lld->%lld committed=%d "
                     "warm=%d shift=%d match=%d/%d replan=%d plns=%d sa=%lld "
                     "bandit_obs=%lld bandit_reward=%lld bandit_best=%d "
                     "bandit_next=%d pt=%d]\n",
                     n, num_steps, window, remain,
                     use_plns ? pr.total_iters : r.iters,
                     use_plns ? 0LL : r.accepts,
                     use_plns ? 0LL : r.rejects,
                     use_plns ? 0LL : r.reject_rebuilds,
                     use_plns ? 0LL : r.delta_updates,
                     use_plns ? 0LL : r.pp_repairs,
                     use_plns ? 0LL : r.pp_failures,
                     use_plns ? pr.init_conf : r.init_conf,
                     use_plns ? pr.best_conf : r.best_conf,
                     use_plns ? pr.init_cost : r.init_cost,
                     use_plns ? pr.best_cost : r.best_cost,
                     committed, warm ? 1 : 0, warm_shift, warm_match, n,
                     warm_replan, use_plns ? 1 : 0,
                     use_plns ? 0LL : r.sa_worse_accepts,
                     use_plns ? 0LL : r.bandit_shadow_observations,
                     use_plns ? 0LL : r.bandit_shadow_reward,
                     use_plns ? -1 : r.bandit_shadow_best_op,
                     use_plns ? -1 : r.bandit_shadow_next_op,
                     use_plns ? pr.threads : 1);
    }
}

}  // namespace WGate
}  // namespace DPFork
