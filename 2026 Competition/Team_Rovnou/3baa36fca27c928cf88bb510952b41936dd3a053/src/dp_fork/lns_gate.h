#pragma once
// ============================================================================
// src/dp_fork/lns_gate.h -- the PRODUCTION gate for anytime-LNS-over-EPIBT
// (LORR_LNS, default OFF). The winning LMAPF architecture wired into plan():
//   1. EPIBT produces a strong one-shot multi-step INIT (a small budget share).
//   2. The (loc,ori) anytime windowed LNS (lacam_lns.h) DESTROY-REPAIRs that
//      init for the rest of the episode budget, keeping the best plan.
//   3. The improved plan is re-emitted as the per-agent action streams.
// A SAFETY NET (the 34e1bff invalid-action incident class): if the re-emitted
// LNS plan is not action-legal + collision-free under our model, the gate
// keeps EPIBT's already-valid actions instead -- the LNS can only ever HELP.
//
// Called from planner.cpp at the same point as the EPIBT gate (after the
// guidance/flow setup). Frozen (long-delayed) agents are non-pushable, taken
// from DelayState. Header-only; depends on the framework (SharedEnv/EPIBT/
// DelayState) + the framework-independent LaCAM/LNS core.
// ============================================================================

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "SharedEnv.h"
#include "delay_state.h"
#include "epibt_core.h"
#include "lacam_lns.h"
#include "lacam_prod.h"
#include "lacam_state.h"

namespace DPFork {
namespace Lns {

// Three-state gate, cached once (R5): on/1 -> true, else false. The eval box
// sets no env vars, so production defaults OFF until a MapConfig flag flips it.
inline bool env_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_LNS");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Per-map default (set from MapConfig before the gate reads it), overridable by
// the env var. Mirrors the global_assign / lanes three-state precedent.
inline bool& map_default() {
    static bool d = false;
    return d;
}
inline bool enabled() {
    const char* p = std::getenv("LORR_LNS");
    if (p != nullptr) {
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return true;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return false;
    }
    return map_default();
}

inline int neighbor_size() {
    static const int v = [] {
        const char* p = std::getenv("LORR_LNS_K");
        return p != nullptr ? std::atoi(p) : 8;
    }();
    return v < 1 ? 1 : v;
}

// The LNS plans a WINDOW >= num_steps so the destroy-repair has room to find
// real improvements (the winners search 10-15 steps and commit 1-3); planning
// only num_steps gives a strong EPIBT init nothing to improve (measured: 26k
// iters/call, ~0% windowed-cost gain). We commit num_steps of the window.
inline int window_min() {
    static const int v = [] {
        const char* p = std::getenv("LORR_LNS_WINDOW");
        return p != nullptr ? std::atoi(p) : 24;
    }();
    return v < 1 ? 1 : v;
}

// LORR_LNS_LOG=1: print a per-plan() diagnostic line (iters/accepts/cost/
// emit-vs-fallback) so the anytime loop's real behaviour is observable.
inline bool log_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_LNS_LOG");
        return p != nullptr && (std::strcmp(p, "1") == 0 ||
                                std::strcmp(p, "on") == 0);
    }();
    return v;
}

// LORR_LNS_PUSHINT=on: opt-in SM1 deferred-vacate PushIntent for the PIBT
// init rollout selected by LORR_LNS_INIT=pibt. Default OFF until per-map A/B
// proves it should ship.
inline bool pushint_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_LNS_PUSHINT");
        return p != nullptr && (std::strcmp(p, "1") == 0 ||
                                std::strcmp(p, "on") == 0);
    }();
    return v;
}

// LORR_LNS_PRIO=step|stuck: F4 init-rollout priority mode. The default static
// mode preserves the old rollout exactly; "stuck" implies per-step recompute.
inline Lacam::LnsPriorityMode priority_mode() {
    static const Lacam::LnsPriorityMode v = [] {
        const char* p = std::getenv("LORR_LNS_PRIO");
        if (p == nullptr) return Lacam::LnsPriorityMode::Static;
        if (std::strcmp(p, "step") == 0 || std::strcmp(p, "on") == 0 ||
            std::strcmp(p, "1") == 0)
            return Lacam::LnsPriorityMode::Step;
        if (std::strcmp(p, "stuck") == 0 || std::strcmp(p, "boost") == 0 ||
            std::strcmp(p, "stuck-boost") == 0)
            return Lacam::LnsPriorityMode::StepStuckBoost;
        return Lacam::LnsPriorityMode::Static;
    }();
    return v;
}

inline const char* priority_mode_name() {
    switch (priority_mode()) {
        case Lacam::LnsPriorityMode::Step:
            return "step";
        case Lacam::LnsPriorityMode::StepStuckBoost:
            return "stuck";
        case Lacam::LnsPriorityMode::Static:
        default:
            return "static";
    }
}

namespace detail {

inline long long us_until(const std::chrono::steady_clock::time_point& t) {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               t - std::chrono::steady_clock::now())
        .count();
}

// Apply one framework Action to a (loc,ori) state.
inline Lacam::State apply(const Lacam::Grid& g, const Lacam::State& s, Action a) {
    switch (a) {
        case Action::FW: {
            const int nl = g.forward_cell(s.loc, s.ori);
            return nl >= 0 ? Lacam::State{nl, s.ori} : s;
        }
        case Action::CR:
            return Lacam::State{s.loc, Lacam::rotate_cw(s.ori)};
        case Action::CCR:
            return Lacam::State{s.loc, Lacam::rotate_ccw(s.ori)};
        default:
            return s;  // W / NA
    }
}

// Roll the per-agent EPIBT action streams forward into a windowed configuration
// sequence (the LNS init), padding short rows with wait.
inline Lacam::Plan roll(const Lacam::Grid& g, const Lacam::Config& starts,
                        const std::vector<std::vector<Action>>& acts,
                        int window) {
    const int n = static_cast<int>(starts.size());
    Lacam::Plan plan;
    plan.reserve(window + 1);
    plan.push_back(starts);
    Lacam::Config cur = starts;
    for (int t = 0; t < window; ++t) {
        Lacam::Config nxt = cur;
        for (int i = 0; i < n; ++i) {
            const auto& row = acts[static_cast<std::size_t>(i)];
            const Action a = (t < static_cast<int>(row.size()))
                                 ? row[static_cast<std::size_t>(t)]
                                 : Action::W;
            nxt[static_cast<std::size_t>(i)] = apply(g, cur[i], a);
        }
        plan.push_back(nxt);
        cur = nxt;
    }
    return plan;
}

// Validity gate (the 34e1bff safety net): every transition action-legal, no two
// agents on one cell, no head-on swap, at any step.
inline bool valid(const Lacam::Grid& g, const Lacam::Plan& plan) {
    const int n = plan.empty() ? 0 : static_cast<int>(plan.front().size());
    std::vector<int> seen(g.cells(), -1);
    for (std::size_t t = 1; t < plan.size(); ++t) {
        for (int i = 0; i < n; ++i) {
            const Lacam::State& a = plan[t - 1][i];
            const Lacam::State& b = plan[t][i];
            const bool legal =
                (a == b) ||
                (a.loc == b.loc && (b.ori == Lacam::rotate_cw(a.ori) ||
                                    b.ori == Lacam::rotate_ccw(a.ori))) ||
                (b.ori == a.ori && b.loc == g.forward_cell(a.loc, a.ori));
            if (!legal) return false;
            const int c = b.loc;
            if (c < 0 || c >= g.cells()) return false;
            if (seen[c] == static_cast<int>(t)) return false;  // vertex (this t)
            seen[c] = static_cast<int>(t);
        }
        for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j)
                if (plan[t - 1][i].loc == plan[t][j].loc &&
                    plan[t - 1][j].loc == plan[t][i].loc &&
                    plan[t - 1][i].loc != plan[t][i].loc)
                    return false;  // swap
    }
    return true;
}

// Find the SHIFT (how many timesteps actually elapsed since `prev` was planned)
// by ALIGNMENT: this framework plans asynchronously -- a separate thread plans
// while the executor advances agents from the previous plan, so the committed
// displacement between two plan() calls is NOT a fixed num_steps but whatever
// elapsed during planning (and delayed agents lag further). The robust signal is
// position: the true shift s is the one where the most agents sit exactly at
// prev[s][i]. Returns the best s in [1, maxs] and writes its match count.
inline int align_shift(const Lacam::Plan& prev, const Lacam::Config& starts,
                       int maxs, int& best_match_out) {
    const int n = static_cast<int>(starts.size());
    int best_s = -1, best_m = -1;
    const int lim = std::min(maxs, static_cast<int>(prev.size()) - 1);
    for (int s = 1; s <= lim; ++s) {
        int m = 0;
        for (int i = 0; i < n; ++i)
            if (prev[s][i].loc == starts[i].loc && prev[s][i].ori == starts[i].ori)
                ++m;
        if (m > best_m) {
            best_m = m;
            best_s = s;
        }
    }
    best_match_out = best_m;
    return best_s;
}

// Build a guaranteed-VALID WARM-START by GREEDY OVERLAY of the previous tick's
// refined plan onto the fresh EPIBT init -- the carryover the winning lifelong
// impls all have (lllg seeds LaCAM with prev_plan as guide paths; LaCAM3
// "scatter" injects reference paths; SYSU-LCIS shifts the window tail). We start
// from the EPIBT init (valid for ALL agents), detect the elapsed shift by
// alignment, then for each MATCHED agent (one that actually sits where the
// shifted plan predicts AND whose goal is unchanged) we TRY to swap its EPIBT
// row for its refined shifted tail -- accepting the swap only when it stays
// vertex- and swap-collision-free against every other agent's current row, else
// keeping the EPIBT row. Because each accepted change is conflict-checked (and
// reverted on conflict), the result is ALWAYS a legal joint plan and the build
// can NEVER fail -- unlike the incomplete prioritised-planning reconcile it
// replaces. Returns false only when the cache is unusable / too stale to align
// or nothing carried over (warm would equal the EPIBT init).
inline bool build_warm(const Lacam::Grid& g, const Lacam::Plan& prev,
                       const std::vector<int>& prev_goals,
                       const Lacam::Config& starts,
                       const std::vector<int>& goals,
                       const std::vector<std::uint8_t>& frozen,
                       const Lacam::Plan& init, int window, Lacam::Plan& warm,
                       int& shift_out, int& match_out, int& adopt_out) {
    const int n = static_cast<int>(starts.size());
    if (prev.size() < 2) return false;
    if (static_cast<int>(prev.front().size()) != n) return false;
    if (static_cast<int>(init.size()) < window + 1) return false;
    const int prev_last = static_cast<int>(prev.size()) - 1;

    int match = -1;
    const int shift = align_shift(prev, starts, window, match);
    shift_out = shift;
    match_out = match;
    // require a real overlap: a majority of agents must align, else the cache is
    // stale (big delay/teleport/goal churn) and EPIBT-from-scratch is better.
    if (shift < 1 || match * 2 < n) return false;

    warm = init;  // fully-valid base for ALL agents

    // occupancy (agent at a cell) + moveto (that agent's next cell) per step.
    const int C = g.cells();
    auto at = [C](int t, int loc) {
        return static_cast<std::size_t>(t) * static_cast<std::size_t>(C) + loc;
    };
    std::vector<int> occ(static_cast<std::size_t>(window + 1) * C, -1);
    std::vector<int> mv(static_cast<std::size_t>(window + 1) * C, -1);
    for (int i = 0; i < n; ++i)
        for (int t = 0; t <= window; ++t) {
            const int loc = warm[t][i].loc;
            occ[at(t, loc)] = i;
            if (t < window) mv[at(t, loc)] = warm[t + 1][i].loc;
        }

    int adopt = 0;
    std::vector<Lacam::State> cand(static_cast<std::size_t>(window + 1));
    for (int i = 0; i < n; ++i) {
        if (frozen[i]) continue;  // pinned: keep its EPIBT row
        const bool goal_same =
            i < static_cast<int>(prev_goals.size()) && prev_goals[i] == goals[i];
        if (!goal_same || prev[shift][i].loc != starts[i].loc ||
            prev[shift][i].ori != starts[i].ori)
            continue;  // not matched: diverted/delayed/reassigned -> keep EPIBT

        // the refined shifted tail (wait-padded past the previous window).
        cand[0] = starts[i];
        for (int t = 1; t <= window; ++t) {
            const int src = shift + t;
            cand[static_cast<std::size_t>(t)] =
                (src <= prev_last) ? prev[src][i] : prev[prev_last][i];
        }

        // lift agent i's current row out of the occupancy so it never blocks
        // itself, then test the candidate against everyone else.
        for (int t = 0; t <= window; ++t) {
            const int loc = warm[t][i].loc;
            occ[at(t, loc)] = -1;
            if (t < window) mv[at(t, loc)] = -1;
        }
        bool ok = true;
        for (int t = 1; t <= window; ++t) {
            const int cl = cand[static_cast<std::size_t>(t)].loc;
            if (occ[at(t, cl)] != -1) {  // vertex
                ok = false;
                break;
            }
            const int pl = cand[static_cast<std::size_t>(t - 1)].loc;
            if (cl != pl && occ[at(t - 1, cl)] != -1 &&
                mv[at(t - 1, cl)] == pl) {  // head-on swap
                ok = false;
                break;
            }
        }
        if (ok) {
            for (int t = 0; t <= window; ++t)
                warm[t][i] = cand[static_cast<std::size_t>(t)];
            ++adopt;
        }
        // reinstall i's row (the adopted candidate, or the untouched EPIBT row).
        for (int t = 0; t <= window; ++t) {
            const int loc = warm[t][i].loc;
            occ[at(t, loc)] = i;
            if (t < window) mv[at(t, loc)] = warm[t + 1][i].loc;
        }
    }
    adopt_out = adopt;
    return adopt > 0;  // nothing carried over -> warm == init, not worth racing
}

}  // namespace detail

// The gate. `actions` must be empty on entry (caller resized to num_agents).
// `episode_deadline` is the hard per-episode wall deadline.
inline void plan(int time_limit_ms, std::vector<std::vector<Action>>& actions,
                 SharedEnvironment* env, int num_steps,
                 const std::vector<int>& dummy_goals, TrajLNS* trajLNS,
                 const std::chrono::steady_clock::time_point& episode_deadline) {
    const int n = env->num_of_agents;
    if (n <= 0 || num_steps <= 0) return;

    // (loc,ori) grid, built once from the static occupancy map.
    static Lacam::Grid grid;
    if (grid.cells() != static_cast<int>(env->map.size()))
        grid = Lacam::grid_from_env(env);

    // 1. EPIBT strong init -> fills `actions`. Give it a quarter of the budget
    //    (it is one-shot MAO and returns early); the rest funds the LNS.
    const int epibt_ms = std::max(1, time_limit_ms / 4);
    EPIBT::core().plan(epibt_ms, actions, env, num_steps, dummy_goals, trajLNS);

    // 2. context from env (starts/goals mirror EPIBT's; frozen from DelayState).
    Lacam::Config starts(n);
    std::vector<int> goals(n);
    std::vector<std::uint8_t> frozen(n, 0);
    for (int i = 0; i < n; ++i) {
        int ori = env->start_states[i].orientation;
        if (ori < 0 || ori > 3) ori = 0;
        starts[i] = Lacam::State{env->start_states[i].location, ori};
        int g = env->goal_locations[i].empty()
                    ? (i < static_cast<int>(dummy_goals.size()) ? dummy_goals[i]
                                                                : starts[i].loc)
                    : env->goal_locations[i].front().first;
        if (g < 0 || g >= grid.cells() || env->map[g] != 0) g = starts[i].loc;
        goals[i] = g;
        frozen[i] = DelayState::is_frozen_agent(i) ? 1 : 0;
    }

    // 4. anytime LNS improvement with the remaining budget.
    const int window = num_steps > window_min() ? num_steps : window_min();
    Lacam::LnsConfig cfg;
    cfg.neighbor_size = neighbor_size();
    cfg.pibt.deferred_vacate = pushint_enabled();
    cfg.priority_mode = priority_mode();
    // env->curr_timestep is NOT advanced by this framework (it stays 0 across
    // calls), so a curr_timestep-derived seed is a constant -> identical RNG
    // every tick. Use a persistent per-call counter for real seed diversity.
    static std::uint32_t s_call = 0;
    ++s_call;
    const std::uint32_t seed = s_call * 2654435761u + 1u;
    Lacam::ensure_lns_orient_ready(env);
    Lacam::WindowedLns lns(grid, goals, Lacam::lns_orient_cost_to_go(env), frozen,
                           seed, cfg);

    // LORR_LNS_HEUR=gp: rank the destroy-repair by the FLOW-GUIDED get_gp_h
    // (distance to the agent's frank_wolfe flow-optimised guide path) instead
    // of the raw OrientH table. get_gp_h is a CELL field, so wrap it with the
    // same turn-to-best-descent penalty before feeding the (loc,ori) PIBT init;
    // otherwise CR/CCR/W ties recreate the spin failure this gate is testing.
    static const bool heur_gp = [] {
        const char* p = std::getenv("LORR_LNS_HEUR");
        return p != nullptr && std::strcmp(p, "gp") == 0;
    }();
    if (heur_gp && trajLNS != nullptr) {
        TrajLNS* tl = trajLNS;
        lns.set_agent_cell_heuristic([tl](int agent, int loc) -> int {
            return DPFork::get_gp_h(*tl, agent, loc);
        });
    }

    // 3. INIT (LORR_LNS_INIT, default "roll"). roll() takes EPIBT's ~num_steps
    //    actions and WAIT-PADS the ~window-num_steps tail with Action::W. The
    //    "obvious" fix -- swap to the goal-directed PIBT rollout init_plan() --
    //    was measured WORSE on maze (2026-06-29, 8-seed A/B: roll -73% vs pibt
    //    -98%) and the ROOT CAUSE was localised offline (local mini-lifelong
    //    probe on maze-32-32-2): init_plan()'s PIBT (lacam_pibt.h) navigates a
    //    SINGLE agent perfectly (~1% wait) but with >=2 agents in 1-wide
    //    corridors it stalls -- 4 agents on the 666-cell maze wait 91% of ticks
    //    (vs 35% on the same map with walls removed; vs the production fork-PIBT
    //    which clears the maze at ~96 tasks). The deficiency is lacam_pibt's
    //    corridor push/swap/priority-inheritance, NOT the objective, NOT a hang,
    //    NOT the flow ceiling; no existing knob fixes it (LORR_LACAM_FWD only
    //    lifts 4-agent completions 9->16, swap=false / tie-break variants are
    //    inert). roll() stays the default: it keeps EPIBT's strong prefix so the
    //    gate degrades gracefully. The whole LNS path stays default-OFF on every
    //    map (maze upside is anyway capped by the 1/tick corridor flow ceiling +
    //    the ~890ms/call the anytime loop spends). LORR_LNS_INIT=pibt selects the
    //    rollout for A/B once lacam_pibt's corridor coordination is rebuilt.
    static const bool init_pibt = [] {
        const char* p = std::getenv("LORR_LNS_INIT");
        return p != nullptr && std::strcmp(p, "pibt") == 0;
    }();
    Lacam::Plan init = init_pibt ? lns.init_plan(starts, window)
                                 : detail::roll(grid, starts, actions, window);
    const Lacam::PushIntentStats push_stats = lns.push_intent_stats();
    if (log_enabled() && init_pibt) {
        std::fprintf(stderr,
                     "[PUSHINT n=%d deferred=%lld completed=%lld expired=%lld leaked=%lld]\n",
                     n, push_stats.deferred, push_stats.completed,
                     push_stats.expired, push_stats.leaked);
    }

    // 4b. WARM-START (the carryover the winning lifelong impls all have, see
    //     lns.h header): race a candidate built by shifting LAST tick's improved
    //     plan forward by the committed steps against the fresh EPIBT roll, and
    //     hand the LOWER sum-of-loss one to improve() as the incumbent. So the
    //     anytime loop COMPOUNDS -- each tick starts from last tick's refined
    //     plan instead of a cold EPIBT init -- yet (cost-raced + valid-gated) it
    //     can never start from a worse or illegal plan than EPIBT alone. The
    //     destroy-repair machinery itself stays fresh every tick (persisting its
    //     stale reservation/RNG across ticks would be wrong: the world moved).
    static Lacam::Plan s_prev_plan;
    static std::vector<int> s_prev_goals;
    static int s_prev_n = -1;
    if (s_prev_n != n) {  // map / team-size change: drop the stale cache
        s_prev_plan.clear();
        s_prev_goals.clear();
        s_prev_n = n;
    }
    bool used_warm = false;
    int warm_shift = -1, warm_match = -1, warm_adopt = -1;
    long long cost_warm = -1, cost_init = lns.cost(init);
    Lacam::Plan warm;
    if (!s_prev_plan.empty() &&
        detail::build_warm(grid, s_prev_plan, s_prev_goals, starts, goals,
                           frozen, init, window, warm, warm_shift, warm_match,
                           warm_adopt)) {
        // the greedy overlay guarantees a legal joint plan (valid() is a cheap
        // backstop); use it as the incumbent only when it is strictly cheaper
        // than the fresh EPIBT init -- so warm-start can only ever help.
        if (detail::valid(grid, warm)) {
            cost_warm = lns.cost(warm);
            if (cost_warm < cost_init) used_warm = true;
        }
    }
    Lacam::Plan incumbent = used_warm ? std::move(warm) : std::move(init);

    const long long remain = detail::us_until(episode_deadline);
    Lacam::LnsResult r;
    if (remain > 0) {
        r = lns.improve(std::move(incumbent), window, remain);
    } else {
        r.plan = std::move(incumbent);
    }

    // persist this tick's improved plan + goals to warm-start the next tick.
    s_prev_plan = r.plan;
    s_prev_goals = goals;

    // 5. re-emit IFF the improved plan is valid; else keep EPIBT's actions
    //    (the safety net -- LNS can only help, never ship an invalid action).
    const bool ok = detail::valid(grid, r.plan);
    if (log_enabled()) {
        std::fprintf(stderr,
                     "[LNS n=%d steps=%d remain=%lldus iters=%lld accepts=%lld "
                     "warm=%d shift=%d match=%d/%d adopt=%d cw=%lld ci=%lld "
                     "cost=%lld->%lld emit=%s]\n",
                     n, num_steps, remain, r.iters, r.accepts,
                     used_warm ? 1 : 0, warm_shift, warm_match, n, warm_adopt,
                     cost_warm, cost_init, r.init_cost, r.best_cost,
                     ok ? "lns" : "EPIBT-fallback");
    }
    if (!ok) return;  // keep EPIBT's `actions`
    for (int i = 0; i < n; ++i) {
        std::vector<Action>& row = actions[static_cast<std::size_t>(i)];
        row.clear();
        for (int t = 1; t < static_cast<int>(r.plan.size()) &&
                        static_cast<int>(row.size()) < num_steps;
             ++t) {
            // Lacam::Action {FW,CR,CCR,W} share values with the framework enum.
            row.push_back(static_cast<Action>(static_cast<int>(
                Lacam::action_of(r.plan[t - 1][i], r.plan[t][i]))));
        }
        if (row.empty()) row.push_back(Action::W);
    }
}

}  // namespace Lns
}  // namespace DPFork
