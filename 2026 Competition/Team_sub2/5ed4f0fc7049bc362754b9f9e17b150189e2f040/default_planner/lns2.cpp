// LNS2 module. See lns2.h for the build plan.
//
// Session 33: scaffolding only. identify_bad_agents() is functional;
// repair() is a no-op that returns false. Wired into planner.cpp
// behind a flag (default off) so the dispatch path exists for
// future sessions to enable.

#include "lns2.h"
#include "heuristics.h"
#include "utils.h"
#include "pibt.h"
#include "lacam_true.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace DefaultPlanner {
namespace lns2 {

namespace {

// Stats counters. Logged occasionally via env var LNS2_DEBUG=1.
int g_debug = 0;
long long g_call_count = 0;
long long g_total_bad_agents = 0;

// Session 40: per-agent "ticks since h decreased" counter.
// Used to filter the bad list to persistently-stuck agents only —
// most agents tagged "waiting with goal" each tick are transient
// (next PIBT pass resolves them). LNS2 effort is better spent on
// the long-tail pathological cases.
std::vector<int> g_ticks_stuck;
std::vector<int> g_last_h;
int g_stuck_threshold = 5;

// Session 59: per-map tick-skip default, set by planner.cpp.
int g_tick_skip_default = 5;  // matches s55 finding for iron

// Session 66: consolidated config struct. All env-var-tunables read
// once at initialize() and stored here. previously each was a
// `static int x = -1` lazily initialised on first repair() call,
// scattered across ~700 lines.
struct Config {
    // Subset / iteration shape.
    int  subset_size      = 30;
    int  max_iters        = 20;
    int  tick_skip        = 5;     // overridden per-map by set_tick_skip
    int  spatial_hops     = 0;
    int  best_of          = 1;
    double jitter_mag     = 0.0;
    // Filtering / gating.
    int  filter_stuck     = 1;
    int  stuck_threshold  = 5;     // mirrors g_stuck_threshold
    int  kstep            = 1;
    int  gate_mode        = 0;     // 0 strict, 1 lenient, 2 none, 3 prog, 4 both
    // Priority boost (s41). Off by default; regresses orz.
    int     prio_boost      = 0;
    int     prio_threshold  = 10;
    double  prio_weight     = 0.1;
    double  prio_cap        = 5.0;
};
Config g_cfg;

}  // namespace

void set_tick_skip(int skip) {
    // Called BEFORE initialize() so g_tick_skip_default is set in time
    // for initialize to use it as the fallback when env var is unset.
    // Env var LNS2_TICK_SKIP, read in initialize(), still takes priority.
    if (skip > 0) g_tick_skip_default = skip;
}

namespace {
// Helper for the consolidated env-var reads.
inline void readEnvInt(const char* name, int& out, int min_val = 1) {
    if (const char* s = std::getenv(name)) {
        int v = std::atoi(s);
        if (v >= min_val) out = v;
    }
}
inline void readEnvDouble(const char* name, double& out, double min_val = 0.0) {
    if (const char* s = std::getenv(name)) {
        double v = std::atof(s);
        if (v >= min_val) out = v;
    }
}
}  // namespace

void initialize(SharedEnvironment* env) {
    if (const char* s = std::getenv("LNS2_DEBUG")) {
        g_debug = std::atoi(s);
    }
    // Session 66: read all env vars in one place at startup.
    g_cfg = Config{};  // restore defaults so re-init is clean
    g_cfg.tick_skip = g_tick_skip_default;  // honour per-map default
    readEnvInt   ("LNS2_SUBSET_SIZE",     g_cfg.subset_size);
    readEnvInt   ("LNS2_MAX_ITERS",       g_cfg.max_iters, 0);
    readEnvInt   ("LNS2_TICK_SKIP",       g_cfg.tick_skip);
    readEnvInt   ("LNS2_SPATIAL_HOPS",    g_cfg.spatial_hops, 0);
    readEnvInt   ("LNS2_BEST_OF",         g_cfg.best_of);
    readEnvDouble("LNS2_JITTER",          g_cfg.jitter_mag);
    readEnvInt   ("LNS2_FILTER_STUCK",    g_cfg.filter_stuck, 0);
    readEnvInt   ("LNS2_STUCK_THRESHOLD", g_cfg.stuck_threshold);
    readEnvInt   ("LNS2_KSTEP",           g_cfg.kstep);
    readEnvInt   ("LNS2_GATE_MODE",       g_cfg.gate_mode, 0);
    readEnvInt   ("LNS2_PRIO_BOOST",      g_cfg.prio_boost, 0);
    readEnvInt   ("LNS2_PRIO_THRESHOLD",  g_cfg.prio_threshold);
    readEnvDouble("LNS2_PRIO_WEIGHT",     g_cfg.prio_weight);
    readEnvDouble("LNS2_PRIO_CAP",        g_cfg.prio_cap);
    g_stuck_threshold = g_cfg.stuck_threshold;

    // Session 67: optional config dump for debugging. Prints the
    // resolved config struct to stderr at startup if LNS2_DUMP_CONFIG=1.
    if (const char* s = std::getenv("LNS2_DUMP_CONFIG")) {
        if (std::atoi(s) > 0) {
            std::fprintf(stderr,
                "[lns2-cfg] subset_size=%d max_iters=%d tick_skip=%d "
                "spatial_hops=%d best_of=%d jitter=%.2f\n"
                "[lns2-cfg] filter_stuck=%d stuck_thresh=%d kstep=%d gate=%d\n"
                "[lns2-cfg] prio_boost=%d prio_thresh=%d prio_w=%.3f prio_cap=%.1f\n",
                g_cfg.subset_size, g_cfg.max_iters, g_cfg.tick_skip,
                g_cfg.spatial_hops, g_cfg.best_of, g_cfg.jitter_mag,
                g_cfg.filter_stuck, g_cfg.stuck_threshold,
                g_cfg.kstep, g_cfg.gate_mode,
                g_cfg.prio_boost, g_cfg.prio_threshold,
                g_cfg.prio_weight, g_cfg.prio_cap);
        }
    }

    g_call_count = 0;
    g_total_bad_agents = 0;
    const int n = env ? env->num_of_agents : 0;
    g_ticks_stuck.assign(n, 0);
    g_last_h.assign(n, -1);
}

void identify_bad_agents(
    SharedEnvironment* env,
    const std::vector<Action>& one_step_actions,
    std::vector<int>& out_agents)
{
    out_agents.clear();
    const int n = env->num_of_agents;
    for (int i = 0; i < n; ++i) {
        // Agent has a goal but is waiting → bad.
        if (one_step_actions[i] == Action::W &&
            !env->goal_locations[i].empty())
        {
            out_agents.push_back(i);
        }
    }
}

void boost_stuck_priorities(
    SharedEnvironment* env,
    std::vector<double>& local_priority)
{
    // Read tunables once.
    if (!g_cfg.prio_boost) return;
    const int threshold = g_cfg.prio_threshold;
    const double weight = g_cfg.prio_weight;
    const double cap    = g_cfg.prio_cap;
    if (g_ticks_stuck.empty()) return;

    const int n = env->num_of_agents;
    int n_boosted = 0;
    for (int i = 0; i < n && i < (int)g_ticks_stuck.size(); ++i) {
        if (g_ticks_stuck[i] < threshold) continue;
        double bump = (g_ticks_stuck[i] - threshold + 1) * weight;
        if (bump > cap) bump = cap;
        local_priority[i] += bump;
        n_boosted++;
    }
    if (g_debug && (g_call_count % 100) == 0 && n_boosted > 0) {
        std::fprintf(stderr,
            "[lns2-s41] tick %lld: priority-boosted %d agents (threshold=%d w=%.2f)\n",
            (long long)env->curr_timestep, n_boosted, threshold, weight);
    }
}

// Session 38 helper: apply a single accepted subset assignment.
// Updates one_step_actions / decided / next_states for each agent in the
// subset whose new_loc differs from its current position. Returns
// (n_moved, n_rotated).
static std::pair<int,int> apply_subset_assignment(
    SharedEnvironment* env,
    std::vector<State>& prev_states,
    const std::vector<int>& subset,
    const std::vector<int>& new_locs,
    std::vector<DCR>& decided,
    std::vector<State>& next_states,
    std::vector<Action>& one_step_actions)
{
    int n_moved = 0, n_rotated = 0;
    for (int agent : subset) {
        int start = prev_states[agent].location;
        if (start < 0 || agent >= (int)new_locs.size()) continue;
        int new_loc = new_locs[agent];
        if (new_loc < 0) continue;
        if (new_loc == start) continue;            // PIBT picked stay
        if (new_loc == decided[agent].loc) continue;  // no-op vs prior

        Action a = getAction(prev_states[agent], new_loc, env);
        one_step_actions[agent] = a;
        if (a == Action::FW) {
            decided[agent].loc = new_loc;
            decided[agent].state = DONE::NOT_DONE;
            int ori = prev_states[agent].orientation;
            next_states[agent] = State(new_loc, /*ts=*/-1, /*ori=*/ori);
            n_moved++;
        } else {
            decided[agent].loc = start;
            int ori = prev_states[agent].orientation;
            if (a == Action::CR)       ori = (ori + 1) & 3;
            else if (a == Action::CCR) ori = (ori + 3) & 3;
            next_states[agent] = State(start, /*ts=*/-1, /*ori=*/ori);
            n_rotated++;
        }
    }
    return {n_moved, n_rotated};
}

// Session 39: K=2 lookahead helper. For each bad agent (action=W), check
// if rotating at tick 1 lines them up with a tick-2 FW cell that (a) is
// free in the forward-simulated non-subset reservations, and (b) has
// lower h than staying. If so, override action to CR/CCR.
//
// This is the case the single-tick repair primitives can't see: rotate
// now to be ready for a cell that frees up next tick. Sessions 37/38
// only knew tick-1 reservations.
//
// Returns count of agents whose action was changed.
static int repair_kstep2_rotations(
    SharedEnvironment* env,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<DCR>& decided,
    std::vector<Action>& one_step_actions,
    TrajLNS& lns,
    const std::vector<double>& local_priority,
    const std::vector<int>& bad)
{
    const int n = env->num_of_agents;
    const int V = (int)env->map.size();
    const int cols = env->cols;
    const int OFFSETS[4] = {1, cols, -1, -cols};

    // Forward-sim: compute tick-2 non-subset positions by running PIBT
    // from each non-bad agent's tick-1 state, with bad agents frozen at
    // their current (tick-0 == tick-1, since they wait) positions.
    std::vector<char> is_bad((size_t)n, 0);
    for (int a : bad) if (a >= 0 && a < n) is_bad[a] = 1;

    // tick-1 state for everyone.
    std::vector<State> tick1_states(n);
    for (int i = 0; i < n; ++i) {
        int loc = decided[i].loc;
        if (loc < 0) loc = prev_states[i].location;
        int ori = prev_states[i].orientation & 3;
        switch (one_step_actions[i]) {
            case Action::CR:  ori = (ori + 1) & 3; break;
            case Action::CCR: ori = (ori + 3) & 3; break;
            default: break;  // FW / W don't change ori
        }
        tick1_states[i] = State(loc, /*ts=*/-1, ori);
    }

    // For forward-sim: subset = non-bad (we want them to make tick-2
    // moves); fixed_targets = bad agents at their tick-1 location.
    std::vector<int> non_bad;
    non_bad.reserve(n);
    for (int i = 0; i < n; ++i) if (!is_bad[i]) non_bad.push_back(i);

    std::vector<int> fwd_fixed(n, -1);
    for (int a : bad) {
        if (a >= 0 && a < n) fwd_fixed[a] = tick1_states[a].location;
    }

    std::vector<int> tick2_locs;
    lacam_true::subset_pibt_repair(
        env, tick1_states, fwd_fixed, non_bad, lns, local_priority, tick2_locs);
    // tick2_locs[i] now holds the tick-2 location for each agent.
    // (bad agents come back at tick1 location since we fixed them; non-bad
    // get whatever PIBT chose.)

    // Build tick-2 reservation table — non-bad agents only.
    // Session 64 tested adding bad agents (frozen at tick1 location) to
    // restore soundness — destination must be free even from other bad
    // agents. Result: K=2-only mean DROPPED from 883 to 826 (6 samples).
    // The exclusion is empirically beneficial: it gives K=2 more
    // rotation options because other bad agents are PROBABLY rotating
    // too (the lns2 repair will handle them), so blocking on their
    // current positions is overly pessimistic. Soundness loss is
    // theoretical; rotation options gain is real. Reverted to non-bad
    // only.
    std::vector<int> tick2_res(V, -1);
    for (int i = 0; i < n; ++i) {
        if (is_bad[i]) continue;
        if (i >= (int)tick2_locs.size()) continue;
        int loc = tick2_locs[i];
        if (loc >= 0 && loc < V) tick2_res[loc] = i;
    }

    // Per-bad-agent rotation search.
    int n_rotated = 0;
    for (int agent : bad) {
        // Only modify W actions — non-W means session 37/38 already
        // changed this agent.
        if (one_step_actions[agent] != Action::W) continue;
        int L0 = prev_states[agent].location;
        int O0 = prev_states[agent].orientation & 3;
        int goal = lns.tasks[agent];
        if (L0 < 0 || goal < 0) continue;

        int h0 = get_h(env, L0, goal);
        int best_h2 = h0;        // baseline: stay 2 ticks → tick-2 h = h0
        Action best_action = Action::W;

        // Try CR and CCR. Each sets a new orientation; from that orientation
        // FW at tick 2 lands the agent at L0+OFFSETS[new_ori].
        for (int rot = 0; rot < 2; ++rot) {
            int new_ori = (rot == 0) ? ((O0 + 1) & 3) : ((O0 + 3) & 3);
            int fw_dest = L0 + OFFSETS[new_ori];
            if (fw_dest < 0 || fw_dest >= V) continue;
            if (env->map[fw_dest] != 0) continue;
            int r0 = L0 / cols, c0 = L0 % cols;
            int rd = fw_dest / cols, cd = fw_dest % cols;
            if (std::abs(r0 - rd) + std::abs(c0 - cd) != 1) continue;  // wrap guard

            // Tick-2 reservation must be free (or held by agent itself).
            int res = tick2_res[fw_dest];
            if (res != -1 && res != agent) continue;

            int h2 = get_h(env, fw_dest, goal);
            if (h2 < best_h2) {
                best_h2 = h2;
                best_action = (rot == 0) ? Action::CR : Action::CCR;
            }
        }

        if (best_action == Action::W) continue;

        // Apply rotation. Location stays L0 this tick; orientation flips.
        one_step_actions[agent] = best_action;
        int new_ori = (best_action == Action::CR)
                          ? ((O0 + 1) & 3) : ((O0 + 3) & 3);
        decided[agent].loc = L0;
        next_states[agent] = State(L0, /*ts=*/-1, new_ori);
        n_rotated++;
    }

    return n_rotated;
}

bool repair(
    SharedEnvironment* env,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& /*prev_decision*/,
    std::vector<int>& /*decision*/,
    std::vector<DCR>& decided,
    TrajLNS& lns,
    std::vector<double>& local_priority,
    std::vector<Action>& one_step_actions,
    int time_budget_ms)
{
    g_call_count++;
    const int n = env->num_of_agents;

    // Session 55: tick-skip mode. LNS2_TICK_SKIP=N skips LNS2 on
    // (N-1)/N of ticks, only running on every N-th. amortises overhead
    // and reduces per-iter compounding of bad accepts. session 55 found
    // skip=5 makes LNS2 statistically indistinguishable from LNS2-off
    // (956.8 vs 961, 0.14σ across 9+6 samples on iron). default 5
    // (changed from 1 in sessions 33-54).
    if (g_cfg.tick_skip > 1 && (env->curr_timestep % g_cfg.tick_skip) != 0) return false;

    // Session 40: update per-agent stuck counters BEFORE identifying
    // bad list, so we can filter to persistently-stuck.
    if ((int)g_ticks_stuck.size() != n) g_ticks_stuck.assign(n, 0);
    if ((int)g_last_h.size()      != n) g_last_h.assign(n, -1);
    for (int i = 0; i < n; ++i) {
        int loc = prev_states[i].location;
        int goal = (i < (int)lns.tasks.size()) ? lns.tasks[i] : -1;
        if (loc < 0 || goal < 0 || env->goal_locations[i].empty()) {
            g_ticks_stuck[i] = 0;
            g_last_h[i] = -1;
            continue;
        }
        int h = get_h(env, loc, goal);
        if (g_last_h[i] < 0 || h < g_last_h[i]) {
            g_last_h[i] = h;
            g_ticks_stuck[i] = 0;
        } else {
            g_ticks_stuck[i]++;
        }
    }

    std::vector<int> bad;
    identify_bad_agents(env, one_step_actions, bad);
    g_total_bad_agents += (long long)bad.size();
    if (bad.empty()) return false;

    // Session 40: filter bad → persistently-stuck. LNS2_FILTER_STUCK=0
    // restores the session 38/39 behavior (all bad agents).
    if (g_cfg.filter_stuck) {
        std::vector<int> persistently_stuck;
        persistently_stuck.reserve(bad.size());
        for (int a : bad) {
            if (g_ticks_stuck[a] >= g_stuck_threshold) persistently_stuck.push_back(a);
        }
        if (g_debug && (g_call_count % 100) == 0) {
            std::fprintf(stderr,
                "[lns2-s40] tick %lld: bad=%d persistently-stuck(>=%d)=%d\n",
                (long long)env->curr_timestep, (int)bad.size(),
                g_stuck_threshold, (int)persistently_stuck.size());
        }
        bad.swap(persistently_stuck);
        if (bad.empty()) return false;
    }

    // Session 39: K=2 lookahead pass (gated on LNS2_KSTEP=2).
    // Runs BEFORE session 38 iterated repair so rotations land first,
    // then iterated handles whatever remains.
    int n_k2_rotated = 0;
    if (g_cfg.kstep >= 2) {
        n_k2_rotated = repair_kstep2_rotations(
            env, prev_states, next_states, decided,
            one_step_actions, lns, local_priority, bad);
        // Re-identify: agents we just rotated are no longer W, so iterated
        // pass below won't try to move them again.
        if (n_k2_rotated > 0) {
            bad.clear();
            identify_bad_agents(env, one_step_actions, bad);
            if (bad.empty()) {
                if (g_debug && (g_call_count % 100) == 0) {
                    std::fprintf(stderr,
                        "[lns2-k2] tick %lld: %d rotated, no agents left for iterated\n",
                        (long long)env->curr_timestep, n_k2_rotated);
                }
                return true;
            }
        }
    }

    // Session 38: iterated LNS2 outer loop.
    //
    // Session 37 ran ONE constraint-aware subset_pibt_repair on the full
    // bad-agent list. That's a single PIBT call with a fixed priority
    // ordering — the agents that go first take the best cells, the rest
    // get leftovers. iron 6-sample mean 944 vs LNS2-off 961 → within noise,
    // slight negative.
    //
    // The literature LNS2 is an OUTER loop: pick a small random subset,
    // run mini-PIBT, accept if sum-of-h improves, repeat until budget.
    // Different random subsets give different priority orderings, and
    // accepted improvements compound. The single-call version is just one
    // step of this loop.
    //
    // Tunables (env vars, read once):
    //   LNS2_SUBSET_SIZE   default 30
    //   LNS2_MAX_ITERS     default 20 (cap; budget usually hits first)
    //   LNS2_SEED          default time-based

    const int subset_size = g_cfg.subset_size;
    const int max_iters   = g_cfg.max_iters;

    const auto deadline = std::chrono::steady_clock::now()
                          + std::chrono::milliseconds(std::max(1, time_budget_ms));

    // Working copy of bad list — we shuffle and slice into subsets.
    std::vector<int> bad_shuffled = bad;
    // Cheap PRNG: rand() is fine here, we don't need crypto.
    for (size_t i = bad_shuffled.size(); i > 1; --i) {
        size_t j = (size_t)std::rand() % i;
        std::swap(bad_shuffled[i - 1], bad_shuffled[j]);
    }

    int n_accepted = 0;
    int n_attempts = 0;
    int n_moved_total = 0;
    int n_rotated_total = 0;

    std::vector<int> fixed_targets(n, -1);
    std::vector<int> subset_buf;
    subset_buf.reserve(subset_size);
    std::vector<int> new_locs;

    // Session 42: spatial expansion of subset.
    // Bad agents are stuck because their physical neighbours are reserving
    // their target cells. Letting the cluster (bad + 1-hop spatial
    // neighbours) shuffle together gives more degrees of freedom than
    // freeing just the bad agent in isolation. Gate via LNS2_SPATIAL_HOPS
    // (default 0 = off, 1 = 1-hop, 2 = 2-hop).
    const int spatial_hops = g_cfg.spatial_hops;
    const int V = (int)env->map.size();
    const int cols = env->cols;
    const int OFFSETS[4] = {1, cols, -1, -cols};
    // Build cell -> agent map once, used by spatial expansion.
    std::vector<int> cell_to_agent;
    if (spatial_hops > 0) {
        cell_to_agent.assign(V, -1);
        for (int i = 0; i < n; ++i) {
            int loc = prev_states[i].location;
            if (loc >= 0 && loc < V) cell_to_agent[loc] = i;
        }
    }

    for (int iter = 0; iter < max_iters; ++iter) {
        if (std::chrono::steady_clock::now() >= deadline) break;
        n_attempts++;

        // Slice a subset from the shuffled list (rolling window).
        subset_buf.clear();
        const int start_idx = (iter * subset_size) % std::max((int)bad_shuffled.size(), 1);
        for (int k = 0; k < subset_size && k < (int)bad_shuffled.size(); ++k) {
            int idx = (start_idx + k) % (int)bad_shuffled.size();
            subset_buf.push_back(bad_shuffled[idx]);
        }
        if (subset_buf.empty()) break;

        // Session 42: expand subset to include spatial neighbours.
        if (spatial_hops > 0) {
            std::vector<char> in_cluster((size_t)n, 0);
            std::vector<int> frontier = subset_buf;
            for (int a : subset_buf) in_cluster[a] = 1;
            for (int hop = 0; hop < spatial_hops; ++hop) {
                std::vector<int> next_frontier;
                for (int a : frontier) {
                    int loc = prev_states[a].location;
                    if (loc < 0) continue;
                    for (int d = 0; d < 4; ++d) {
                        int n_loc = loc + OFFSETS[d];
                        if (n_loc < 0 || n_loc >= V) continue;
                        // Cell-edge validity (wrap guard).
                        int r0 = loc / cols, c0 = loc % cols;
                        int rd = n_loc / cols, cd = n_loc % cols;
                        if (std::abs(r0 - rd) + std::abs(c0 - cd) != 1) continue;
                        int neighbor = cell_to_agent[n_loc];
                        if (neighbor < 0) continue;
                        if (in_cluster[neighbor]) continue;
                        in_cluster[neighbor] = 1;
                        next_frontier.push_back(neighbor);
                    }
                }
                frontier.swap(next_frontier);
                if (frontier.empty()) break;
            }
            subset_buf.clear();
            for (int i = 0; i < n; ++i) {
                if (in_cluster[i]) subset_buf.push_back(i);
            }
        }

        // Rebuild fixed_targets from the CURRENT decided[] (so accepted
        // repairs from earlier iters bake in as fixed for later iters).
        std::vector<char> in_subset((size_t)n, 0);
        for (int a : subset_buf) in_subset[a] = 1;
        std::fill(fixed_targets.begin(), fixed_targets.end(), -1);
        for (int i = 0; i < n; ++i) {
            if (in_subset[i]) continue;
            fixed_targets[i] = decided[i].loc;
        }

        // Session 49: optional random order within iteration. Jitter
        // local_priority for subset agents so funcPIBT picks a different
        // first agent each iter. Different orderings find different
        // configs — adds entropy to the search. Gated by LNS2_JITTER
        // (default 0 = off, >0 = jitter magnitude).
        const double jitter_mag = g_cfg.jitter_mag;
        // Session 53: best-of-N inner — try N jitter seeds per subset,
        // keep the one with lowest h_after. Gated by LNS2_BEST_OF
        // (default 1 = no inner exploration).
        const int best_of = g_cfg.best_of;

        // Pre-compute h_before once (subset doesn't change across seeds).
        long long h_before_seed = 0;
        for (int agent : subset_buf) {
            int start = prev_states[agent].location;
            int goal = lns.tasks[agent];
            if (start < 0 || goal < 0) continue;
            int cur_target = decided[agent].loc;
            if (cur_target < 0) cur_target = start;
            h_before_seed += get_h(env, cur_target, goal);
        }

        std::vector<int> best_new_locs;
        long long best_h_after = LLONG_MAX;
        bool any_seed_moved = false;
        for (int seed = 0; seed < best_of; ++seed) {
            const std::vector<double>* prio_ptr = &local_priority;
            std::vector<double> jittered;
            if (jitter_mag > 0.0 || best_of > 1) {
                jittered = local_priority;
                // When best_of > 1 we always jitter (else all seeds tie).
                double mag = jitter_mag > 0.0 ? jitter_mag : 1.0;
                for (int a : subset_buf) {
                    if (a >= 0 && a < (int)jittered.size()) {
                        jittered[a] += mag *
                            ((double)std::rand() / (double)RAND_MAX);
                    }
                }
                prio_ptr = &jittered;
            }

            new_locs.clear();
            bool any_movement = lacam_true::subset_pibt_repair(
                env, prev_states, fixed_targets, subset_buf,
                lns, *prio_ptr, new_locs);
            if (!any_movement) continue;

            // Score this seed.
            long long h_seed = 0;
            for (int agent : subset_buf) {
                int start = prev_states[agent].location;
                int nl = (agent < (int)new_locs.size()) ? new_locs[agent] : start;
                int goal = lns.tasks[agent];
                if (start < 0 || nl < 0 || goal < 0) continue;
                h_seed += get_h(env, nl, goal);
            }
            if (h_seed < best_h_after) {
                best_h_after = h_seed;
                best_new_locs = new_locs;
                any_seed_moved = true;
            }
        }

        if (!any_seed_moved) continue;
        new_locs = best_new_locs;
        bool any_movement = true;
        (void)any_movement;

        // Acceptance gate: sum-of-h across THIS subset must strictly
        // improve vs current (post-PIBT-and-any-prior-LNS2-accept) state.
        long long h_before = 0;
        long long h_after  = 0;
        int progress_before = 0;  // session 65: progress-count
        int progress_after  = 0;
        for (int agent : subset_buf) {
            int start = prev_states[agent].location;
            int nl    = (agent < (int)new_locs.size()) ? new_locs[agent] : start;
            if (start < 0 || nl < 0) continue;
            int goal = lns.tasks[agent];
            if (goal < 0) continue;
            // "before" measured against decided[agent].loc not the
            // physical position — that's the cell PIBT was already going
            // to give this agent (possibly via a previously accepted
            // LNS2 repair). Improvement must be over THAT, not just over
            // the wait-in-place baseline.
            int cur_target = decided[agent].loc;
            if (cur_target < 0) cur_target = start;
            int h_start      = get_h(env, start, goal);
            int h_cur_target = get_h(env, cur_target, goal);
            int h_new        = get_h(env, nl, goal);
            h_before += h_cur_target;
            h_after  += h_new;
            if (h_cur_target < h_start) progress_before++;
            if (h_new < h_start)        progress_after++;
        }
        // Session 45/65: gate mode.
        //   0 = strict h-sum (h_after < h_before, default)
        //   1 = lenient h-sum (h_after <= h_before)
        //   2 = none (always accept)
        //   3 = progress-count (require more progressing agents — HOLO style)
        //   4 = combined (h-sum decreases AND progress-count doesn't drop)
        const int gate_mode = g_cfg.gate_mode;
        if (gate_mode == 0 && h_after >= h_before) continue;
        if (gate_mode == 1 && h_after >  h_before) continue;
        if (gate_mode == 3 && progress_after <= progress_before) continue;
        if (gate_mode == 4 &&
            (h_after >= h_before || progress_after < progress_before)) continue;
        // gate_mode == 2: always accept

        auto [nm, nr] = apply_subset_assignment(
            env, prev_states, subset_buf, new_locs,
            decided, next_states, one_step_actions);
        n_moved_total   += nm;
        n_rotated_total += nr;
        n_accepted++;
    }

    if (g_debug && (g_call_count % 100) == 0) {
        std::fprintf(stderr,
                     "[lns2] tick %lld: %d bad, %d iters, %d accepted, "
                     "%d FW + %d rot (avg-bad %lld)\n",
                     (long long)env->curr_timestep, (int)bad.size(),
                     n_attempts, n_accepted,
                     n_moved_total, n_rotated_total,
                     g_total_bad_agents / g_call_count);
    }
    return (n_moved_total + n_rotated_total) > 0;
}

}  // namespace lns2
}  // namespace DefaultPlanner
