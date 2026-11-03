#pragma once
// ============================================================================
// ae_calibrate.h -- AE-0 (docs/ANNEAL_EXEC_PLAN.md R-1/R-2) adapter over the
// frozen planner arena (arena_types.h/arena_sim.h/arena_grid.h). It does NOT
// reimplement multi-tick counter physics or fleet conflict resolution -- the
// arena already reproduces the real framework's kinematics exactly (see
// arena_types.h NORMATIVE SEMANTICS). This file only adds what the arena did
// not need for its own purpose (racing live Planner plug-ins):
//
//   * a MovingAI .map loader (the real competition benchmark format --
//     arena_grid::parse_grid reads the arena's own header-less inline format)
//   * FixedPlanReplayer: a Planner that replays ONE fixed, already-decided
//     joint plan (AE's destroy-repair SA candidate) for exactly one episode
//     == one window, instead of deciding actions live
//   * the oracle-calibration primitives R-2 needs: the potential term of
//     E(plan) and a general Pearson correlation (arena_metrics.h's
//     PairedCompare is a paired-seed A/B comparator, not a correlation
//     coefficient -- no equivalent exists elsewhere in the codebase).
//
// House rules match arena_types.h: C++17, standard library only, no inc/src
// framework headers, deterministic, English comments.
// ============================================================================

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "arena_grid.h"
#include "arena_sim.h"
#include "arena_types.h"

namespace ae {

// ----------------------------------------------------------------------------
// MovingAI .map loader (example_problems/*/maps/*.map)
// ----------------------------------------------------------------------------
// Format: a 4-line header ("type ...\nheight H\nwidth W\nmap\n") followed by
// H rows of W characters; '.' is walkable, anything else (@, T, ...) a wall.
// Distinct from arena_grid::parse_grid, which parses the arena's own
// header-less inline maps (arena_maps.h) and would misread this header as
// map rows.
inline arena::Grid parse_movingai_map(const std::string& text) {
    std::istringstream in(text);
    std::string line;
    int height = 0, width = 0;
    while (std::getline(in, line)) {
        if (line.rfind("height", 0) == 0) {
            height = std::atoi(line.c_str() + 6);
        } else if (line.rfind("width", 0) == 0) {
            width = std::atoi(line.c_str() + 5);
        } else if (line.rfind("map", 0) == 0) {
            break;  // header consumed; grid rows follow
        }
    }
    arena::Grid g;
    g.rows = height;
    g.cols = width;
    g.walk.assign(static_cast<size_t>(height) * static_cast<size_t>(width), 0);
    int r = 0;
    while (r < height && std::getline(in, line)) {
        const int w = std::min(width, static_cast<int>(line.size()));
        for (int c = 0; c < w; ++c) {
            g.walk[static_cast<size_t>(g.index(r, c))] =
                (line[static_cast<size_t>(c)] == '.') ? 1 : 0;
        }
        ++r;
    }
    return g;
}

inline arena::Grid load_movingai_map_file(const std::string& path) {
    std::ifstream f(path);
    std::ostringstream ss;
    ss << f.rdbuf();
    return parse_movingai_map(ss.str());
}

// ----------------------------------------------------------------------------
// FixedPlanReplayer -- replay ONE fixed committed joint-plan
// ----------------------------------------------------------------------------
// AE's destroy-repair SA scores a CANDIDATE (already decided, not yet
// executed) joint plan: one committed action (FW/CR/CCR/W) per agent per
// rollout step. Feeding that fixed plan through arena::run_sim replays it
// with the engine's exact counter/conflict physics -- the "T3-C executor
// re-simulation" the plan calls for. plan() returns the same fixed ops every
// call; only episode 0's output is used because callers set
// SimConfig::episode_ticks == total_ticks (a single episode spans the whole
// window).
class FixedPlanReplayer : public arena::Planner {
public:
    explicit FixedPlanReplayer(std::vector<std::vector<arena::Action>> committed)
        : committed_(std::move(committed)) {}

    const char* name() const override { return "ae_fixed_plan"; }

    arena::PlannerOutput plan(const arena::PlannerInput&) override {
        arena::PlannerOutput out;
        out.ops = committed_;
        return out;
    }

private:
    std::vector<std::vector<arena::Action>> committed_;
};

// One immutable current-task chain per agent. The source issues that chain
// exactly once and then returns an empty task, so replay can advance through
// every remaining errand without fabricating a successor task after completion.
struct FixedTaskChainSource {
    std::vector<std::vector<int>> chains;
    std::vector<char> issued;

    explicit FixedTaskChainSource(std::vector<std::vector<int>> c)
        : chains(std::move(c)), issued(chains.size(), 0) {}

    arena::Task next_task(int agent) {
        arena::Task task;
        task.task_id = agent;
        const std::size_t index = static_cast<std::size_t>(agent);
        if (index < chains.size() && !issued[index] && !chains[index].empty()) {
            task.errands = chains[index];
            issued[index] = 1;
        }
        return task;
    }
};

inline arena::RunTrace replay_candidate_chains(
        const arena::Grid& grid, std::vector<arena::AgentState> start,
        const std::vector<std::vector<arena::Action>>& committed,
        const std::vector<std::vector<int>>& chains, int max_counter,
        int window_ticks, std::uint64_t seed, double delay_p = 0.0,
        int delay_dur_lo = 1, int delay_dur_hi = 1) {
    arena::SimConfig config;
    config.max_counter = max_counter;
    config.delay_p = delay_p;
    config.delay_dur_lo = delay_dur_lo;
    config.delay_dur_hi = delay_dur_hi;
    config.episode_ticks = window_ticks;
    std::size_t commit_len = 0;
    for (const auto& row : committed) commit_len = std::max(commit_len, row.size());
    config.commit_len = static_cast<int>(std::max<std::size_t>(1, commit_len));
    config.budget_us = 1000000000LL;
    config.seed = seed;
    config.total_ticks = window_ticks;

    FixedTaskChainSource tasks{chains};
    FixedPlanReplayer planner(committed);
    return arena::run_sim(grid, config, std::move(start), tasks, planner);
}

// Replay `committed` (committed[agent] = one action per rollout step) from
// `start` over exactly one window and return the resulting RunTrace.
// window_ticks should cover the full expansion of the longest committed
// action list (commit_len steps * max_counter ticks); a shorter window
// truncates the plan mid-flight (by design -- AE-0 t4 exercises this).
//
// Optional delay model (room TPG x delay counterfactual): arena bernoulli
// events x uniform durations, defaults OFF = byte-identical to every prior
// caller. The arena has NO TPG (its conflict model is vetoes/wedges only),
// so [replay(delay-matched) - real] isolates the framework's TPG
// amplification while [replay(no delay) - replay(delay-matched)] is the
// pure delay + local-conflict cost.
inline arena::RunTrace replay_candidate(
        const arena::Grid& grid, std::vector<arena::AgentState> start,
        const std::vector<std::vector<arena::Action>>& committed,
        const std::vector<int>& goals, int max_counter, int window_ticks,
        std::uint64_t seed, double delay_p = 0.0, int delay_dur_lo = 1,
        int delay_dur_hi = 1) {
    std::vector<std::vector<int>> chains(goals.size());
    for (std::size_t i = 0; i < goals.size(); ++i) {
        if (goals[i] >= 0) chains[i].push_back(goals[i]);
    }
    return replay_candidate_chains(
        grid, std::move(start), committed, chains, max_counter, window_ticks,
        seed, delay_p, delay_dur_lo, delay_dur_hi);
}

// ----------------------------------------------------------------------------
// Oracle potential term (ANNEAL_EXEC_PLAN.md §1.1: E's second term)
// ----------------------------------------------------------------------------
// Progress made this window toward each agent's goal, in oracle cell-distance
// units: potential_i = dist(start_i, goal_i) - dist(end_i, goal_i), summed.
// Uses arena_grid::bfs_dists (plain 4-neighbor BFS, already exists) rather
// than the rotation-aware rot_lb_steps, keeping the ablation's potential term
// simple per R-3 (rotation-awareness is a documented refinement, not used
// here). Unreachable pairs are excluded, not penalized.
inline double window_potential(const arena::Grid& grid,
                               const std::vector<arena::AgentState>& start,
                               const std::vector<arena::AgentState>& end,
                               const std::vector<int>& goals) {
    double total = 0.0;
    const std::size_t n = std::min({start.size(), end.size(), goals.size()});
    for (std::size_t i = 0; i < n; ++i) {
        if (goals[i] < 0) continue;
        const std::vector<int> dist = arena::bfs_dists(grid, goals[i]);
        const auto at = [&](int loc) -> int {
            return (loc >= 0 && loc < static_cast<int>(dist.size()))
                       ? dist[static_cast<size_t>(loc)] : -1;
        };
        const int d0 = at(start[i].loc);
        const int d1 = at(end[i].loc);
        if (d0 < 0 || d1 < 0) continue;
        total += static_cast<double>(d0 - d1);
    }
    return total;
}

// E(plan)'s score form: completions + lambda*potential (higher is better --
// the sign flip from the plan doc's E = -[...] cost form matches
// Restarts::sa_accept, the Metropolis machinery AE-1 reuses, which is a
// maximize-score acceptor).
inline double replay_score(const arena::RunTrace& tr, double potential,
                           double lambda) {
    return static_cast<double>(tr.errands_done) + lambda * potential;
}

// ----------------------------------------------------------------------------
// Pearson correlation (R-2's oracle-fidelity gate metric)
// ----------------------------------------------------------------------------
// No equivalent exists in arena_metrics.h (PairedCompare is a paired-seed A/B
// comparator, not a correlation coefficient) or elsewhere in the codebase.
// Degenerate inputs (fewer than 2 points, or zero variance in either series)
// return 0.0 rather than NaN so callers can threshold uniformly against the
// corr >= 0.40 gate.
inline double pearson_corr(const std::vector<double>& x,
                           const std::vector<double>& y) {
    const std::size_t n = std::min(x.size(), y.size());
    if (n < 2) return 0.0;
    double sx = 0.0, sy = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        sx += x[i];
        sy += y[i];
    }
    const double mx = sx / static_cast<double>(n);
    const double my = sy / static_cast<double>(n);
    double sxy = 0.0, sxx = 0.0, syy = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double dx = x[i] - mx;
        const double dy = y[i] - my;
        sxy += dx * dy;
        sxx += dx * dx;
        syy += dy * dy;
    }
    if (sxx <= 0.0 || syy <= 0.0) return 0.0;
    return sxy / std::sqrt(sxx * syy);
}

// ----------------------------------------------------------------------------
// Real-trace reconstruction (R-2: oracle calibration against a real run)
// ----------------------------------------------------------------------------
// One agent's recorded [TRACE] exec-layer sample (src/dp_fork/exec_probe.h,
// after the R-1 `goal` field addition). `loc` is the resolved cell index
// (y*cols+x); counter mirrors inc/Counter.h's Counter::count as recorded
// BEFORE this tick's action executes.
struct TickRecord {
    int tick = 0;
    int loc = -1;
    int ori = 0;
    int counter = 0;
    int goal = -1;
};

// Pose-diff action classifier -- mirrors tools/replayer/replay_main.cpp's
// derive(), retargeted to arena::Action (that function is `static` inside its
// own translation unit and pairs with a different Action enum, so this is an
// independently-typed equivalent, not a shared duplication across binaries).
inline arena::Action derive_action(int loc_a, int ori_a, int loc_b, int ori_b) {
    if (loc_a != loc_b) return arena::Action::FW;
    if (ori_b == ((ori_a + 1) & 3)) return arena::Action::CR;
    if (ori_b == ((ori_a + 3) & 3)) return arena::Action::CCR;
    return arena::Action::W;
}

struct CommittedStep {
    arena::Action action = arena::Action::W;
    int tick_start = 0;  // real tick the step's decision was made
    int tick_end = 0;    // real tick the step's effect landed
};

// Group a real per-tick recording into the committed-action-per-rollout-step
// sequence a candidate plan is expressed in (the form FixedPlanReplayer
// consumes). State invariant (inc/States.h, ActionModel.cpp:461-470):
// current_action == NA iff counter == 0, so counter[t+1] == 0 marks exactly
// the tick a step's effect lands -- a run of counter > 0 ticks is ONE
// still-in-flight FW/CR/CCR (irreversible once started), never a chain of
// separate waits; consecutive counter == 0 ticks with no pose/ori change are
// genuinely separate 1-tick committed waits (the real framework never binds
// W to the counter -- ActionModel.cpp's else branch never calls
// counter.tick()). Assumes `ticks` is one contiguous real-tick run for one
// agent (no gaps); a trace with dropped ticks would misclassify a ramp.
inline std::vector<CommittedStep> reconstruct_committed_steps(
        const std::vector<TickRecord>& ticks) {
    std::vector<CommittedStep> steps;
    if (ticks.size() < 2) return steps;
    std::size_t step_start = 0;
    for (std::size_t t = 0; t + 1 < ticks.size(); ++t) {
        if (ticks[t + 1].counter == 0) {
            CommittedStep s;
            s.action = derive_action(ticks[step_start].loc, ticks[step_start].ori,
                                     ticks[t + 1].loc, ticks[t + 1].ori);
            s.tick_start = ticks[step_start].tick;
            s.tick_end = ticks[t + 1].tick;
            steps.push_back(s);
            step_start = t + 1;
        }
    }
    return steps;
}

// Arrival ticks. Ground truth from a real LORR_TRACE_OUT capture: the task
// manager advances goal_locations WITHIN THE SAME TICK the agent arrives, so
// by the time this tick's exec-layer sample is taken, `goal` already holds
// the NEXT errand, not the one just reached -- checking cur.loc==cur.goal
// (the natural-looking test) never fires. The surviving signal is "this
// tick's location equals LAST tick's goal, and the goal just changed".
// Known limitation: if an agent's very last task in its chain leaves it with
// no next errand assigned on the SAME tick (goal stays unchanged instead of
// becoming -1), that arrival is missed -- not observed in practice for
// lifelong tasks, where a next errand is always immediately available.
inline std::vector<int> completion_ticks(const std::vector<TickRecord>& ticks) {
    std::vector<int> events;
    for (std::size_t i = 1; i < ticks.size(); ++i) {
        const TickRecord& cur = ticks[i];
        const TickRecord& prev = ticks[i - 1];
        if (prev.goal >= 0 && cur.loc == prev.goal && cur.goal != prev.goal) {
            events.push_back(cur.tick);
        }
    }
    return events;
}

inline int count_in_window(const std::vector<int>& events, int lo, int hi) {
    int n = 0;
    for (int t : events) {
        if (t >= lo && t <= hi) ++n;
    }
    return n;
}

// Coalesce runs of per-tick recorded waits into whole committed W ops. The
// real framework STRIPS W from staged plans (Simulator normalize_plan_actions;
// waits are emergent tick-granular STOP outcomes), so a recorded idle tick is
// usually a vetoed/blocked tick the arena replay re-derives from its own
// conflict model -- while the arena charges every committed W a full
// max_counter ticks (arena_types.h sec. 3). Feeding per-tick Ws therefore
// time-dilates the replay ~max_counter-fold per stall tick, truncating the
// plan tail inside a fixed window. Rounding each idle run to the NEAREST
// whole step drops sub-step stalls (left to the conflict model) and keeps
// deliberate full-step holds. Coalesced ops share the run's original tick
// span (spans are only used for window-overlap filtering).
inline std::vector<CommittedStep> coalesce_wait_steps(
        const std::vector<CommittedStep>& steps, int max_counter) {
    std::vector<CommittedStep> out;
    out.reserve(steps.size());
    std::size_t i = 0;
    while (i < steps.size()) {
        if (steps[i].action != arena::Action::W) {
            out.push_back(steps[i]);
            ++i;
            continue;
        }
        std::size_t j = i;
        while (j < steps.size() && steps[j].action == arena::Action::W) ++j;
        const int run = static_cast<int>(j - i);
        const int ops = (run + max_counter / 2) / max_counter;  // round nearest
        for (int k = 0; k < ops; ++k) {
            CommittedStep w;
            w.action = arena::Action::W;
            w.tick_start = steps[i].tick_start;
            w.tick_end = steps[j - 1].tick_end;
            out.push_back(w);
        }
        i = j;
    }
    return out;
}

// Rotation-aware potential: progress in exact (cell, orientation) steps via
// the existing arena::rot_lb_table_to_goal oracle (arena_grid.h; FW/CR/CCR
// each cost 1 step). Unlike the plain BFS potential, this prices orientation
// -- a state dimension that PERSISTS across the window boundary (the
// two-condition law's second condition) and that plain cell distance is
// blind to. Builds one backward table per agent per call: fine for offline
// calibration; an in-loop (AE-1) user must cache tables per goal.
inline double window_potential_rot(const arena::Grid& grid,
                                   const std::vector<arena::AgentState>& start,
                                   const std::vector<arena::AgentState>& end,
                                   const std::vector<int>& goals) {
    double total = 0.0;
    const std::size_t n = std::min({start.size(), end.size(), goals.size()});
    for (std::size_t i = 0; i < n; ++i) {
        if (goals[i] < 0) continue;
        const arena::RotLbTable t = arena::rot_lb_table_to_goal(grid, goals[i]);
        const int d0 = t.at(start[i].loc, start[i].ori);
        const int d1 = t.at(end[i].loc, end[i].ori);
        if (d0 < 0 || d1 < 0) continue;
        total += static_cast<double>(d0 - d1);
    }
    return total;
}

// Average ranks (ties share the mean of their rank range), for Spearman.
inline std::vector<double> average_ranks(const std::vector<double>& v) {
    const std::size_t n = v.size();
    std::vector<std::size_t> idx(n);
    for (std::size_t i = 0; i < n; ++i) idx[i] = i;
    std::sort(idx.begin(), idx.end(),
              [&](std::size_t a, std::size_t b) { return v[a] < v[b]; });
    std::vector<double> rank(n, 0.0);
    std::size_t i = 0;
    while (i < n) {
        std::size_t j = i;
        while (j + 1 < n && v[idx[j + 1]] == v[idx[i]]) ++j;
        const double r = (static_cast<double>(i) + static_cast<double>(j)) / 2.0 + 1.0;
        for (std::size_t k = i; k <= j; ++k) rank[idx[k]] = r;
        i = j + 1;
    }
    return rank;
}

// Spearman rank correlation -- robustness companion to pearson_corr for the
// zero-heavy per-window completion counts (rank stats are insensitive to the
// warmup ramp's scale trend). Same degenerate-input convention: 0.0.
inline double spearman_corr(const std::vector<double>& x,
                            const std::vector<double>& y) {
    const std::size_t n = std::min(x.size(), y.size());
    if (n < 2) return 0.0;
    const std::vector<double> xs(x.begin(), x.begin() + static_cast<long>(n));
    const std::vector<double> ys(y.begin(), y.begin() + static_cast<long>(n));
    return pearson_corr(average_ranks(xs), average_ranks(ys));
}

}  // namespace ae
