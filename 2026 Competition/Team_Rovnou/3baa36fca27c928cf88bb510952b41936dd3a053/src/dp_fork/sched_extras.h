#pragma once
// ============================================================================
// SCHEDULER EXTRAS — knob-gated assignment levers from the 2024
// Code-Archive audit, all default OFF (R3), all composing with the shipped
// heap-greedy global-assign path (src/dp_fork/global_assign.h).
//
//   1. COST-SHAPE    (LORR_COST_SHAPE)    — Team NMS
//   2. SCHED-CONG    (LORR_SCHED_CONG)    — Team root/HCP
//   3. NARROW        (LORR_NARROW_PENALTY)— Team root
//   4. EARLY-FINISH  (LORR_EARLY_FINISH)  — Team doubleZ
//   5. PER-CELL CAP  (LORR_PERCELL_CAP)   — Team Zn
//   6. MIN-COST FLOW (LORR_MINCOST_FLOW)  — Team Zn
//
// ------------------------------------------------------------------ COST-SHAPE
// NMS measured (on the RANDOM map) that pricing a task by K * (agent->first
// PICKUP distance) beats the full-makespan model: dist*1 = 7107 tasks,
// dist*5 = 7277 (peak), dist*6 = 7252. The full errand chain bundles the
// AGENT-INDEPENDENT delivery legs into the score, which dilutes the only
// agent-discriminating term (who is nearest the pickup). Over-weighting the
// pickup leg (K=5) restores that discrimination. THREE shapes:
//   "makespan" (default, unchanged): full errand-chain makespan.
//   "pickup":   only get_h(agent, first_pickup) — drop the chain entirely.
//   "pickupk":  K * get_h(agent, first_pickup) + full chain (the NMS peak).
// K from LORR_COST_K (default 5). This only RESHAPES the per-edge cost the
// global-assign sweep already computes; the sweep/burst-fallback are unchanged.
//
// ---------------------------------------------------------------- PER-CELL CAP
// Zn conditions assignment on the destination CELL to spread load; we lacked
// it. LORR_PERCELL_CAP=N (0=off default): at most N agents may be assigned to
// tasks sharing the same first-pickup cell per scheduling round. In the
// global-greedy sweep a candidate edge is SKIPPED when its pickup cell already
// hit the cap this round — preventing the shelf-cell pile-up that causes
// downstream congestion. Pure round-local counting (reset every assign()).
//
// --------------------------------------------------------------- MIN-COST FLOW
// Zn's headline anonymous matching ("kills fulfill-routes-default AND random
// distant-task"): match agents to pickup-CELLS anonymously rather than to
// task-ids. Free tasks are grouped by first-pickup cell; the agent x
// distinct-pickup-cell exact-distance matrix is solved as an assignment
// problem, then each agent's chosen cell is bound to its cheapest still-unused
// task in that cell. Anonymity collapses N identical-pickup tasks to one
// column, so the matrix is agents x DISTINCT-CELLS (usually << agents x tasks),
// and identical shelf tasks no longer fight over which specific id each agent
// takes.
//
// Solver dispatch (documented threshold): when min(R,C) <= kHungarianMaxDim
// (500) we solve EXACTLY with the Hungarian in reassignment.h (O(n^3), n the
// smaller side). Above that the cubic Hungarian would blow the scheduler
// budget, so we fall back to a deterministic auction/greedy: sweep
// agent x cell edges in ascending cost and bind iff both endpoints free (the
// same global-greedy that backs heap-greedy assignment — a 1-approximation in
// practice, but bounded and budget-safe). A SEPARATE burst guard mirrors
// global_assign.h: above kBurstPairCap candidate edges (t=0, every agent free)
// we go straight to the greedy path without materializing the full matrix.
//
// R1 (units): every cost is a get_h distance (grid moves), same unit the
//   global-assign sweep and Hungarian consume.
// R2/R3 (knobs): three single gates below; default OFF / "makespan". Banner +
//   verify_knobs + bench.sh passthrough registered in the same change set.
// R4: executor untouched — this is all scheduler-side.
// R5 (determinism): pure integer arithmetic; the only clock read is the
//   episode deadline (never a decision input). Free sets are sorted to id
//   order by the caller before any sweep.
//
// Header-only pure logic over the env (duck-typed: get_h, curr_states[i]
// .location, task_pool[id].locations); the wiring lives in global_assign.h /
// src/TaskScheduler.cpp behind the gates. Unit tested standalone by
// tests/sched_extras_test.cpp.
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "../reassignment.h"                    // Reassignment::hungarian
#include "../../default_planner/heuristics.h"   // DefaultPlanner::get_h

namespace DPFork {
namespace SchedExtras {

// =========================================================== 1. COST-SHAPE ===

enum class CostShape { kMakespan, kPickup, kPickupK };

// THE cost-shape gate (R2/R5: read once per process). Strict token set; an
// unknown value falls back to "makespan" (the unchanged default, R3).
inline CostShape cost_shape() {
    static const CostShape s = [] {
        const char* p = std::getenv("LORR_COST_SHAPE");
        if (p == nullptr) return CostShape::kMakespan;
        if (std::strcmp(p, "pickup") == 0) return CostShape::kPickup;
        if (std::strcmp(p, "pickupk") == 0) return CostShape::kPickupK;
        return CostShape::kMakespan;  // "makespan" and any unknown token
    }();
    return s;
}

// THE pickup-weight gate (LORR_COST_K, default 5 — the NMS peak). Read once;
// values < 1 clamp to 1 (a 0 multiplier would erase the pickup term entirely,
// which "pickup" already expresses). Only consulted by the pickupk shape.
inline int cost_k() {
    static const int k = [] {
        const char* p = std::getenv("LORR_COST_K");
        if (p == nullptr) return 5;
        const long v = std::strtol(p, nullptr, 10);
        return v < 1 ? 1 : static_cast<int>(v);
    }();
    return k;
}

// True when the active shape is anything other than the unchanged default.
// Lets the banner report cost_shape=on and lets hot paths skip the reshape
// branch with one cached check.
inline bool cost_shape_enabled() { return cost_shape() != CostShape::kMakespan; }

// Reshape a per-edge cost. Inputs are the two legs the global-assign sweep
// already separates: pickup_leg = get_h(agent_loc, first_pickup), and
// internal_chain = sum get_h over the agent-independent delivery legs (so the
// full makespan is pickup_leg + internal_chain). Pure; deterministic.
inline long long shaped_cost(CostShape shape, int k, long long pickup_leg,
                             long long internal_chain) {
    switch (shape) {
        case CostShape::kPickup:
            return pickup_leg;
        case CostShape::kPickupK:
            return static_cast<long long>(k) * pickup_leg + internal_chain;
        case CostShape::kMakespan:
        default:
            return pickup_leg + internal_chain;
    }
}

// ================================================ 2. SCHEDULER PICKUP BIAS ===

// Root/HCP-style scheduler congestion probe. This is distinct from
// congestion.h's rollout counter: scheduler congestion is a one-shot pressure
// field around agents' CURRENT cells, used to price pickup cells before task
// assignment. Default OFF; LORR_SCHED_CONG=on enables W=1 unless
// LORR_SCHED_CONG_W overrides it.
inline bool scheduler_congestion_enabled() {
    static const bool e = [] {
        const char* p = std::getenv("LORR_SCHED_CONG");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return e;
}

inline int scheduler_congestion_w() {
    if (!scheduler_congestion_enabled()) return 0;
    static const int w = [] {
        const char* p = std::getenv("LORR_SCHED_CONG_W");
        if (p == nullptr) return 1;
        const long v = std::strtol(p, nullptr, 10);
        return v < 0 ? 0 : static_cast<int>(v);
    }();
    return w;
}

class PickupPressure {
 public:
    PickupPressure() = default;
    explicit PickupPressure(std::vector<int> level) : level_(std::move(level)) {}

    int level(int cell) const {
        if (cell < 0 || static_cast<std::size_t>(cell) >= level_.size())
            return 0;
        return level_[static_cast<std::size_t>(cell)];
    }

    int size() const { return static_cast<int>(level_.size()); }

 private:
    std::vector<int> level_;
};

template <class Env>
inline PickupPressure make_pickup_pressure(const Env* env, int radius = 1) {
    if (env == nullptr || env->rows <= 0 || env->cols <= 0) return {};
    const int n = env->rows * env->cols;
    if (n <= 0 || static_cast<int>(env->map.size()) < n) return {};
    if (radius < 0) radius = 0;

    std::vector<int> level(static_cast<std::size_t>(n), 0);
    const int agents = std::min(env->num_of_agents,
                                static_cast<int>(env->curr_states.size()));
    for (int a = 0; a < agents; ++a) {
        const int loc = env->curr_states[a].location;
        if (loc < 0 || loc >= n) continue;
        const int r0 = loc / env->cols;
        const int c0 = loc % env->cols;
        for (int dr = -radius; dr <= radius; ++dr) {
            const int r = r0 + dr;
            if (r < 0 || r >= env->rows) continue;
            for (int dc = -radius; dc <= radius; ++dc) {
                const int c = c0 + dc;
                if (c < 0 || c >= env->cols) continue;
                const int cell = r * env->cols + c;
                if (env->map[cell] != 0) continue;
                ++level[static_cast<std::size_t>(cell)];
            }
        }
    }
    return PickupPressure(std::move(level));
}

inline bool is_narrow_cell(int rows, int cols, const std::vector<int>& map,
                           int loc) {
    const int n = rows * cols;
    if (rows <= 0 || cols <= 0 || loc < 0 || loc >= n ||
        static_cast<int>(map.size()) < n || map[loc] != 0) {
        return false;
    }

    const int row = loc / cols;
    const int col = loc % cols;
    int open_neighbors = 0;
    const int dr[4] = {-1, 0, 1, 0};
    const int dc[4] = {0, 1, 0, -1};
    for (int d = 0; d < 4; ++d) {
        const int nr = row + dr[d];
        const int nc = col + dc[d];
        if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
        if (map[nr * cols + nc] == 0) ++open_neighbors;
    }

    const bool at_edge = row == 0 || row == rows - 1 ||
                         col == 0 || col == cols - 1;
    return at_edge || open_neighbors <= 2;
}

inline int narrow_penalty() {
    static const int p = [] {
        const char* raw = std::getenv("LORR_NARROW_PENALTY");
        if (raw == nullptr) return 0;
        const long v = std::strtol(raw, nullptr, 10);
        return v < 0 ? 0 : static_cast<int>(v);
    }();
    return p;
}

inline bool narrow_penalty_enabled() { return narrow_penalty() > 0; }

inline long long pickup_bias_cost(int pressure_level, int pressure_w,
                                  bool is_narrow, int narrow_cost) {
    const long long congestion =
        static_cast<long long>(std::max(0, pressure_level)) *
        static_cast<long long>(std::max(0, pressure_w));
    return congestion + (is_narrow ? std::max(0, narrow_cost) : 0);
}

template <class Env>
inline long long assignment_pickup_bias(const Env* env,
                                        const PickupPressure& pressure,
                                        int pickup_cell) {
    const int pressure_w = scheduler_congestion_w();
    const int narrow_cost = narrow_penalty();
    if (pressure_w <= 0 && narrow_cost <= 0) return 0;
    const bool narrow =
        narrow_cost > 0 &&
        env != nullptr &&
        is_narrow_cell(env->rows, env->cols, env->map, pickup_cell);
    return pickup_bias_cost(pressure.level(pickup_cell), pressure_w, narrow,
                            narrow_cost);
}

// ========================================================= 3. EARLY-FINISH ===

// doubleZ-style final-leg reservation. The framework validator forbids
// changing an opened task before it completes, so this gate only chooses and
// reserves a next task while the agent is on its final leg; TaskScheduler.cpp
// applies that task once env->new_freeagents makes the agent legally free.
inline bool early_finish_enabled() {
    static const bool e = [] {
        const char* p = std::getenv("LORR_EARLY_FINISH");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return e;
}

inline int early_finish_dist() {
    if (!early_finish_enabled()) return 0;
    static const int d = [] {
        const char* p = std::getenv("LORR_EARLY_FINISH_D");
        if (p == nullptr) return 1;
        const long v = std::strtol(p, nullptr, 10);
        return v < 0 ? 0 : static_cast<int>(v);
    }();
    return d;
}

inline bool early_finish_candidate(int idx_next_loc, int loc_count,
                                   long long dist_to_finish, int max_dist) {
    return max_dist > 0 &&
           loc_count > 0 &&
           idx_next_loc >= 0 &&
           idx_next_loc + 1 == loc_count &&
           dist_to_finish >= 0 &&
           dist_to_finish <= max_dist;
}

// ============================================================= 4. TASK-AGE ===

// Root/UUUU-style urgency: older visible tasks get a cost discount. Default
// OFF because LoRR scores pure throughput, so this is an A/B-only lever.
inline bool task_age_enabled() {
    static const bool e = [] {
        const char* p = std::getenv("LORR_TASK_AGE");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return e;
}

inline int task_age_w() {
    if (!task_age_enabled()) return 0;
    static const int w = [] {
        const char* p = std::getenv("LORR_TASK_AGE_W");
        if (p == nullptr) return 1;
        const long v = std::strtol(p, nullptr, 10);
        return v < 0 ? 0 : static_cast<int>(v);
    }();
    return w;
}

inline long long task_age_discount(int now, int revealed, int weight) {
    if (weight <= 0 || revealed < 0 || now <= revealed) return 0;
    return static_cast<long long>(now - revealed) *
           static_cast<long long>(weight);
}

inline long long apply_task_age(long long cost, int now, int revealed,
                                int weight) {
    const long long adjusted = cost - task_age_discount(now, revealed, weight);
    return adjusted < 0 ? 0 : adjusted;
}

// =========================================================== 5. PER-CELL CAP ==

// THE per-cell-cap gate (LORR_PERCELL_CAP, default 0 = off). Read once. A
// negative value is treated as 0 (off). N>0 = at most N tasks sharing a
// first-pickup cell may be assigned per round.
inline int percell_cap() {
    static const int n = [] {
        const char* p = std::getenv("LORR_PERCELL_CAP");
        if (p == nullptr) return 0;
        const long v = std::strtol(p, nullptr, 10);
        return v < 0 ? 0 : static_cast<int>(v);
    }();
    return n;
}

inline bool percell_cap_enabled() { return percell_cap() > 0; }

// Round-local per-cell assignment counter (the global-assign sweep owns one).
// take() returns false (and counts nothing) when the cell already hit the cap;
// otherwise it increments and returns true. cap <= 0 => unlimited (always
// true), so the sweep can call it unconditionally.
class CellCap {
 public:
    explicit CellCap(int cap) : cap_(cap) {}
    bool take(int cell) {
        if (cap_ <= 0) return true;
        int& c = counts_[cell];
        if (c >= cap_) return false;
        ++c;
        return true;
    }
    int count(int cell) const {
        auto it = counts_.find(cell);
        return it == counts_.end() ? 0 : it->second;
    }

 private:
    int cap_;
    std::unordered_map<int, int> counts_;
};

// =========================================================== 6. MIN-COST FLOW =

// THE min-cost-flow gate (LORR_MINCOST_FLOW, opt-in default OFF). Strict
// three-token convention (on/1 -> true, off/0 / unset -> false). Read once.
inline bool mincost_flow_enabled() {
    static const bool e = [] {
        const char* p = std::getenv("LORR_MINCOST_FLOW");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return e;
}

// Above this smaller-dimension the cubic Hungarian risks the scheduler
// budget; fall back to the deterministic auction/greedy (see header).
constexpr int kHungarianMaxDim = 500;
// Above this many agent x cell candidate edges (t=0 burst) skip the full
// matrix entirely and go straight to the greedy bind (mirrors
// GlobalAssign::kBurstPairCap).
constexpr long long kBurstPairCap = 2000000;

// One agent->cell candidate edge for the auction/greedy fallback. Tie-break
// (cost, agent, cell) for bit-stable determinism (R5).
struct CellEdge {
    long long cost;
    int agent;
    int cell;
    bool operator<(const CellEdge& o) const {
        if (cost != o.cost) return cost < o.cost;
        if (agent != o.agent) return agent < o.agent;
        return cell < o.cell;
    }
};

// Anonymous min-cost-flow assignment over free (agent, pickup-cell) pairs.
//
//   env                 SharedEnvironment (curr_states, task_pool, map).
//   proposed_schedule   per-agent assignment to fill (sched[agent] = task_id).
//   free_agents/free_tasks  live free sets (MUTATED: assigned agents/tasks
//                       erased, mirroring the global-assign path).
//   endtime             scheduler-budget deadline.
//
// Returns the number of agents bound. Pure + deterministic (R5).
template <class Env>
inline int assign(Env* env, std::vector<int>& proposed_schedule,
                  std::unordered_set<int>& free_agents,
                  std::unordered_set<int>& free_tasks,
                  std::chrono::steady_clock::time_point endtime) {
    // Deterministic id order over the free sets (the unordered iteration order
    // is arbitrary; sorting makes every downstream tie reproducible — R5).
    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::sort(agents.begin(), agents.end());
    if (agents.empty() || free_tasks.empty()) return 0;

    // Group free tasks by first-pickup CELL. Per cell keep the task ids sorted
    // ascending so the cheapest-unused bind is deterministic; the cell list is
    // the distinct sorted pickup cells (the matrix columns).
    std::unordered_map<int, std::vector<int>> cell_tasks;
    {
        std::vector<int> tasks(free_tasks.begin(), free_tasks.end());
        std::sort(tasks.begin(), tasks.end());
        for (int tid : tasks) {
            auto tp = env->task_pool.find(tid);
            if (tp == env->task_pool.end() || tp->second.locations.empty())
                continue;
            cell_tasks[tp->second.locations[0]].push_back(tid);
        }
    }
    if (cell_tasks.empty()) return 0;

    std::vector<int> cells;
    cells.reserve(cell_tasks.size());
    for (const auto& kv : cell_tasks) cells.push_back(kv.first);
    std::sort(cells.begin(), cells.end());
    const int age_w = task_age_w();
    std::vector<int> cell_revealed(cells.size(), -1);
    for (std::size_t c = 0; c < cells.size(); ++c) {
        for (int tid : cell_tasks[cells[c]]) {
            const auto tp = env->task_pool.find(tid);
            if (tp == env->task_pool.end()) continue;
            const int revealed = tp->second.t_revealed;
            if (cell_revealed[c] < 0 || revealed < cell_revealed[c]) {
                cell_revealed[c] = revealed;
            }
        }
    }

    std::vector<int> agent_loc(agents.size());
    for (std::size_t i = 0; i < agents.size(); ++i) {
        agent_loc[i] = env->curr_states.at(agents[i]).location;
    }
    const PickupPressure pickup_pressure =
        scheduler_congestion_enabled() ? make_pickup_pressure(env, 1)
                                       : PickupPressure();

    const std::size_t R = agents.size();
    const std::size_t C = cells.size();

    // Bind agent index a (into `agents`) to cell index c (into `cells`):
    // pick the cheapest still-unused task in that cell, write the schedule,
    // erase both endpoints from the live free sets. Returns true on success.
    std::unordered_set<int> used_tasks;
    auto bind = [&](std::size_t a, std::size_t c) -> bool {
        const auto& ids = cell_tasks[cells[c]];
        int best_tid = -1;
        long long best_discount = -1;
        for (int tid : ids) {  // ids are ascending -> deterministic pick
            if (used_tasks.count(tid)) continue;
            if (age_w <= 0) {
                best_tid = tid;
                break;
            }
            const auto tp = env->task_pool.find(tid);
            if (tp == env->task_pool.end()) continue;
            const long long discount =
                task_age_discount(env->curr_timestep, tp->second.t_revealed,
                                  age_w);
            if (best_tid < 0 || discount > best_discount ||
                (discount == best_discount && tid < best_tid)) {
                best_tid = tid;
                best_discount = discount;
            }
        }
        if (best_tid < 0) return false;
        proposed_schedule[agents[a]] = best_tid;
        used_tasks.insert(best_tid);
        free_agents.erase(agents[a]);
        free_tasks.erase(best_tid);
        return true;
    };

    const long long pair_count =
        static_cast<long long>(R) * static_cast<long long>(C);
    const bool use_hungarian =
        pair_count <= kBurstPairCap &&
        static_cast<int>(std::min(R, C)) <= kHungarianMaxDim;

    int bound = 0;
    if (use_hungarian) {
        // Exact assignment. hungarian() needs rows <= cols; transpose when
        // agents outnumber cells so the result still maps agent -> cell.
        const bool transpose = R > C;
        const std::size_t rows = transpose ? C : R;
        const std::size_t cM = transpose ? R : C;
        std::vector<std::vector<long long>> cost(
            rows, std::vector<long long>(cM, 0));
        for (std::size_t i = 0; i < R; ++i) {
            if (std::chrono::steady_clock::now() > endtime) break;
            for (std::size_t j = 0; j < C; ++j) {
                const long long d =
                    apply_task_age(
                        DefaultPlanner::get_h(env, agent_loc[i], cells[j]) +
                            assignment_pickup_bias(env, pickup_pressure,
                                                   cells[j]),
                        env->curr_timestep, cell_revealed[j], age_w);
                if (transpose) cost[j][i] = d;
                else cost[i][j] = d;
            }
        }
        const std::vector<int> asg = Reassignment::hungarian(cost);
        for (std::size_t r = 0; r < asg.size(); ++r) {
            if (asg[r] < 0) continue;
            const std::size_t a = transpose ? static_cast<std::size_t>(asg[r])
                                            : r;
            const std::size_t c = transpose ? r
                                            : static_cast<std::size_t>(asg[r]);
            if (bind(a, c)) ++bound;
        }
        return bound;
    }

    // Auction / successive-shortest-path-style greedy fallback (deterministic):
    // build agent x cell edges, sort ascending, bind iff both endpoints free.
    // The burst guard skips materializing edges when the pair count explodes,
    // sweeping agents in id order and binding each to its cheapest free cell.
    if (pair_count > kBurstPairCap) {
        std::vector<char> cell_used(C, 0);
        for (std::size_t i = 0; i < R; ++i) {
            if (std::chrono::steady_clock::now() > endtime) break;
            std::size_t best_c = C;
            long long best_d = -1;
            for (std::size_t j = 0; j < C; ++j) {
                if (cell_used[j]) continue;
                const long long d =
                    apply_task_age(
                        DefaultPlanner::get_h(env, agent_loc[i], cells[j]) +
                            assignment_pickup_bias(env, pickup_pressure,
                                                   cells[j]),
                        env->curr_timestep, cell_revealed[j], age_w);
                if (best_c == C || d < best_d) {
                    best_d = d;
                    best_c = j;
                }
            }
            if (best_c != C && bind(i, best_c)) {
                cell_used[best_c] = 1;
                ++bound;
            }
        }
        return bound;
    }

    std::vector<CellEdge> edges;
    edges.reserve(static_cast<std::size_t>(pair_count));
    long long built = 0;
    for (std::size_t i = 0; i < R; ++i) {
        for (std::size_t j = 0; j < C; ++j) {
            if ((++built & 255) == 0 &&
                std::chrono::steady_clock::now() > endtime) {
                break;  // partial edge set still yields a valid partial bind
            }
            edges.push_back(CellEdge{
                apply_task_age(
                    DefaultPlanner::get_h(env, agent_loc[i], cells[j]) +
                        assignment_pickup_bias(env, pickup_pressure, cells[j]),
                    env->curr_timestep, cell_revealed[j], age_w),
                static_cast<int>(i), static_cast<int>(j)});
        }
        if (std::chrono::steady_clock::now() > endtime) break;
    }
    std::sort(edges.begin(), edges.end());

    std::vector<char> agent_used(R, 0), cell_used(C, 0);
    const int target = static_cast<int>(std::min(R, C));
    for (const CellEdge& e : edges) {
        if (bound >= target) break;
        if (agent_used[e.agent] || cell_used[e.cell]) continue;
        if (bind(static_cast<std::size_t>(e.agent),
                 static_cast<std::size_t>(e.cell))) {
            agent_used[e.agent] = 1;
            cell_used[e.cell] = 1;
            ++bound;
        }
    }
    return bound;
}

}  // namespace SchedExtras
}  // namespace DPFork
