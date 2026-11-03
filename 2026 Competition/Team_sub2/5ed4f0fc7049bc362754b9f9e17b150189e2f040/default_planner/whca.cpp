#include "whca.h"
#include "heuristics.h"
#include "pibt.h"
#include "utils.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <queue>
#include <unordered_map>
#include <vector>

namespace DefaultPlanner {
namespace whca {

namespace {

// Reservation table: cell at time t is "reserved" if some higher-priority
// agent's planned path passes through it. Use a sparse hash since most
// cells aren't reserved at most times.
//
// Key packs (cell, t) into a single int64. t ∈ [0, WHCA_WINDOW], so we
// shift cell by (WHCA_WINDOW + 1) bits — safe up to maps with ~2^53 cells
// which is way more than we'll ever see.
struct CellTime {
    std::uint64_t key;
    bool operator==(const CellTime& o) const noexcept { return key == o.key; }
};
struct CellTimeHash { std::size_t operator()(const CellTime& ct) const noexcept { return std::hash<std::uint64_t>()(ct.key); } };

inline std::uint64_t pack(int cell, int t) {
    return (static_cast<std::uint64_t>(cell) << 6) | static_cast<std::uint64_t>(t & 0x3F);
}

// Open-list state for the per-agent A*. Includes orientation so that
// the reservation table correctly tracks "agent occupies cell c at
// time t" — rotations don't change cell, FW does.
struct STNode {
    int cell;
    int ori;     // 0=E, 1=S, 2=W, 3=N
    int t;       // time offset, [0, WHCA_WINDOW]
    int g;       // ticks elapsed (== t)
    int h;       // estimated remaining cost to goal
    int parent;  // index in g_nodes; -1 for root
};

inline std::uint64_t pack_state(int cell, int ori, int t) {
    // 24 bits cell, 4 bits t, 2 bits ori — safe for maps under 16M cells.
    return (static_cast<std::uint64_t>(cell) << 6)
         | (static_cast<std::uint64_t>(t & 0xF) << 2)
         | static_cast<std::uint64_t>(ori & 0x3);
}

struct STNodeCmp {
    const std::vector<STNode>* nodes;
    bool operator()(int a, int b) const {
        const STNode& na = (*nodes)[a];
        const STNode& nb = (*nodes)[b];
        int fa = na.g + na.h, fb = nb.g + nb.h;
        if (fa != fb) return fa > fb;  // min-heap
        return na.h > nb.h;             // tiebreak: prefer lower h (more progress)
    }
};

// Per-call scratch storage; cleared at start of each step().
std::vector<STNode>                                                 g_nodes;
std::unordered_map<std::uint64_t, int>                              g_best_g;       // (cell, t) → best g seen
std::unordered_map<std::uint64_t, char>                             g_reserved;     // (cell, t) → 1 if reserved
// Per-agent planned path: planned_cells[i] = sequence of cells [t=0..K], t=0 is current location.
std::vector<std::vector<int>>                                       g_planned_paths;
// Parallel: orientation per tick.
std::vector<std::vector<int>>                                       g_planned_oris;

bool is_reserved(int cell, int t) {
    return g_reserved.count(pack(cell, t)) > 0;
}

void reserve(int cell, int t, int /*agent*/) {
    g_reserved[pack(cell, t)] = 1;
}

// Orientation-aware single-agent A*. Returns sequence of cells the
// agent occupies over time [0..t_max]. Rotations and waits keep the
// cell same; FW advances. So `out_path[t]` is the cell the agent
// occupies at time t (correctly for reservation purposes).
bool plan_one_agent(SharedEnvironment* env,
                    int /*agent_id*/,
                    int start_cell,
                    int start_ori,
                    int goal_cell,
                    std::vector<int>& out_path,
                    std::vector<int>& out_oris,
                    std::chrono::steady_clock::time_point deadline)
{
    out_path.clear();
    if (start_cell < 0) return false;

    g_nodes.clear();
    g_best_g.clear();

    const int cols = env->cols;
    const int N = (int)env->map.size();
    const int rows = N / cols;

    // Root.
    g_nodes.push_back({start_cell, start_ori, 0, 0,
                       (goal_cell >= 0) ? get_h(env, start_cell, goal_cell) : 0,
                       -1});

    STNodeCmp cmp{&g_nodes};
    std::priority_queue<int, std::vector<int>, STNodeCmp> open(cmp);
    open.push(0);
    g_best_g[pack_state(start_cell, start_ori, 0)] = 0;

    int goal_node = -1;
    int deepest_node = 0;
    int budget_check_counter = 0;

    // Offsets for orientations 0=E,1=S,2=W,3=N.
    const int OFFSETS[4] = {1, cols, -1, -cols};

    while (!open.empty()) {
        if ((++budget_check_counter & 0x3F) == 0) {
            if (std::chrono::steady_clock::now() >= deadline) break;
        }
        int cur_idx = open.top();
        open.pop();
        const STNode cur = g_nodes[cur_idx];

        if (cur.cell == goal_cell) {
            goal_node = cur_idx;
            break;
        }

        if (cur.t > g_nodes[deepest_node].t ||
            (cur.t == g_nodes[deepest_node].t && cur.h < g_nodes[deepest_node].h)) {
            deepest_node = cur_idx;
        }

        if (cur.t >= WHCA_WINDOW) continue;

        const int nt = cur.t + 1;

        // Generate 4 successor actions: FW, CR, CCR, W.
        // FW: move forward in current orientation if cell is free.
        {
            int fwd_cell = cur.cell + OFFSETS[cur.ori];
            int fr = fwd_cell / cols, fc = fwd_cell % cols;
            int dr = std::abs(fr - cur.cell / cols);
            int dc = std::abs(fc - cur.cell % cols);
            if (fwd_cell >= 0 && fwd_cell < N && (dr + dc == 1) && env->map[fwd_cell] == 0) {
                bool blocked = is_reserved(fwd_cell, nt);
                // Edge swap: another agent at fwd_cell now, planning to come here.
                if (!blocked && is_reserved(fwd_cell, cur.t) && is_reserved(cur.cell, nt)) blocked = true;
                if (!blocked) {
                    std::uint64_t key = pack_state(fwd_cell, cur.ori, nt);
                    auto it = g_best_g.find(key);
                    if (it == g_best_g.end() || it->second > nt) {
                        g_best_g[key] = nt;
                        int h = (goal_cell >= 0) ? get_h(env, fwd_cell, goal_cell) : 0;
                        g_nodes.push_back({fwd_cell, cur.ori, nt, nt, h, cur_idx});
                        open.push((int)g_nodes.size() - 1);
                    }
                }
            }
        }
        // CR (turn right, +1 mod 4), CCR (turn left, +3 mod 4), W (wait).
        // All keep cell the same; reservation needs cur.cell at nt.
        if (!is_reserved(cur.cell, nt)) {
            const int rot_oris[3] = {(cur.ori + 1) & 3, (cur.ori + 3) & 3, cur.ori};
            for (int ro : rot_oris) {
                std::uint64_t key = pack_state(cur.cell, ro, nt);
                auto it = g_best_g.find(key);
                if (it == g_best_g.end() || it->second > nt) {
                    g_best_g[key] = nt;
                    int h = (goal_cell >= 0) ? get_h(env, cur.cell, goal_cell) : 0;
                    g_nodes.push_back({cur.cell, ro, nt, nt, h, cur_idx});
                    open.push((int)g_nodes.size() - 1);
                }
            }
        }
    }

    int leaf = (goal_node >= 0) ? goal_node : deepest_node;
    if (leaf < 0 || g_nodes[leaf].t == 0) {
        out_path.push_back(start_cell);
        out_oris.push_back(start_ori);
        return false;
    }
    std::vector<int> rev_cell, rev_ori;
    int idx = leaf;
    while (idx >= 0) {
        rev_cell.push_back(g_nodes[idx].cell);
        rev_ori.push_back(g_nodes[idx].ori);
        idx = g_nodes[idx].parent;
    }
    std::reverse(rev_cell.begin(), rev_cell.end());
    std::reverse(rev_ori.begin(), rev_ori.end());
    out_path = std::move(rev_cell);
    out_oris = std::move(rev_ori);
    return goal_node >= 0;
}

}  // namespace

void initialize(SharedEnvironment* env) {
    g_planned_paths.assign(env->num_of_agents, {});
}

void step(
    SharedEnvironment* env,
    std::vector<State>& prev_states,
    std::vector<State>& next_states,
    std::vector<int>& /*prev_decision*/,
    std::vector<int>& /*decision*/,
    std::vector<bool>& /*occupied*/,
    TrajLNS& lns,
    std::vector<double>& local_priority,
    std::vector<Action>& one_step_actions,
    int time_budget_ms)
{
    const int n = env->num_of_agents;
    if ((int)g_planned_paths.size() != n) g_planned_paths.assign(n, {});
    g_reserved.clear();

    // Priority-sorted order — descending priority first.
    std::vector<int> order(n);
    for (int i = 0; i < n; ++i) order[i] = i;
    std::sort(order.begin(), order.end(),
              [&](int a, int b) { return local_priority[a] > local_priority[b]; });

    one_step_actions.assign(n, Action::W);

    // Reserve every agent's CURRENT cell at t=0 — agents are physically
    // there now and no one else can occupy that cell this tick.
    for (int i = 0; i < n; ++i) {
        int loc = prev_states[i].location;
        if (loc >= 0) reserve(loc, 0, i);
    }

    const auto t_start = std::chrono::steady_clock::now();
    const int budget_ms = (time_budget_ms > 0) ? time_budget_ms : 100;
    const auto deadline = t_start + std::chrono::milliseconds(budget_ms);
    // Per-agent fair share of budget, plus a soft cap.
    const int per_agent_us = std::max(50, (budget_ms * 1000) / std::max(1, n));

    std::vector<int> path;
    std::vector<int> path_oris;
    int planned_count = 0;
    int fallback_count = 0;

    for (int agent : order) {
        if (std::chrono::steady_clock::now() >= deadline) {
            int loc = prev_states[agent].location;
            for (int t = 1; t <= WHCA_WINDOW; ++t) reserve(loc, t, agent);
            next_states[agent] = State(loc, /*timestep=*/0, prev_states[agent].orientation);
            one_step_actions[agent] = Action::W;
            continue;
        }
        int start = prev_states[agent].location;
        int goal  = lns.tasks[agent];
        if (start < 0 || goal < 0 || start == goal) {
            for (int t = 1; t <= WHCA_WINDOW; ++t) reserve(start, t, agent);
            next_states[agent] = State(start, 0, prev_states[agent].orientation);
            one_step_actions[agent] = Action::W;
            continue;
        }

        auto agent_deadline = std::chrono::steady_clock::now()
            + std::chrono::microseconds(per_agent_us);
        if (agent_deadline > deadline) agent_deadline = deadline;

        bool reached_goal = plan_one_agent(env, agent, start,
                                            prev_states[agent].orientation,
                                            goal, path, path_oris, agent_deadline);
        (void)reached_goal;

        if (path.size() < 2) {
            // Greedy fallback regressed (172 → 87 on room). Pure wait.
            for (int t = 1; t <= WHCA_WINDOW; ++t) reserve(start, t, agent);
            next_states[agent] = State(start, 0, prev_states[agent].orientation);
            one_step_actions[agent] = Action::W;
            fallback_count++;
            continue;
        }

        // Session 27 finding: removing padding regresses room from 172
        // to 111. Padding prevents chase-patterns where agents step into
        // the path-end cell of higher-priority agents. Keep full padding.
        for (int t = 0; t < (int)path.size() && t <= WHCA_WINDOW; ++t) {
            reserve(path[t], t, agent);
        }
        int last = path.back();
        for (int t = (int)path.size(); t <= WHCA_WINDOW; ++t) {
            reserve(last, t, agent);
        }

        // Emit action based on (cell,ori) transition from t=0 to t=1.
        int next_cell = path[1];
        int next_ori  = path_oris[1];
        int prev_ori  = prev_states[agent].orientation;
        Action a;
        int new_ori = prev_ori;
        if (next_cell != start) {
            a = Action::FW;  // location changed → FW (orientation already matches direction)
            new_ori = next_ori;
        } else if (next_ori == ((prev_ori + 1) & 3)) {
            a = Action::CR;
            new_ori = next_ori;
        } else if (next_ori == ((prev_ori + 3) & 3)) {
            a = Action::CCR;
            new_ori = next_ori;
        } else {
            a = Action::W;
        }
        int actual_next_loc = (a == Action::FW) ? next_cell : start;
        next_states[agent] = State(actual_next_loc, 0, new_ori);
        one_step_actions[agent] = a;
        planned_count++;
        g_planned_paths[agent] = path;
    }

    (void)planned_count;
    (void)fallback_count;
}

}  // namespace whca
}  // namespace DefaultPlanner
