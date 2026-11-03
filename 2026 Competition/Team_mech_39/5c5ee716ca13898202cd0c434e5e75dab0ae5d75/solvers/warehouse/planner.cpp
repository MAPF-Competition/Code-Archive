#include "warehouse/planner.hpp"

#include "planner.h"
#include "TrajLNS.h"
#include "flow.h"
#include "search.h"
#include "heuristics.h"
#include "pibt.h"
#include "utils.h"
#include "const.h"
#include "Memory.h"
#include "Types.h"
#include "SharedEnv.h"
#include "ActionModel.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <unordered_set>
#include <vector>

namespace warehouse {
namespace {

inline double env_double(const char* k, double d) { const char* v = std::getenv(k); return v ? std::atof(v) : d; }
inline int    env_int(const char* k, int d)       { const char* v = std::getenv(k); return v ? std::atoi(v) : d; }
inline bool   env_set(const char* k)              { const char* v = std::getenv(k); return v && std::strcmp(v, "0") != 0; }

bool                              g_ready      = false;
bool                              g_ring_on    = true;
double                            g_cpu_scale  = 1.0;

std::vector<int>                  g_decision;
std::vector<int>                  g_prev_decision;
std::vector<double>               g_p;
std::vector<double>               g_p_copy;
std::vector<State>                g_prev_states;
std::vector<State>                g_next_states;
std::vector<int>                  g_ids;
std::vector<bool>                 g_occupied;
std::vector<DefaultPlanner::DCR>  g_decided;
std::vector<bool>                 g_checked;
std::vector<bool>                 g_require_guide_path;
std::vector<int>                  g_dummy_goals;
std::mt19937                      g_mt1;
DefaultPlanner::TrajLNS           lns;

struct Ring {
    std::vector<int> cyclic_cells;
    int  size       = 0;
    int  cap        = 0;
    int  admit_cap  = 0;
    int  gap_min    = 2;
    int  stuck_windows = 0;
    bool boarding_open = false;
    bool disabled      = false;
    bool seeded        = false;
    int  closed_streak = 0;
    int  cooldown      = 0;
};

std::vector<Ring> g_rings;
std::vector<int>  g_ring_id;
std::vector<int>  g_ring_next_dir;
int               g_seed_M     = 6;
int               g_window_ticks = 1;

bool                       g_cag_on     = false;
bool                       g_cag_drain  = true;
bool                       g_cag_parity = true;
int                        g_ow_delta   = 6;
std::vector<unsigned char> g_pl_incore;
std::vector<int>           g_aisle_dir;
std::vector<int>           g_hold_of;
std::vector<int>           g_holdcells;
bool                       g_ow_seeded = false;

bool                       g_grid_on    = false;
int                        g_grid_delta = 8;
std::vector<int>           g_hwy_dir;
bool                       g_grid_seeded = false;

inline bool pl_in_core(int loc) {
    return loc >= 0 && loc < (int)g_pl_incore.size() && g_pl_incore[loc] != 0;
}

inline int step_dir(int from, int to, int cols) {
    const int diff = to - from;
    if (diff == 1)     return 0;
    if (diff == cols)  return 1;
    if (diff == -1)    return 2;
    if (diff == -cols) return 3;
    return -1;
}

void build_rings(SharedEnvironment* env) {
    const int rows = env->rows, cols = env->cols;
    g_rings.clear();
    g_ring_id.assign((size_t)rows * cols, -1);
    g_ring_next_dir.assign((size_t)rows * cols, -1);
    if (!g_ring_on || rows < 6 || cols < 6) return;

    auto is_free = [&](int r, int c) -> bool {
        if (r < 0 || c < 0 || r >= rows || c >= cols) return false;
        return env->map[(size_t)r * cols + c] == 0;
    };
    auto cell = [&](int r, int c) { return r * cols + c; };

    const int run_min = std::max(8, rows / 3);
    std::vector<int> aisles;
    for (int c = 0; c < cols; ++c) {
        int best = 0, cur = 0;
        for (int r = 0; r < rows; ++r) {
            if (is_free(r, c)) { if (++cur > best) best = cur; }
            else cur = 0;
        }
        if (best >= run_min) aisles.push_back(c);
    }
    if (aisles.size() < 2) return;

    double ring_fraction = env_double("WAREHOUSE_RING_FRACTION", 0.40);
    if (ring_fraction < 0.0) ring_fraction = 0.0;
    if (ring_fraction > 1.0) ring_fraction = 1.0;
    double cap_frac = env_double("WAREHOUSE_RING_CAPFRAC", 0.65);
    if (cap_frac < 0.05) cap_frac = 0.05;
    if (cap_frac > 0.95) cap_frac = 0.95;
    int gap_min       = std::max(1, env_int("WAREHOUSE_RING_GAPMIN", 2));
    int min_height    = std::max(4, env_int("WAREHOUSE_RING_MINH", 6));
    int max_aisle_gap = std::max(2, env_int("WAREHOUSE_RING_MAXW", 20));

    int leg_row_budget = std::max(2, (int)(0.15 * rows));

    std::vector<std::pair<int,int>> pairs;
    for (size_t k = 0; k + 1 < aisles.size(); k += 2) {
        int aL = aisles[k], aR = aisles[k + 1];
        if (aR - aL >= 2 && aR - aL <= max_aisle_gap) pairs.emplace_back(aL, aR);
    }
    if (pairs.empty()) return;

    int num_loops = (int)std::lround(ring_fraction * (double)aisles.size());
    if (num_loops < 1) num_loops = 1;
    if (num_loops > (int)pairs.size()) num_loops = (int)pairs.size();
    const double stride = (double)pairs.size() / (double)num_loops;

    auto row_span_free = [&](int r, int cL, int cR) -> bool {
        for (int c = cL; c <= cR; ++c) if (!is_free(r, c)) return false;
        return true;
    };

    std::unordered_set<int> leg_rows;

    for (int li = 0; li < num_loops; ++li) {
        int pi = (int)(li * stride);
        if (pi >= (int)pairs.size()) break;
        const int aL = pairs[pi].first, aR = pairs[pi].second;

        int best_lo = -1, best_hi = -1, cur_lo = -1;
        for (int r = 0; r <= rows; ++r) {
            const bool ok = (r < rows) && is_free(r, aL) && is_free(r, aR);
            if (ok) { if (cur_lo < 0) cur_lo = r; }
            else {
                if (cur_lo >= 0) {
                    if (best_lo < 0 || (r - 1 - cur_lo) > (best_hi - best_lo)) { best_lo = cur_lo; best_hi = r - 1; }
                    cur_lo = -1;
                }
            }
        }
        if (best_lo < 0) continue;

        int rT = -1, rB = -1;
        for (int r = best_lo; r <= best_hi; ++r) if (row_span_free(r, aL, aR)) { rT = r; break; }
        for (int r = best_hi; r >= best_lo; --r) if (row_span_free(r, aL, aR)) { rB = r; break; }
        if (rT < 0 || rB < 0 || rB - rT < min_height) continue;

        std::vector<int> cyc;
        cyc.reserve((size_t)(2 * (aR - aL) + 2 * (rB - rT)));
        for (int c = aL; c <  aR; ++c) cyc.push_back(cell(rT, c));
        for (int r = rT; r <  rB; ++r) cyc.push_back(cell(r, aR));
        for (int c = aR; c >  aL; --c) cyc.push_back(cell(rB, c));
        for (int r = rB; r >  rT; --r) cyc.push_back(cell(r, aL));

        bool ok = cyc.size() >= 4;
        for (size_t i = 0; ok && i < cyc.size(); ++i) {
            int c = cyc[i];
            if (c < 0 || c >= (int)g_ring_id.size() || env->map[c] != 0 || g_ring_id[c] != -1) ok = false;
            if (ok && step_dir(c, cyc[(i + 1) % cyc.size()], cols) < 0) ok = false;
        }
        if (!ok) continue;

        std::unordered_set<int> trial = leg_rows;
        trial.insert(rT); trial.insert(rB);
        if ((int)trial.size() > leg_row_budget) continue;
        leg_rows.swap(trial);

        Ring R;
        R.cyclic_cells = std::move(cyc);
        R.size      = (int)R.cyclic_cells.size();
        R.gap_min   = gap_min;
        R.cap       = std::max(1, (int)(cap_frac * (double)R.size));
        R.admit_cap = std::max(1, std::min(R.cap, R.size / gap_min));
        const int t_fail_ticks = 10 * (2 * R.size + 8);
        R.stuck_windows = std::max(1, t_fail_ticks / std::max(1, g_window_ticks));
        const int rid = (int)g_rings.size();
        for (size_t i = 0; i < R.cyclic_cells.size(); ++i) {
            int c = R.cyclic_cells[i];
            g_ring_id[c]       = rid;
            g_ring_next_dir[c] = step_dir(c, R.cyclic_cells[(i + 1) % R.cyclic_cells.size()], cols);
        }
        g_rings.push_back(std::move(R));
    }

    if (env_set("WAREHOUSE_RING_DEBUG")) {
        long total = 0; for (auto& R : g_rings) total += R.size;
        std::fprintf(stderr, "[warehouse/ring] aisles=%zu pairs=%zu rings=%zu cells=%ld seedM=%d\n",
                     aisles.size(), pairs.size(), g_rings.size(), total, g_seed_M);
    }
}

void apply_seed(Ring& R, int delta) {
    for (int c : R.cyclic_cells) {
        int d = g_ring_next_dir[c];
        if (d >= 0) lns.flow[c].d[d] += delta;
    }
}

void ring_admission_and_seed(SharedEnvironment* env) {
    if (!g_ring_on || g_rings.empty()) return;
    const int N = env->num_of_agents;

    std::vector<int> occ(g_rings.size(), 0);
    for (int a = 0; a < N; ++a) {
        int loc = env->curr_states[a].location;
        if (loc >= 0 && loc < (int)g_ring_id.size()) {
            int rid = g_ring_id[loc];
            if (rid >= 0) ++occ[rid];
        }
    }

    for (size_t i = 0; i < g_rings.size(); ++i) {
        Ring& R = g_rings[i];
        if (R.disabled) {
            if (--R.cooldown <= 0) { R.disabled = false; R.closed_streak = 0; }
        }

        const int reopen_cap = std::max(1, (R.admit_cap * 17) / 20);
        bool want_open = false;
        if (!R.disabled) {
            want_open = R.seeded ? (occ[i] < R.admit_cap) : (occ[i] <= reopen_cap);
            if (want_open) R.closed_streak = 0;
            else {
                ++R.closed_streak;
                if (R.closed_streak >= R.stuck_windows) {
                    R.disabled = true;
                    R.cooldown = std::max(1, R.stuck_windows / 2);
                    R.closed_streak = 0;
                    want_open = false;
                }
            }
        }
        R.boarding_open = want_open;

        if (R.boarding_open && !R.seeded)      { apply_seed(R, +g_seed_M); R.seeded = true; }
        else if (!R.boarding_open && R.seeded) { apply_seed(R, -g_seed_M); R.seeded = false; }
    }
}

void classify_geometry_cag(SharedEnvironment* env) {
    const int rows = env->rows, cols = env->cols;
    const int ncell = rows * cols;
    g_pl_incore.assign(ncell, 0);
    g_aisle_dir.assign(ncell, -1);
    g_hold_of.assign(ncell, -1);
    g_holdcells.clear();

    auto wall = [&](int r, int c) -> bool {
        return r >= 0 && c >= 0 && r < rows && c < cols && env->map[(size_t)r * cols + c] != 0;
    };
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c) {
            const int id = r * cols + c;
            if (env->map[id] != 0) continue;
            const bool aisle = wall(r, c - 1) && wall(r, c + 1);
            if (wall(r - 1, c) || wall(r + 1, c) || aisle) g_pl_incore[id] = 1;
        }

    std::vector<int> aisle_cols;
    for (int c = 1; c + 1 < cols; ++c) {
        bool any = false;
        for (int r = 0; r < rows && !any; ++r) {
            const int id = r * cols + c;
            if (env->map[id] == 0 && wall(r, c - 1) && wall(r, c + 1)) any = true;
        }
        if (any) aisle_cols.push_back(c);
    }
    for (size_t k = 0; k < aisle_cols.size(); ++k) {
        const int c = aisle_cols[k];
        const int dir = (k % 2 == 0) ? 3  : 1 ;
        for (int r = 0; r < rows; ++r) {
            const int id = r * cols + c;
            if (env->map[id] == 0 && wall(r, c - 1) && wall(r, c + 1)) g_aisle_dir[id] = dir;
        }
    }

    g_hwy_dir.assign(ncell, -1);
    std::vector<int> hwy_rows;
    for (int r = 0; r < rows; ++r) {
        int nf = 0;
        for (int c = 0; c < cols; ++c) if (env->map[(size_t)r * cols + c] == 0) ++nf;
        if (nf > cols / 2) hwy_rows.push_back(r);
    }
    for (size_t k = 0; k < hwy_rows.size(); ++k) {
        const int r = hwy_rows[k];
        const int dir = (k % 2 == 0) ? 0  : 2 ;
        for (int c = 0; c < cols; ++c) {
            const int id = r * cols + c;
            if (env->map[id] == 0) g_hwy_dir[id] = dir;
        }
    }

    const int stride = std::max(4, cols / 60);
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; c += stride) {
            const int id = r * cols + c;
            if (env->map[id] == 0 && !g_pl_incore[id]) g_holdcells.push_back(id);
        }
    if (g_holdcells.size() > 180) {
        const int step = (int)(g_holdcells.size() / 150) + 1;
        std::vector<int> keep;
        for (size_t i = 0; i < g_holdcells.size(); i += step) keep.push_back(g_holdcells[i]);
        g_holdcells.swap(keep);
    }
    if (g_holdcells.empty())
        for (int id = 0; id < ncell && g_holdcells.empty(); ++id)
            if (env->map[id] == 0 && !g_pl_incore[id]) g_holdcells.push_back(id);

    std::vector<int> q; q.reserve(ncell);
    for (int h : g_holdcells) { g_hold_of[h] = h; q.push_back(h); }
    size_t head = 0;
    const int dxy[4] = {1, cols, -1, -cols};
    while (head < q.size()) {
        const int u = q[head++];
        const int uc = u % cols;
        for (int k = 0; k < 4; ++k) {
            if (k == 0 && uc + 1 >= cols) continue;
            if (k == 2 && uc == 0)        continue;
            const int v = u + dxy[k];
            if (v < 0 || v >= ncell) continue;
            if (env->map[v] != 0 || g_hold_of[v] != -1) continue;
            g_hold_of[v] = g_hold_of[u];
            q.push_back(v);
        }
    }
}

void apply_parity_oneway(int delta) {
    for (int c = 0; c < (int)g_aisle_dir.size(); ++c) {
        const int d = g_aisle_dir[c];
        if (d >= 0) lns.flow[c].d[d] += delta;
    }
}

void apply_grid_oneway(int delta) {
    for (int c = 0; c < (int)g_aisle_dir.size(); ++c) {
        const int d = g_aisle_dir[c];
        if (d >= 0) lns.flow[c].d[d] += delta;
    }
    for (int c = 0; c < (int)g_hwy_dir.size(); ++c) {
        const int d = g_hwy_dir[c];
        if (d >= 0) lns.flow[c].d[d] += delta;
    }
}

inline double drain_tier_bonus(SharedEnvironment* env, int i) {
    if (!g_cag_on || !g_cag_drain) return 0.0;
    const int loc = env->start_states[i].location;
    const bool incore = pl_in_core(loc);
    const bool busy   = !env->goal_locations[i].empty();
    double tier;
    if (incore && !busy)      tier = 5.0;
    else if (incore && busy)  tier = 4.0;
    else if (!incore && busy) tier = 3.0;
    else                      tier = 1.0;
    return tier * 1e6;
}

State rollout_next_state(const State& state, Action action, const SharedEnvironment* env) {
    State next = state;
    next.timestep = state.timestep + 1;
    if (action == Action::CR)  { next.orientation = (state.orientation + 1) % 4; return next; }
    if (action == Action::CCR) { next.orientation = (state.orientation + 3) % 4; return next; }
    if (action != Action::FW) return next;
    int delta = 0;
    if (state.orientation == 0) delta = 1;
    if (state.orientation == 1) delta = env->cols;
    if (state.orientation == 2) delta = -1;
    if (state.orientation == 3) delta = -env->cols;
    int next_loc = state.location + delta;
    if (next_loc >= 0 && next_loc < (int)env->map.size() &&
        DefaultPlanner::validateMove(state.location, next_loc, env))
        next.location = next_loc;
    return next;
}

void initialize_dummy_goals_if_needed(SharedEnvironment* env) {
    if (env->curr_timestep != 0) return;
    g_dummy_goals.resize(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; ++i)
        g_dummy_goals[i] = env->start_states[i].location;
}

void setup_episode_state(SharedEnvironment* env, TimePoint flow_end_time,
                         std::vector<double>& local_priority) {
    g_prev_decision.clear();
    g_prev_decision.resize(env->map.size(), -1);
    for (int i = 0; i < env->num_of_agents; ++i) {
        if (std::chrono::steady_clock::now() < flow_end_time) {
            for (size_t j = 0; j < env->goal_locations[i].size(); ++j) {
                int goal_loc = env->goal_locations[i][j].first;
                if (lns.heuristics.find(goal_loc) == lns.heuristics.end() ||
                    lns.heuristics[goal_loc].empty())
                    DefaultPlanner::init_heuristic(lns.heuristics[goal_loc], env, goal_loc);
            }
        }

        if (env->goal_locations[i].empty()) {
            int dg = g_dummy_goals[i];
            if (g_cag_on) {
                const int loc = env->start_states[i].location;
                if (pl_in_core(loc) && loc < (int)g_hold_of.size() && g_hold_of[loc] >= 0)
                    dg = g_hold_of[loc];
            }
            lns.tasks[i] = dg;
            local_priority[i] = g_p_copy[i];
        } else {
            lns.tasks[i] = env->goal_locations[i].front().first;
        }

        g_require_guide_path[i] = false;
        if (lns.trajs[i].empty() || lns.trajs[i].back() != lns.tasks[i])
            g_require_guide_path[i] = true;

        g_prev_states[i] = env->start_states[i];
        g_next_states[i] = State();
        g_prev_decision[env->start_states[i].location] = i;
        if (g_decided[i].loc == -1)
            g_decided[i].loc = env->start_states[i].location;
        if (g_prev_states[i].location == g_decided[i].loc)
            g_decided[i].state = DefaultPlanner::DONE::DONE;
        if (g_decided[i].state == DefaultPlanner::DONE::NOT_DONE) {
            g_decision[g_decided[i].loc] = i;
            g_next_states[i] = State(g_decided[i].loc, -1, -1);
        }

        if (g_require_guide_path[i])
            local_priority[i] = g_p_copy[i];
        else if (!env->goal_locations[i].empty())
            local_priority[i] = local_priority[i] + 1;

        if (!env->goal_locations[i].empty() &&
            lns.neighbors[env->start_states[i].location].size() == 1)
            local_priority[i] = local_priority[i] + 10;
    }
}

void update_guide_paths_once(SharedEnvironment* env, TimePoint flow_end_time) {
    ring_admission_and_seed(env);

    for (int i = 0; i < env->num_of_agents; ++i) {
        if (std::chrono::steady_clock::now() > flow_end_time) break;
        if (g_require_guide_path[i]) {
            DefaultPlanner::Traj old_traj = lns.trajs[i];
            if (!lns.trajs[i].empty()) DefaultPlanner::remove_traj(lns, i);
            if (!DefaultPlanner::update_traj(lns, i, &flow_end_time)) {
                lns.trajs[i] = old_traj;
                if (!old_traj.empty()) DefaultPlanner::add_traj(lns, i);
                break;
            }
        }
    }

    std::unordered_set<int> updated;
    DefaultPlanner::frank_wolfe(lns, updated, flow_end_time);
}

void refresh_step_state(SharedEnvironment* env, std::vector<double>& local_priority) {
    g_prev_decision.clear();
    g_prev_decision.resize(env->map.size(), -1);
    for (int i = 0; i < env->num_of_agents; ++i) {
        if (env->goal_locations[i].empty()) {
            int dg = g_dummy_goals[i];
            if (g_cag_on) {
                const int loc = env->start_states[i].location;
                if (pl_in_core(loc) && loc < (int)g_hold_of.size() && g_hold_of[loc] >= 0)
                    dg = g_hold_of[loc];
            }
            lns.tasks[i] = dg;
            local_priority[i] = g_p_copy[i];
        } else {
            lns.tasks[i] = env->goal_locations[i].front().first;
            local_priority[i] = local_priority[i] + 1;
        }
        g_prev_states[i] = env->start_states[i];
        g_next_states[i] = State();
        g_prev_decision[env->start_states[i].location] = i;
        if (g_prev_states[i].location == g_decided[i].loc)
            g_decided[i].state = DefaultPlanner::DONE::DONE;
        if (g_decided[i].state == DefaultPlanner::DONE::NOT_DONE) {
            g_decision[g_decided[i].loc] = i;
            g_next_states[i] = State(g_decided[i].loc, -1, -1);
        }
        if (!env->goal_locations[i].empty() &&
            lns.neighbors[env->start_states[i].location].size() == 1)
            local_priority[i] = local_priority[i] + 10;
    }
}

void run_pibt_once(SharedEnvironment* env, std::vector<double>& local_priority,
                   std::vector<Action>& one_step_actions) {

    static std::vector<double> sort_key;
    if ((int)sort_key.size() != env->num_of_agents) sort_key.assign(env->num_of_agents, 0.0);
    for (int i = 0; i < env->num_of_agents; ++i)
        sort_key[i] = local_priority[i] + drain_tier_bonus(env, i);
    std::sort(g_ids.begin(), g_ids.end(),
              [&](int a, int b) { return sort_key[a] > sort_key[b]; });
    std::fill(g_occupied.begin(), g_occupied.end(), false);

    for (int i : g_ids) {
        if (g_decided[i].state == DefaultPlanner::DONE::NOT_DONE) continue;
        if (g_next_states[i].location == -1)
            DefaultPlanner::causalPIBT(i, -1, g_prev_states, g_next_states,
                                       g_prev_decision, g_decision, g_occupied, lns);
    }

    one_step_actions.resize(env->num_of_agents);
    for (int id : g_ids) {
        if (g_next_states[id].location != -1)
            g_decision[g_next_states[id].location] = -1;
        if (g_next_states[id].location >= 0)
            g_decided[id] = DefaultPlanner::DCR({g_next_states[id].location,
                                                 DefaultPlanner::DONE::NOT_DONE});
        one_step_actions[id] = DefaultPlanner::getAction(g_prev_states[id], g_decided[id].loc, env);
        g_checked[id] = false;
    }

    for (int id = 0; id < env->num_of_agents; ++id) {
        if (!g_checked[id] && one_step_actions[id] == Action::FW)
            DefaultPlanner::moveCheck(id, g_checked, g_decided, one_step_actions, g_prev_decision);
    }

    g_prev_states = g_next_states;
}

void append_actions_and_rollout(SharedEnvironment* env, std::vector<std::vector<Action>>& actions,
                                const std::vector<Action>& one_step_actions) {
    for (int aid = 0; aid < env->num_of_agents; ++aid)
        actions[aid].push_back(one_step_actions[aid]);
    std::vector<State> rolled(env->num_of_agents);
    for (int aid = 0; aid < env->num_of_agents; ++aid)
        rolled[aid] = rollout_next_state(env->start_states[aid], one_step_actions[aid], env);
    env->start_states = rolled;
    env->curr_timestep += 1;
}

}

void plan_initialize(int time_limit_ms, SharedEnvironment* env) {

    DefaultPlanner::initialize(time_limit_ms, env);

    g_ready = false;
    if (env == nullptr || env->num_of_agents <= 0) return;

    g_ring_on   = !env_set("WAREHOUSE_RING_OFF");
    g_cpu_scale = env_double("LORR_CPU_SCALE", 1.0);
    if (g_cpu_scale <= 0.0) g_cpu_scale = 1.0;
    g_seed_M = env_int("WAREHOUSE_RING_BOARD_DELTA", 4);
    if (g_seed_M < 1)   g_seed_M = 1;
    if (g_seed_M > 400) g_seed_M = 400;

    { const char* cv = std::getenv("WAREHOUSE_CAG");
      g_cag_on = !(cv && std::strcmp(cv, "0") == 0) && !std::getenv("WAREHOUSE_CAG_OFF"); }
    g_cag_drain  = env_set("WAREHOUSE_CAG_DRAIN");
    g_cag_parity = env_set("WAREHOUSE_CAG_PARITY");
    g_ow_delta   = env_int("WAREHOUSE_OW_DELTA", 6);
    if (g_ow_delta < 1)  g_ow_delta = 1;
    if (g_ow_delta > 50) g_ow_delta = 50;
    g_ow_seeded = false;

    if (g_cag_on && g_cag_parity) g_ring_on = false;

    { const char* cv = std::getenv("WAREHOUSE_GRID");
      g_grid_on = !(cv && std::strcmp(cv, "0") == 0) && !std::getenv("WAREHOUSE_GRID_OFF"); }
    g_grid_delta = env_int("WAREHOUSE_GRID_DELTA", 8);
    if (g_grid_delta < 1)  g_grid_delta = 1;
    if (g_grid_delta > 50) g_grid_delta = 50;
    g_grid_seeded = false;
    if (g_grid_on) { g_ring_on = false; g_cag_on = true; }

    {
        int denom = env->action_time * env->max_counter;
        if (denom <= 0) denom = 1;
        g_window_ticks = env->min_planner_communication_time / denom + 1;
        if (g_window_ticks < 1) g_window_ticks = 1;
    }

    g_p.resize(env->num_of_agents);
    g_decision.assign(env->map.size(), -1);
    g_prev_decision.assign(env->map.size(), -1);
    g_prev_states.resize(env->num_of_agents);
    g_next_states.resize(env->num_of_agents);
    g_decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));
    g_occupied.assign(env->map.size(), false);
    g_checked.assign(env->num_of_agents, false);
    g_require_guide_path.assign(env->num_of_agents, false);
    g_ids.resize(env->num_of_agents);
    for (int i = 0; i < (int)g_ids.size(); ++i) g_ids[i] = i;

    new (&lns) DefaultPlanner::TrajLNS(env, DefaultPlanner::global_heuristictable,
                                       DefaultPlanner::global_neighbors);
    lns.init_mem();

    g_mt1.seed(0);
    std::shuffle(g_ids.begin(), g_ids.end(), g_mt1);
    for (int i = 0; i < (int)g_ids.size(); ++i)
        g_p[g_ids[i]] = ((double)((int)g_ids.size() - i)) / ((double)((int)g_ids.size() + 1));
    g_p_copy = g_p;

    build_rings(env);

    if (g_cag_on) {
        classify_geometry_cag(env);
        for (int h : g_holdcells)
            if (lns.heuristics.find(h) == lns.heuristics.end() || lns.heuristics[h].empty())
                DefaultPlanner::init_heuristic(lns.heuristics[h], env, h);
        if (g_grid_on)         { apply_grid_oneway(+g_grid_delta); g_grid_seeded = true; }
        else if (g_cag_parity) { apply_parity_oneway(+g_ow_delta); g_ow_seeded = true; }
    }

    g_ready = true;
}

void plan(int time_limit, std::vector<std::vector<Action>>& actions,
          SharedEnvironment* env, int num_steps) {
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0) return;

    if ((!g_ring_on && !g_cag_on) || !g_ready || (int)g_decision.size() != (int)env->map.size() ||
        (int)g_p.size() != env->num_of_agents) {
        DefaultPlanner::plan(time_limit, actions, env, num_steps);
        return;
    }

    actions.resize(env->num_of_agents);
    if (num_steps <= 0) return;

    const auto      episode_start    = std::chrono::steady_clock::now();
    const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
    int pibt_time = DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
    if (pibt_time <= 0) pibt_time = 1;

    int base_reserve = std::max(DefaultPlanner::MIN_PIBT_TIME, pibt_time * num_steps);
    int reserve = (int)std::ceil((double)base_reserve * std::max(1.0, g_cpu_scale));
    const int flow_budget_ms = std::max(0, time_limit - reserve
        - DefaultPlanner::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
    const TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

    std::vector<double> local_priority = g_p;

    const std::vector<State>               original_states   = env->start_states;
    const int                              original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided  = g_decided;

    g_decided.assign(env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));

    initialize_dummy_goals_if_needed(env);
    setup_episode_state(env, flow_end_time, local_priority);
    update_guide_paths_once(env, flow_end_time);

    g_p = local_priority;

    for (int step = 0; step < num_steps; ++step) {
        if (std::chrono::steady_clock::now() >= episode_deadline) break;
        std::vector<Action> one_step_actions;
        if (step > 0) refresh_step_state(env, local_priority);
        run_pibt_once(env, local_priority, one_step_actions);
        append_actions_and_rollout(env, actions, one_step_actions);
    }

    env->start_states  = original_states;
    env->curr_timestep = original_timestep;
    g_decided          = original_decided;
}

}
