// Phantom-waypoint routing. See routes.h for the design.

#include "routes.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "lanes.h"

namespace DefaultPlanner {
namespace routes {

namespace {

// Sorted lists of columns/rows by flow direction. Populated by
// build_corridor_index by scanning the loaded direction map.
std::vector<int> g_south_cols;  // cols whose vertical corridor flows south
std::vector<int> g_north_cols;
std::vector<int> g_east_rows;   // rows whose horizontal corridor flows east
std::vector<int> g_west_rows;

int g_rows = 0;
int g_cols = 0;
bool g_active = false;

struct AgentRouteState {
    int task_id      = -1;   // env->curr_task_schedule[i] when waypoint was set
    int target_loc   = -1;   // task target at the time we computed the waypoint
    int waypoint_loc = -1;   // injected intermediate goal (-1 = none needed)
    bool reached     = false;
};
std::vector<AgentRouteState> g_state;

// Pick the column from sorted `cands` whose value is closest to `c`.
// Returns -1 if cands is empty.
int nearest(const std::vector<int>& cands, int c) {
    if (cands.empty()) return -1;
    auto it = std::lower_bound(cands.begin(), cands.end(), c);
    int best = -1;
    int best_d = 0x7fffffff;
    auto consider = [&](std::vector<int>::const_iterator x){
        if (x == cands.end()) return;
        int d = std::abs(*x - c);
        if (d < best_d) { best_d = d; best = *x; }
    };
    consider(it);
    if (it != cands.begin()) consider(it - 1);
    return best;
}

// Scan one row across the map to detect a horizontal corridor's flow:
// look at a representative col in the middle of the map's free band.
// Simpler approach: just sample every cell; if the dominant non-NONE
// direction in that row is E or W, classify it.
void classify_horizontal_rows() {
    g_east_rows.clear();
    g_west_rows.clear();
    for (int r = 0; r < g_rows; ++r) {
        int e = 0, w = 0;
        for (int c = 0; c < g_cols; ++c) {
            int d = lanes::preferred_dir(r * g_cols + c);
            if (d == lanes::DIR_EAST)  ++e;
            else if (d == lanes::DIR_WEST) ++w;
        }
        if (e > w && e > 4) g_east_rows.push_back(r);
        else if (w > e && w > 4) g_west_rows.push_back(r);
    }
}

void classify_vertical_cols() {
    g_south_cols.clear();
    g_north_cols.clear();
    for (int c = 0; c < g_cols; ++c) {
        int s = 0, n = 0;
        for (int r = 0; r < g_rows; ++r) {
            int d = lanes::preferred_dir(r * g_cols + c);
            if (d == lanes::DIR_SOUTH) ++s;
            else if (d == lanes::DIR_NORTH) ++n;
        }
        if (s > n && s > 4) g_south_cols.push_back(c);
        else if (n > s && n > 4) g_north_cols.push_back(c);
    }
}

// Snap the candidate row r to the nearest east-or-west corridor row
// (used to pick a valid waypoint row that lies on a horizontal corridor).
int snap_to_corridor_row(int r) {
    std::vector<int> merged;
    merged.reserve(g_east_rows.size() + g_west_rows.size());
    merged.insert(merged.end(), g_east_rows.begin(), g_east_rows.end());
    merged.insert(merged.end(), g_west_rows.begin(), g_west_rows.end());
    std::sort(merged.begin(), merged.end());
    return nearest(merged, r);
}

// Compute a waypoint cell index for an agent traveling start -> target.
// Strategy: if there is a meaningful vertical component, pick a vertical
// corridor of the correct flow direction near the start column, and put
// the waypoint at (target_row, chosen_col). Else if there's a meaningful
// horizontal component, pick a horizontal corridor of the right flow.
// Returns -1 if no detour is useful.
// Reference to env->map so compute_waypoint can verify the chosen cell
// is actually free. Set at build_corridor_index time.
const std::vector<int>* g_map = nullptr;

bool is_free(int cell) {
    if (g_map == nullptr) return true;
    if (cell < 0 || cell >= (int)g_map->size()) return false;
    return (*g_map)[cell] == 0;
}

// Pick one of the top-K nearest cands to `c` at random — used to spread
// agents across multiple parallel corridors instead of concentrating
// everyone on the single nearest one (which causes catastrophic jams).
int nearest_k_random(const std::vector<int>& cands, int c, int k, int salt) {
    if (cands.empty()) return -1;
    // Sort by distance (small N, so just linear).
    std::vector<std::pair<int,int>> by_d;
    by_d.reserve(cands.size());
    for (int v : cands) by_d.emplace_back(std::abs(v - c), v);
    std::sort(by_d.begin(), by_d.end());
    int n = std::min(k, (int)by_d.size());
    // Deterministic per-agent: use salt + start to spread predictably.
    int pick = ((unsigned)salt * 2654435761u) % (unsigned)n;
    return by_d[pick].second;
}

int compute_waypoint(int start_loc, int target_loc, int agent_id) {
    if (g_cols <= 0) return -1;
    int sr = start_loc / g_cols, sc = start_loc % g_cols;
    int tr = target_loc / g_cols, tc = target_loc % g_cols;
    int dr = tr - sr, dc = tc - sc;

    // Only inject a phantom for long trips. Short hops don't benefit from
    // detouring through a corridor — they just waste motion. Warehouse
    // round-trip distance is typically 80+, so 30 is a conservative gate
    // that still catches the majority of meaningful trips.
    const int MIN_SPAN = 50;
    if (std::abs(dr) + std::abs(dc) < MIN_SPAN) return -1;

    // Only inject when the agent is on a corridor with direction
    // OPPOSITE to needed travel — the genuinely conflicted case. Other
    // cases (aligned, or no-preference) are left to the baseline planner.
    int curr_dir = lanes::preferred_dir(start_loc);
    bool conflict = false;
    // For agents already on a directional corridor pointing the wrong
    // way, we want to send them toward the parallel corridor flowing
    // the right way.
    if (std::abs(dr) >= std::abs(dc)) {
        // Dominant axis is vertical. Conflict only if current cell is a
        // *vertical* corridor flowing the wrong way.
        if (dr > 0 && curr_dir == lanes::DIR_NORTH) conflict = true;
        if (dr < 0 && curr_dir == lanes::DIR_SOUTH) conflict = true;
    } else {
        if (dc > 0 && curr_dir == lanes::DIR_WEST)  conflict = true;
        if (dc < 0 && curr_dir == lanes::DIR_EAST)  conflict = true;
    }
    if (!conflict) return -1;

    // Prefer the dominant axis. If vertical component dominates, ride a
    // vertical corridor. Else a horizontal one.
    if (std::abs(dr) >= std::abs(dc)) {
        const auto& pool = (dr > 0) ? g_south_cols : g_north_cols;
        // Spread across the 3 nearest corridors to break the bottleneck:
        // funneling 1000+ agents through 21 cols → severe jam.
        int col = nearest_k_random(pool, sc, 3, agent_id);
        if (col < 0) return -1;
        // Cap perpendicular detour: if the chosen col is far from start,
        // the detour wastes too many steps. Stay within ~half a corridor
        // pitch (warehouse pitch ~13 cells).
        if (std::abs(col - sc) > 20) return -1;
        // Waypoint row: put it CLOSE to the agent's start row, on the
        // chosen vertical corridor, so the agent enters the corridor near
        // their start position. Riding the corridor (where preferred_dir
        // matches direction-of-travel) is then natural because the lane
        // tiebreak in PIBT pulls the agent forward. Placing the waypoint
        // at the target row defeats the purpose: A* finds a shortest path
        // to the waypoint that may not use the chosen corridor at all.
        int row = snap_to_corridor_row(sr + (dr > 0 ? 8 : -8));
        if (row < 0) row = sr + (dr > 0 ? 8 : -8);
        // Bound waypoint row within map
        if (row < 0 || row >= g_rows) return -1;
        int wp = row * g_cols + col;
        if (wp == start_loc || wp == target_loc) return -1;
        // Skip if the detour would force the agent backwards on the
        // dominant axis (e.g., chosen south-corridor row is north of start).
        if (dr > 0 && row < sr) return -1;
        if (dr < 0 && row > sr) return -1;
        // Reject if the cell isn't free — the intersection of a corridor
        // row and corridor col is not guaranteed to be a free cell (one
        // of the corridors may not extend to that row/col).
        if (!is_free(wp)) return -1;
        // Demand the waypoint cell actually carries the direction we
        // expect — guards against rows where the corridor segment ends
        // before reaching our chosen col.
        int wp_dir = lanes::preferred_dir(wp);
        if (wp_dir == lanes::DIR_NONE) return -1;
        return wp;
    } else {
        const auto& pool = (dc > 0) ? g_east_rows : g_west_rows;
        int row = nearest_k_random(pool, sr, 3, agent_id);
        if (row < 0) return -1;
        if (std::abs(row - sr) > 20) return -1;
        // Place waypoint close to start col on the chosen horizontal
        // corridor — same reasoning as vertical branch above.
        int col = sc + (dc > 0 ? 8 : -8);
        if (col < 0 || col >= g_cols) return -1;
        int wp = row * g_cols + col;
        if (wp == start_loc || wp == target_loc) return -1;
        if (dc > 0 && col < sc) return -1;
        if (dc < 0 && col > sc) return -1;
        if (!is_free(wp)) return -1;
        int wp_dir = lanes::preferred_dir(wp);
        if (wp_dir == lanes::DIR_NONE) return -1;
        return wp;
    }
}

}  // anonymous namespace

void build_corridor_index(const SharedEnvironment* env) {
    g_active = false;
    g_south_cols.clear(); g_north_cols.clear();
    g_east_rows.clear();  g_west_rows.clear();
    g_rows = 0; g_cols = 0;
    if (!lanes::dirs_available()) return;
    if (env->cols <= 0) return;
    g_cols = env->cols;
    g_rows = (int)env->map.size() / env->cols;
    g_map = &env->map;
    classify_horizontal_rows();
    classify_vertical_cols();
    g_active = !g_south_cols.empty() || !g_north_cols.empty()
            || !g_east_rows.empty()  || !g_west_rows.empty();
    if (g_active) {
        std::fprintf(stderr,
                     "[routes] corridor index: S=%zu N=%zu E=%zu W=%zu\n",
                     g_south_cols.size(), g_north_cols.size(),
                     g_east_rows.size(),  g_west_rows.size());
    }
}

void reset_state(int num_agents) {
    g_state.assign(num_agents, AgentRouteState{});
}

bool active() { return g_active; }

void inject_phantoms(SharedEnvironment* env) {
    if (!g_active) return;
    if ((int)g_state.size() != env->num_of_agents) {
        g_state.assign(env->num_of_agents, AgentRouteState{});
    }

    int injected = 0;
    int retired  = 0;
    for (int i = 0; i < env->num_of_agents; ++i) {
        if (env->goal_locations[i].empty()) continue;
        const int curr_loc   = env->curr_states[i].location;
        const int task_target = env->goal_locations[i].front().first;
        const int task_id    = (i < (int)env->curr_task_schedule.size())
                               ? env->curr_task_schedule[i] : -1;

        AgentRouteState& s = g_state[i];

        // New task (or task target shifted) — recompute waypoint.
        if (s.task_id != task_id || s.target_loc != task_target) {
            s.task_id = task_id;
            s.target_loc = task_target;
            s.waypoint_loc = compute_waypoint(curr_loc, task_target, i);
            s.reached = (s.waypoint_loc < 0 || s.waypoint_loc == curr_loc);
        }

        // Reaching check: did we land on the waypoint this tick?
        if (!s.reached && curr_loc == s.waypoint_loc) {
            s.reached = true;
            ++retired;
        }

        if (!s.reached && s.waypoint_loc >= 0) {
            // Inject as a phantom goal. The task_id of the phantom
            // matches the real task — execution will treat reaching
            // the waypoint as a sub-step on the way to the task.
            env->goal_locations[i].insert(
                env->goal_locations[i].begin(),
                std::make_pair(s.waypoint_loc, env->curr_timestep));
            ++injected;
        }
    }
    static int call_count = 0;
    if ((call_count++ % 50) == 0) {
        std::fprintf(stderr, "[routes] tick %d: injected=%d retired=%d\n",
                     env->curr_timestep, injected, retired);
    }
}

}  // namespace routes
}  // namespace DefaultPlanner
