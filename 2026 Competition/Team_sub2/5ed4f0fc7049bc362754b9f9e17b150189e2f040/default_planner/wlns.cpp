// wlns.cpp — see wlns.h for the design summary.
//
// Per planner call (one "stage" of num_steps ticks):
//   1. observe()  — diff env->start_states against the tail of our last plan;
//                   update stall counters; infer frozen agents; mark dirty
//   2. shift()    — advance persistent paths by the steps emitted last call
//   3. repair()   — sequential space-time A* for dirty agents
//   4. lns()      — anytime destroy/repair over windowed paths until deadline
//   5. emit()     — output the first num_steps actions of every path
//
// Objective (windowed-lifelong): cost(path) = arrival tick if goal reached
// inside the window, else W + h(final location). LNS accepts a neighborhood
// replan iff the summed cost strictly improves.

#include "wlns.h"
#include "heuristics.h"   // init_heuristic / get_heuristic
#include "TrajLNS.h"      // global_heuristictable, global_neighbors
#include "SharedEnv.h"
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <queue>
#include <random>
#include <unordered_map>
#include <unordered_set>

namespace DefaultPlanner {
namespace wlns {

Config cfg;
std::function<int(int, int, int)> guidance_h;
std::function<int(int, int, int)> flow_cost;

namespace {

using Clock = std::chrono::steady_clock;

// ---------------------------------------------------------------------------
// Persistent state
// ---------------------------------------------------------------------------
SharedEnvironment* g_env = nullptr;
int W = 15;
int COLS = 0, ROWS = 0, V = 0;

struct PO { int loc; int ori; };
std::vector<std::vector<PO>> g_path;   // per agent, length W+1, [0] = stage start
std::vector<int>  g_goal;              // goal cache
std::vector<int>  g_stall;             // stalled ticks despite planned FW
std::vector<char> g_frozen;
std::vector<char> g_dirty;
std::vector<char> g_planned_fw;        // did last emitted stage contain a FW?
std::vector<int>  g_last_loc;          // location at previous call
int g_last_stage = 0;                  // steps emitted last call
std::mt19937 g_rng(20260610);

// Reservation table: (t, loc) -> agent, t in [0, W]
std::unordered_map<long long, int> g_res;
std::vector<int> g_cong;               // per-cell reservation count (live congestion)
int g_cong_div = 3;                    // WLNS_CONG: reservations per +1 step penalty (0=off)
int g_flow_div = 1;                    // WLNS_FLOW_DIV: flow penalty per +1 step (0=off)
int g_flow_cap = 8;                    // WLNS_FLOW_CAP: max extra steps from flow penalty
inline long long rkey(int t, int loc) { return (long long)t * V + loc; }
int occupant(int t, int loc) {
    auto it = g_res.find(rkey(t, loc));
    return it == g_res.end() ? -1 : it->second;
}
void reserve_path(int a) {
    for (int t = 0; t <= W; ++t) {
        g_res[rkey(t, g_path[a][t].loc)] = a;
        ++g_cong[g_path[a][t].loc];
    }
}
void unreserve_path(int a) {
    for (int t = 0; t <= W; ++t) {
        auto it = g_res.find(rkey(t, g_path[a][t].loc));
        if (it != g_res.end() && it->second == a) g_res.erase(it);
        --g_cong[g_path[a][t].loc];
    }
}

// ---------------------------------------------------------------------------
// Grid (kit convention: 0=E,1=S,2=W,3=N; map[loc]!=0 blocked)
// ---------------------------------------------------------------------------
inline bool blocked(int loc) { return g_env->map[loc] != 0; }
int move_loc(int loc, int ori) {
    int r = loc / COLS, c = loc % COLS;
    switch (ori) {
        case 0: return (c + 1 < COLS) ? loc + 1    : -1;
        case 1: return (r + 1 < ROWS) ? loc + COLS : -1;
        case 2: return (c - 1 >= 0)   ? loc - 1    : -1;
        case 3: return (r - 1 >= 0)   ? loc - COLS : -1;
    }
    return -1;
}

int goal_of(int a) {
    if (!g_env->goal_locations[a].empty())
        return g_env->goal_locations[a].front().first;   // next errand
    return g_env->start_states[a].location;              // idle: hold position
}

inline int H(int a, int loc) { return guidance_h(a, loc, g_goal[a]); }

int path_cost(int a) {
    const int goal = g_goal[a];
    for (int t = 0; t <= W; ++t)
        if (g_path[a][t].loc == goal) return t;
    return W + H(a, g_path[a][W].loc);
}

// ---------------------------------------------------------------------------
// Space-time A* over (loc, ori, t), horizon W, g_res as hard constraints.
// On expansion cap: best partial path toward goal (min h, then deepest).
// ---------------------------------------------------------------------------
struct ANode { int loc, ori, t, g, h, parent; };

bool conflict(int a, int t, int from, int to) {
    int occ = occupant(t + 1, to);
    if (occ != -1 && occ != a) return true;              // vertex
    int occ_now = occupant(t, to);
    if (occ_now != -1 && occ_now != a &&
        occupant(t + 1, from) == occ_now) return true;   // edge swap
    return false;
}

void astar(int a, std::vector<PO>& out) {
    const PO start = { g_env->start_states[a].location,
                       g_env->start_states[a].orientation };
    const int goal = g_goal[a];

    std::vector<ANode> pool;
    pool.reserve(cfg.max_expansions * 4 + 8);
    auto cmp = [&](int x, int y) {
        int fx = pool[x].g + pool[x].h, fy = pool[y].g + pool[y].h;
        if (fx != fy) return fx > fy;
        return pool[x].g < pool[y].g;                    // deeper wins ties
    };
    std::priority_queue<int, std::vector<int>, decltype(cmp)> open(cmp);
    std::unordered_set<long long> closed;
    auto ckey = [&](int loc, int ori, int t) {
        return ((long long)t * V + loc) * 4 + ori;
    };

    pool.push_back({ start.loc, start.ori, 0, 0, H(a, start.loc), -1 });
    open.push(0);

    int best = 0, goal_node = -1, expansions = 0;
    auto better = [&](int x, int y) {
        if (pool[x].h != pool[y].h) return pool[x].h < pool[y].h;
        return pool[x].t > pool[y].t;
    };

    while (!open.empty() && expansions < cfg.max_expansions) {
        int cur = open.top(); open.pop();
        ANode n = pool[cur];
        if (!closed.insert(ckey(n.loc, n.ori, n.t)).second) continue;
        ++expansions;
        if (better(cur, best)) best = cur;
        if (n.loc == goal) { goal_node = cur; break; }
        if (n.t >= W) continue;

        // successors: W, CR, CCR stay in place; FW advances if free
        const int oris[3] = { n.ori, (n.ori + 1) & 3, (n.ori + 3) & 3 };
        for (int s = 0; s < 3; ++s) {
            if (conflict(a, n.t, n.loc, n.loc)) break;   // staying blocked (swap-in)
            if (closed.count(ckey(n.loc, oris[s], n.t + 1))) continue;
            pool.push_back({ n.loc, oris[s], n.t + 1, n.g + 1, H(a, n.loc), cur });
            open.push((int)pool.size() - 1);
        }
        int fwd = move_loc(n.loc, n.ori);
        if (fwd != -1 && !blocked(fwd) && !conflict(a, n.t, n.loc, fwd) &&
            !closed.count(ckey(fwd, n.ori, n.t + 1))) {
            // congestion-aware edge cost: entering a heavily reserved cell
            // costs extra steps, so repairs route AROUND dense traffic and
            // around frozen agents (whose cell carries W+1 reservations)
            int cong = (g_cong_div > 0)
                     ? std::min(8, g_cong[fwd] / g_cong_div) : 0;
            // flow-aware edge cost (WPPL guidance-graph style): moving
            // against the Frank-Wolfe flow field costs extra steps, so
            // windowed paths align with the global traffic direction the
            // guide paths establish. Static h keeps the search goal-directed.
            int fp = (flow_cost && g_flow_div > 0)
                   ? std::min(g_flow_cap, flow_cost(n.loc, fwd, n.ori) / g_flow_div) : 0;
            pool.push_back({ fwd, n.ori, n.t + 1, n.g + 1 + cong + fp, H(a, fwd), cur });
            open.push((int)pool.size() - 1);
        }
    }

    int end = (goal_node != -1) ? goal_node : best;
    std::vector<PO> rev;
    for (int i = end; i != -1; i = pool[i].parent)
        rev.push_back({ pool[i].loc, pool[i].ori });
    std::reverse(rev.begin(), rev.end());

    out.assign(W + 1, rev.back());                       // pad with stay-at-final
    for (int t = 0; t < (int)rev.size() && t <= W; ++t) out[t] = rev[t];
}

// Plan agent a (must be unreserved). Padding/partials may collide with
// reservations at the tail; resolved next call via the dirty mechanism —
// emitted prefixes are kept conflict-free by emit()'s final check.
void plan_agent(int a) {
    std::vector<PO> p;
    astar(a, p);
    // if even the first step collides, degenerate to stay-in-place
    g_path[a] = std::move(p);
    reserve_path(a);
}

// ---------------------------------------------------------------------------
// Stage bookkeeping
// ---------------------------------------------------------------------------
void observe_and_shift() {
    const int n = g_env->num_of_agents;
    for (int a = 0; a < n; ++a) {
        const int loc = g_env->start_states[a].location;
        const int ori = g_env->start_states[a].orientation;
        const bool first = g_path[a].empty();

        // frozen inference: planned FW last stage, yet no displacement at all
        if (!first && g_planned_fw[a] && loc == g_last_loc[a])
            g_stall[a] += g_last_stage;
        else
            g_stall[a] = 0;
        g_frozen[a] = (g_stall[a] >= cfg.stuck_k);
        g_last_loc[a] = loc;

        // shift persistent path by the steps emitted last call
        if (!first) {
            int s = std::min(g_last_stage, (int)g_path[a].size() - 1);
            g_path[a].erase(g_path[a].begin(), g_path[a].begin() + s);
            while ((int)g_path[a].size() < W + 1)
                g_path[a].push_back(g_path[a].back());
        } else {
            g_path[a].assign(W + 1, PO{ loc, ori });
            g_dirty[a] = 1;
        }

        // reality check (delays / executor holds)
        if (g_path[a][0].loc != loc || g_path[a][0].ori != ori) {
            g_path[a].assign(W + 1, PO{ loc, ori });
            g_dirty[a] = 1;
        }

        int goal = goal_of(a);
        if (goal != g_goal[a]) { g_goal[a] = goal; g_dirty[a] = 1; }

        if (g_frozen[a]) {                               // static obstacle
            g_path[a].assign(W + 1, PO{ loc, ori });
            g_dirty[a] = 0;
        }
    }

    // rebuild reservations; post-shift clashes (delay fallout) mark loser dirty
    g_res.clear();
    std::fill(g_cong.begin(), g_cong.end(), 0);
    for (int pass = 0; pass < 2; ++pass) {               // frozen first
        for (int a = 0; a < n; ++a) {
            if ((pass == 0) != (bool)g_frozen[a]) continue;
            if (g_dirty[a] && !g_frozen[a]) continue;
            bool clash = false;
            for (int t = 0; t <= W && !clash; ++t)
                if (occupant(t, g_path[a][t].loc) != -1) clash = true;
            for (int t = 0; t < W && !clash; ++t) {      // swaps vs inserted
                int o = occupant(t, g_path[a][t + 1].loc);
                if (o != -1 && occupant(t + 1, g_path[a][t].loc) == o) clash = true;
            }
            if (clash && !g_frozen[a]) {
                g_path[a].assign(W + 1, PO{ g_env->start_states[a].location,
                                            g_env->start_states[a].orientation });
                g_dirty[a] = 1;
            } else {
                reserve_path(a);
            }
        }
    }
}

void repair_dirty(Clock::time_point deadline) {
    std::vector<int> dirty;
    for (int a = 0; a < g_env->num_of_agents; ++a)
        if (g_dirty[a]) dirty.push_back(a);
    std::shuffle(dirty.begin(), dirty.end(), g_rng);
    for (int a : dirty) {
        if (Clock::now() >= deadline) {                  // out of time: hold
            g_path[a].assign(W + 1, PO{ g_env->start_states[a].location,
                                        g_env->start_states[a].orientation });
            reserve_path(a);
        } else {
            plan_agent(a);
        }
        g_dirty[a] = 0;
    }
}

// ---------------------------------------------------------------------------
// LNS — adaptive choice between "most-blocked seed + entourage" and random
// ---------------------------------------------------------------------------
struct Snapshot { int agent; std::vector<PO> path; };
bool   s_used_stall = false;
double s_w_stall = 1.0, s_w_rand = 1.0;

void pick_neighborhood(std::vector<int>& nb) {
    const int n = g_env->num_of_agents;
    nb.clear();
    std::uniform_real_distribution<double> U(0.0, s_w_stall + s_w_rand);
    s_used_stall = U(g_rng) < s_w_stall;
    std::unordered_set<int> seen;
    std::uniform_int_distribution<int> R(0, n - 1);

    if (s_used_stall) {
        int seed = -1, worst = -1;
        for (int s = 0; s < 64; ++s) {                   // sampled argmax of waits
            int a = R(g_rng);
            if (g_frozen[a]) continue;
            int waits = 0;
            for (int t = 0; t < W; ++t)
                if (g_path[a][t].loc == g_path[a][t + 1].loc) ++waits;
            if (waits > worst) { worst = waits; seed = a; }
        }
        if (seed == -1) return;
        nb.push_back(seed); seen.insert(seed);
        for (int t = 0; t <= W && (int)nb.size() < cfg.nb_size; ++t) {
            for (int dt = -1; dt <= 1; ++dt) {
                int tt = t + dt; if (tt < 0 || tt > W) continue;
                int o = occupant(tt, g_path[seed][t].loc);
                if (o != -1 && o != seed && !g_frozen[o] && seen.insert(o).second) {
                    nb.push_back(o);
                    if ((int)nb.size() >= cfg.nb_size) break;
                }
            }
        }
    } else {
        int guard = 0;
        while ((int)nb.size() < cfg.nb_size && guard++ < 8 * cfg.nb_size) {
            int a = R(g_rng);
            if (!g_frozen[a] && seen.insert(a).second) nb.push_back(a);
        }
    }
}

void lns(Clock::time_point deadline) {
    std::vector<int> nb;
    std::vector<Snapshot> snap;
    while (Clock::now() < deadline) {
        pick_neighborhood(nb);
        if (nb.size() < 2) continue;

        int old_cost = 0;
        snap.clear();
        for (int a : nb) {
            old_cost += path_cost(a);
            snap.push_back({ a, g_path[a] });
            unreserve_path(a);
        }
        std::shuffle(nb.begin(), nb.end(), g_rng);
        for (int a : nb) plan_agent(a);

        int new_cost = 0;
        for (int a : nb) new_cost += path_cost(a);

        bool accepted = new_cost < old_cost;
        if (!accepted) {
            for (int a : nb) unreserve_path(a);
            for (auto& s : snap) { g_path[s.agent] = s.path; reserve_path(s.agent); }
        }
        double& w = s_used_stall ? s_w_stall : s_w_rand;
        w = std::min(8.0, std::max(0.25, w * (accepted ? 1.05 : 0.98)));
    }
}

// ---------------------------------------------------------------------------
// Emit the first num_steps actions per agent, with a cascading safety
// validation per step: any residual conflict stops the offender for the
// REST of its stage (a stopped agent is always vertex-safe; the TPG
// executor holds dependents).
// ---------------------------------------------------------------------------
Action derive_action(const PO& c, const PO& nx) {
    if (nx.loc == c.loc) {
        if (nx.ori == c.ori)              return Action::W;
        if (nx.ori == ((c.ori + 1) & 3))  return Action::CR;
        if (nx.ori == ((c.ori + 3) & 3))  return Action::CCR;
        return Action::W;
    }
    return Action::FW;
}

void emit(std::vector<std::vector<Action>>& actions, int num_steps) {
    const int n = g_env->num_of_agents;
    actions.assign(n, {});
    std::vector<char> stopped(n, 0);
    std::vector<int> pos(n), ori(n);
    for (int a = 0; a < n; ++a) {
        pos[a] = g_path[a][0].loc;
        ori[a] = g_path[a][0].ori;
        if (g_frozen[a]) stopped[a] = 1;
        g_planned_fw[a] = 0;
    }

    for (int t = 0; t < num_steps; ++t) {
        // tentative next cells
        std::vector<int> want(n);
        for (int a = 0; a < n; ++a)
            want[a] = stopped[a] ? pos[a] : g_path[a][t + 1].loc;

        // cascade: a mover whose target is held by a non-mover (or claimed
        // twice, or swapped) becomes stopped; repeat to fixpoint
        std::unordered_map<int, int> claim;
        bool changed = true;
        int rounds = 0;
        while (changed && rounds++ <= n) {
            changed = false;
            claim.clear();
            for (int a = 0; a < n; ++a) {
                int c = stopped[a] ? pos[a] : want[a];
                auto it = claim.find(c);
                if (it == claim.end()) { claim[c] = a; continue; }
                int b = it->second;                       // contested cell
                int loser = (want[a] != pos[a]) ? a : b;  // stop a mover
                if (!stopped[loser]) { stopped[loser] = 1; changed = true; }
            }
            for (int a = 0; a < n; ++a) {                 // swaps
                if (stopped[a] || want[a] == pos[a]) continue;
                auto it = claim.find(pos[a]);
                if (it != claim.end()) {
                    int b = it->second;
                    if (b != a && !stopped[b] && want[b] == pos[a] &&
                        /*b currently at our target*/ pos[b] == want[a]) {
                        stopped[a] = 1; changed = true;
                    }
                }
            }
        }

        for (int a = 0; a < n; ++a) {
            Action act;
            if (stopped[a]) {
                act = Action::W;
            } else {
                act = derive_action(PO{ pos[a], ori[a] }, g_path[a][t + 1]);
                pos[a] = g_path[a][t + 1].loc;
                ori[a] = g_path[a][t + 1].ori;
            }
            if (act == Action::FW) g_planned_fw[a] = 1;
            actions[a].push_back(act);
        }
    }
    g_last_stage = num_steps;
}

} // anonymous namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
void initialize(SharedEnvironment* env) {
    g_env = env;
    COLS = env->cols; ROWS = env->rows; V = COLS * ROWS;

    auto geti = [](const char* k, int d) {
        const char* v = std::getenv(k); return v ? std::atoi(v) : d;
    };
    auto getd = [](const char* k, double d) {
        const char* v = std::getenv(k); return v ? std::atof(v) : d;
    };
    cfg.enabled        = geti("WLNS_ON", 0) != 0;
    cfg.window         = std::max(4,  geti("WLNS_W", 15));
    cfg.nb_size        = std::max(2,  geti("WLNS_NB", 12));
    cfg.stuck_k        = std::max(2,  geti("WLNS_STUCK_K", 4));
    cfg.max_expansions = std::max(64, geti("WLNS_MAX_EXP", 1500));
    cfg.time_frac      = std::min(0.95, std::max(0.1, getd("WLNS_TIME_FRAC", 0.8)));
    g_cong_div         = geti("WLNS_CONG", 3);
    g_flow_div         = geti("WLNS_FLOW_DIV", 1);
    g_flow_cap         = geti("WLNS_FLOW_CAP", 8);
    W = cfg.window;
    g_cong.assign(V, 0);

    const int n = env->num_of_agents;
    g_path.assign(n, {});
    g_goal.assign(n, -1);
    g_stall.assign(n, 0);
    g_frozen.assign(n, 0);
    g_dirty.assign(n, 1);
    g_planned_fw.assign(n, 0);
    g_last_loc.assign(n, -1);
    g_last_stage = 0;
    g_res.reserve((size_t)n * (W + 1) * 2);

    if (!guidance_h) {
        // get_h: on small maps this is the kit's lazy per-goal BFS table
        // (exact, shared/warm with the default planner) — identical to
        // calling get_heuristic directly. On is_large_map maps it's
        // manhattan tightened by ALT landmarks + regions with NO per-goal
        // tables, avoiding the memory/time blowup that per-goal BFS would
        // hit at orz/iron scale (thousands of distinct goals x multi-MB
        // tables). Same signal the scheduler trusts at 10k agents.
        guidance_h = [](int /*agent*/, int loc, int goal) -> int {
            return get_h(g_env, loc, goal);
        };
    }
}

bool active() { return cfg.enabled; }

void plan(int time_limit, std::vector<std::vector<Action>>& actions,
          SharedEnvironment* env, int num_steps) {
    g_env = env;
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0) return;
    if (num_steps <= 0) { actions.resize(env->num_of_agents); return; }

    if (W < num_steps + 2) W = num_steps + 2;            // window must cover stage

    const auto start = Clock::now();
    const auto deadline = start + std::chrono::milliseconds(
        (int)(std::max(1, time_limit) * cfg.time_frac));

    observe_and_shift();
    repair_dirty(deadline);
    lns(deadline);
    emit(actions, num_steps);
}

} // namespace wlns
} // namespace DefaultPlanner
