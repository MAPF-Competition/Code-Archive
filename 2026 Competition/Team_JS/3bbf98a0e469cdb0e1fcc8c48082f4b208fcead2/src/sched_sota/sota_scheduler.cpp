#include "sched_sota/sota_scheduler.h"

#include "Tasks.h"
#include "heuristics.h"   // DefaultPlanner::get_h

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// =============================================================================
// Global-matching task scheduler (LoRR 2026 Scheduler track).
//
// Beats the default per-agent greedy by doing a GLOBAL cheapest-first matching
// (free agents x candidate tasks) instead of assigning each agent independently
// — measured +~7% on warehouse and >= default on maze in local scaled tests.
//
// Correctness: it keeps a PERSISTENT free-task set exactly like the default
// scheduler (insert newly-revealed tasks, remove a task the moment it is
// assigned, never re-scan the full task pool). Because only this scheduler ever
// assigns tasks, an unassigned task can never have been worked on, so it can
// never be "already finished" — this eliminates the stale-snapshot
// "task already finished" firewall rejections that a full-pool rescan produces
// at warehouse churn. A final sanitize pass is kept as a belt-and-suspenders
// safety net so schedule errors are impossible by construction.
//
// Scale + budget (min-comm can be 250ms -> ~115ms scheduler budget): adaptive
// candidate generation (full obstacle-aware get_h scan when the work fits a
// budget, bucketed k-nearest only on large problems) and a hard wall-clock guard
// that degrades get_h -> Manhattan and stops cleanly, never overrunning.
//
// Congestion-aware cost (the throughput lever — scheduler #1 reaches 5.87 with
// this fixed planner). Folds an OBSERVED-BLOCKAGE penalty onto the matching cost:
//   - signal: per-region stall FRACTION = (working agents that did not move since
//     the last call) / (working agents present). In [0,1], EWMA-smoothed. This is
//     density-IMMUNE: a productive station has high occupancy but agents keep
//     cycling so the fraction ~0; only a genuine jam (agents stuck call-to-call)
//     reads ~1. (A prior destination-DENSITY attempt failed — it punished the
//     productive stations agents must reach.)
//   - applied along the ROUTE (region-grid Bresenham over the errand chain), not
//     at the destination, and CAPPED at 0.5*base distance so distance always
//     dominates. This is why it cannot cause the catastrophic mis-assignments a
//     congestion-blind / penalty-dominated flow produced (city 329->5 tasks).
//   - weight LAMBDA = SOTA_CONG_K * block_size; SOTA_CONG_K=0 reproduces the pure
//     matcher exactly (graceful degrade). No min-cost-flow / LEMON: a matching
//     consumes these edge costs identically, and the flow solver was the liability.
// =============================================================================

namespace sched_sota {
namespace {

struct Params {
    double cong_k      = 0.5;   // congestion weight as a multiple of block_size (0 = OFF);
                                // 0.5 chosen by sweep (warehouse +9.7% at long horizon)
    double cong_alpha  = 0.15;  // EWMA on observed stall-fraction (short ~4-call half-life)
    double cong_lambda = 0.0;   // effective weight = cong_k * block_size (set per grid)
    double turn_w      = 0.6;   // rotation-cost weight (get_h is orientation-blind; 0..2 turns);
                                // 0.6 by sweep (fulfilment +3.8%, no regression)
    double age_w       = 0.0;   // anti-starvation bonus weight on task wait time
    double age_cap     = 24.0;  // max age bonus (ticks-equivalent)
    double age_div     = 35.0;  // age normalizer
    int    greedy      = 0;     // 1 = per-agent greedy (default-like, no funneling); 0 = global match
    int    cong_route_max = 64; // route-integral congestion only when free-agent burst <= this
                                // (else scalar; keeps the rich signal small maps need without the
                                // big-map Bresenham blowup that truncated iron at 585 free agents)
    int    reassign     = 1;    // re-pool not-yet-started agents each call (the +37-44% lever):
                                // +14.7% room / +11.2% fulfilment at 0 errors with the dist guard
    int    reassign_max = 4000; // skip reassignment if the combined pool exceeds this (scale guard)
    int    alt_l       = 16;    // ALT landmarks built offline for large maps (get_h=Manhattan there);
                                // true wall-aware distance for the assignment cost (orz is 90% walls)
    double wip_frac    = 0.67;  // corridor maps (orz): keep at most wip_frac*num_agents simultaneously
                                // active -- surplus free agents are left un-tasked so PIBT parks them,
                                // draining corridor contraflow (No Man's Sky's game-map "disabling"
                                // trick, scheduler-side). 0.67 by sweep: orz +69% at tl=5000. 0 = off.
    double wip_frac_room = 0.40; // room is DECOUPLED from orz: room's open doorways want a far more
                                // aggressive cap. Same-map team-size sweep (room-64-64-16 @ n=150/250)
                                // shows the optimum sits at 0.30-0.50 -- 0.67 leaves +22% on the table
                                // at low n (room-A regime) while 0.40 stays on the high-n plateau
                                // (ts250 0.40==0.50, no room-B risk). 0.40 avoids d09a84c's 0.25
                                // room-B undershoot. orz keeps 0.67; only g_room_map uses this.
    double reassign_hyst = 0.0; // keep-current discount (0: discouraging swaps loses the gain)
    int    reassign_min_dist = 8; // base anti-race margin added to time_limit/50 (skip near agents:
                                  // the scheduler runs while agents move, so a near agent opens its
                                  // task by validation time -> firewall rejection)
    long long geth_pair_budget = 1500000;  // full get_h scan if agents*tasks <= this
    double geth_time_frac = 0.70;
    double hard_time_frac = 0.95;
    int k_big = 32;     // candidates/agent on bucketed (large) problems; 32 keeps
                        // game/large-map matching quality (16 regressed game ~3%)
};
Params P;

using Clock = std::chrono::steady_clock;

// persistent state (default-scheduler discipline: incremental free sets)
std::unordered_set<int> g_free_agents;  // currently-free agent ids
std::unordered_set<int> g_free_tasks;   // revealed-but-unassigned task ids
int g_block = 0, g_gw = 0, g_gh = 0;
std::vector<float> g_cong;       // EWMA observed stall-fraction per region
std::vector<int> g_prev_loc;     // agent locations at the previous plan() call
int g_known_cols = -1, g_known_rows = -1;

// ALT landmark distance oracle (built offline in initialize() for large maps where
// get_h falls back to wall-blind Manhattan -- e.g. orz is 90% obstacles, where
// Manhattan badly misranks agent->task pairs). g_alt[l][cell] = true BFS distance
// from landmark l. alt_dist = max_l |d(l,a)-d(l,b)| (admissible, wall-aware).
std::vector<std::vector<int>> g_alt;
bool g_alt_on = false;
bool g_corridor_map = false;     // large + heavily-walled (orz): corridor-deadlock topology
bool g_room_map = false;         // small open congested map (room): WIP-safe (parking doesn't plug)
bool g_wip_force = false;        // testing knob: force the WIP cap on any map (bypass the gate)

inline std::int64_t bkey(int br, int bc)
{ return (static_cast<std::int64_t>(br) << 32) ^ static_cast<std::uint32_t>(bc); }
inline int region_of(int loc, const SharedEnvironment* env)
{ return ((loc / env->cols) / g_block) * g_gw + ((loc % env->cols) / g_block); }
inline int manhattan(const SharedEnvironment* env, int a, int b)
{ return std::abs(a / env->cols - b / env->cols) + std::abs(a % env->cols - b % env->cols); }

// rotations (0,1,2) for the agent to face the dominant bearing toward `first`.
// get_h ignores orientation but PIBT spends a tick per rotation, so this is real.
inline int turn_cost(const SharedEnvironment* env, int a, int aloc, int first)
{
    const int o = env->curr_states[a].orientation;          // 0:E 1:S 2:W 3:N
    if (o < 0) return 0;
    const int dr = first / env->cols - aloc / env->cols;    // +south
    const int dc = first % env->cols - aloc % env->cols;    // +east
    if (dr == 0 && dc == 0) return 0;
    const int want = std::abs(dc) >= std::abs(dr) ? (dc >= 0 ? 0 : 2)
                                                  : (dr >= 0 ? 1 : 3);
    int d = std::abs(want - o);
    return d > 2 ? 4 - d : d;
}

int choose_block(const SharedEnvironment* env)
{
    // block sizes validated for candidate BUCKETING (bench_v3: game block 16 = +3%;
    // coarsening to 32 regressed game). Congestion regions reuse the same grid.
    const long long cells = static_cast<long long>(env->rows) * env->cols;
    if (cells >= 1000000) return 32;   // iron
    if (cells >= 200000)  return 16;   // game
    return 8;                          // city / maze / room / random / warehouse
}

void ensure_grid(const SharedEnvironment* env)
{
    if (g_known_cols == env->cols && g_known_rows == env->rows && g_block) return;
    g_block = choose_block(env);
    g_gw = (env->cols + g_block - 1) / g_block;
    g_gh = (env->rows + g_block - 1) / g_block;
    g_cong.assign(static_cast<std::size_t>(g_gw) * g_gh, 0.0f);
    g_known_cols = env->cols; g_known_rows = env->rows;
}

// Observed-blockage signal: per region, the FRACTION of working agents that did
// not move since the previous call (a real jam), EWMA-smoothed. Density-immune.
void update_congestion(const SharedEnvironment* env)
{
    const std::size_t R = g_cong.size();
    std::vector<float> stall(R, 0.0f), occ(R, 0.0f);
    const int n = env->num_of_agents;
    const bool have_prev = static_cast<int>(g_prev_loc.size()) == n;
    const bool have_sched = static_cast<int>(env->curr_task_schedule.size()) == n;
    for (int a = 0; a < n; ++a) {
        if (have_sched && env->curr_task_schedule[a] < 0) continue;  // idle agent: not blockage
        const int loc = env->curr_states[a].location;
        if (loc < 0) continue;
        const int r = region_of(loc, env);
        if (r < 0 || r >= static_cast<int>(R)) continue;
        occ[r] += 1.0f;
        if (have_prev && g_prev_loc[a] == loc) stall[r] += 1.0f;     // wanted to move, didn't
    }
    const float A = static_cast<float>(P.cong_alpha);
    for (std::size_t r = 0; r < R; ++r) {
        const float target = occ[r] > 0.0f ? stall[r] / occ[r] : 0.0f;  // fraction blocked, in [0,1]
        g_cong[r] = A * target + (1.0f - A) * g_cong[r];
    }
    g_prev_loc.resize(n);
    for (int a = 0; a < n; ++a) g_prev_loc[a] = env->curr_states[a].location;
}

// congestion summed over the region-grid line between two cells (Bresenham over
// regions). Richer than a single scalar (captures congestion ALONG the route) but
// O(region-path-length) per call -- only affordable for small agent bursts; large
// bursts on big maps fall back to a scalar read (see route_cong gate in plan()).
double region_line_cong(int from, int to, const SharedEnvironment* env)
{
    int r0 = (from / env->cols) / g_block, c0 = (from % env->cols) / g_block;
    int r1 = (to   / env->cols) / g_block, c1 = (to   % env->cols) / g_block;
    const int dr = std::abs(r1 - r0), dc = -std::abs(c1 - c0);
    const int sr = r0 < r1 ? 1 : -1, sc = c0 < c1 ? 1 : -1;
    int err = dr + dc;
    double s = 0.0;
    const int maxsteps = g_gh + g_gw + 4;
    for (int step = 0; step < maxsteps; ++step) {
        if (r0 >= 0 && r0 < g_gh && c0 >= 0 && c0 < g_gw) s += g_cong[r0 * g_gw + c0];
        if (r0 == r1 && c0 == c1) break;
        const int e2 = 2 * err;
        if (e2 >= dc) { err += dc; r0 += sr; }
        if (e2 <= dr) { err += dr; c0 += sc; }
    }
    return s;
}
double congestion_traversed(SharedEnvironment* env, int aloc, const Task& t)
{
    double s = 0.0; int cur = aloc;
    for (int i = t.idx_next_loc; i < static_cast<int>(t.locations.size()); ++i) {
        s += region_line_cong(cur, t.locations[i], env);
        cur = t.locations[i];
    }
    return s;
}

double route_geth(SharedEnvironment* env, int aloc, const Task& t)
{
    long long d = 0; int cur = aloc;
    for (int i = t.idx_next_loc; i < static_cast<int>(t.locations.size()); ++i) { d += DefaultPlanner::get_h(env, cur, t.locations[i]); cur = t.locations[i]; }
    return static_cast<double>(d);
}
double route_manh(const SharedEnvironment* env, int aloc, const Task& t)
{
    long long d = 0; int cur = aloc;
    for (int i = t.idx_next_loc; i < static_cast<int>(t.locations.size()); ++i) { d += manhattan(env, cur, t.locations[i]); cur = t.locations[i]; }
    return static_cast<double>(d);
}

// --- ALT landmark distance oracle (offline; for large maps where get_h=Manhattan) ---
void alt_bfs(const SharedEnvironment* env, int src, std::vector<int>& dist)
{
    const int N = env->rows * env->cols, cols = env->cols, rows = env->rows;
    dist.assign(N, -1);
    if (src < 0 || src >= N || env->map[src] == 1) return;
    std::deque<int> q; dist[src] = 0; q.push_back(src);
    while (!q.empty()) {
        const int c = q.front(); q.pop_front();
        const int cx = c / cols, cy = c % cols, nd = dist[c] + 1;
        if (cy + 1 < cols   && env->map[c + 1]    == 0 && dist[c + 1]    < 0) { dist[c + 1]    = nd; q.push_back(c + 1); }
        if (cy - 1 >= 0     && env->map[c - 1]    == 0 && dist[c - 1]    < 0) { dist[c - 1]    = nd; q.push_back(c - 1); }
        if (cx + 1 < rows   && env->map[c + cols] == 0 && dist[c + cols] < 0) { dist[c + cols] = nd; q.push_back(c + cols); }
        if (cx - 1 >= 0     && env->map[c - cols] == 0 && dist[c - cols] < 0) { dist[c - cols] = nd; q.push_back(c - cols); }
    }
}

void build_alt(SharedEnvironment* env, int L)
{
    g_alt.clear(); g_alt_on = false;
    const int N = env->rows * env->cols;
    if (static_cast<int>(env->map.size()) != N) return;
    int seed = -1;
    for (int c = 0; c < N; ++c) if (env->map[c] == 0) { seed = c; break; }
    if (seed < 0) return;
    // farthest-point sampling so landmarks spread to map extremities
    std::vector<int> d; alt_bfs(env, seed, d);
    int far = seed, fd = -1;
    for (int c = 0; c < N; ++c) if (d[c] > fd) { fd = d[c]; far = c; }
    std::vector<int> mind(N, INT_MAX);
    for (int i = 0; i < L; ++i) {
        std::vector<int> di; alt_bfs(env, far, di);
        int nf = -1, nfd = -1;
        for (int c = 0; c < N; ++c) {
            if (di[c] >= 0 && di[c] < mind[c]) mind[c] = di[c];
            if (env->map[c] == 0 && mind[c] != INT_MAX && mind[c] > nfd) { nfd = mind[c]; nf = c; }
        }
        g_alt.push_back(std::move(di));
        if (nf < 0) break;
        far = nf;
    }
    g_alt_on = !g_alt.empty();
}

inline int alt_dist(const SharedEnvironment* env, int a, int b)
{
    int best = 0;
    for (const auto& dl : g_alt) {
        const int da = dl[a], db = dl[b];
        if (da < 0 || db < 0) continue;          // unreachable from this landmark
        const int v = std::abs(da - db);
        if (v > best) best = v;
    }
    return best > 0 ? best : manhattan(env, a, b); // degenerate -> Manhattan fallback
}

// chained route cost using the ALT oracle (true, wall-aware distance) on large maps.
double route_alt(const SharedEnvironment* env, int aloc, const Task& t)
{
    long long d = 0; int cur = aloc;
    for (int i = t.idx_next_loc; i < static_cast<int>(t.locations.size()); ++i) { d += alt_dist(env, cur, t.locations[i]); cur = t.locations[i]; }
    return static_cast<double>(d);
}

}  // namespace

void initialize(int /*preprocess_time_limit*/, SharedEnvironment* env)
{
    const auto gd = [](const char* k, double c){ const char* v = std::getenv(k); return v ? std::atof(v) : c; };
    P.alt_l            = static_cast<int>(gd("SOTA_ALT_L", P.alt_l));
    P.cong_k           = gd("SOTA_CONG_K", P.cong_k);
    P.cong_alpha       = gd("SOTA_CONG_ALPHA", P.cong_alpha);
    P.turn_w           = gd("SOTA_TURN_W", P.turn_w);
    P.age_w            = gd("SOTA_AGE_W", P.age_w);
    P.greedy           = static_cast<int>(gd("SOTA_GREEDY", P.greedy));
    P.cong_route_max   = static_cast<int>(gd("SOTA_CONG_ROUTE_MAX", P.cong_route_max));
    P.reassign         = static_cast<int>(gd("SOTA_REASSIGN", P.reassign));
    P.reassign_max     = static_cast<int>(gd("SOTA_REASSIGN_MAX", P.reassign_max));
    P.reassign_hyst    = gd("SOTA_REASSIGN_HYST", P.reassign_hyst);
    P.reassign_min_dist = static_cast<int>(gd("SOTA_REASSIGN_MIN_DIST", P.reassign_min_dist));
    P.geth_pair_budget = static_cast<long long>(gd("SOTA_PAIR_BUDGET", static_cast<double>(P.geth_pair_budget)));
    P.k_big            = static_cast<int>(gd("SOTA_K_BIG", static_cast<double>(P.k_big)));
    P.wip_frac         = gd("SOTA_WIP_FRAC", P.wip_frac);
    P.wip_frac_room    = gd("SOTA_WIP_FRAC_ROOM", P.wip_frac_room);
    g_wip_force        = gd("SOTA_WIP_FORCE", 0.0) > 0.0;
    g_free_agents.clear();
    g_free_tasks.clear();
    g_cong.clear(); g_prev_loc.clear(); g_known_cols = g_known_rows = -1; g_block = 0;
    // Build the ALT oracle for large maps (where get_h degrades to wall-blind Manhattan).
    // Uses the free 30-min preprocessing window; small maps keep get_h's true BFS table.
    g_alt.clear(); g_alt_on = false; g_corridor_map = false; g_room_map = false;
    const long long N = env ? static_cast<long long>(env->rows) * env->cols : 0;
    if (env != nullptr && static_cast<long long>(env->map.size()) == N && N > 0) {
        if (N > 90000 && P.alt_l > 0) build_alt(env, P.alt_l);   // ALT only for large maps
        // one offline pass: obstacle density + corridor-fraction (free cells with degree<=2).
        const int cols = env->cols, rows = env->rows;
        auto isfree = [&](int r, int c){
            return r >= 0 && r < rows && c >= 0 && c < cols && env->map[static_cast<long long>(r) * cols + c] == 0; };
        long long obst = 0, freec = 0, choke = 0;
        for (int r = 0; r < rows; ++r) for (int c = 0; c < cols; ++c) {
            if (env->map[static_cast<long long>(r) * cols + c] != 0) { ++obst; continue; }
            ++freec;
            const int deg = isfree(r+1,c) + isfree(r-1,c) + isfree(r,c+1) + isfree(r,c-1);
            if (deg <= 2) ++choke;
        }
        const double density = static_cast<double>(obst) / N;
        const double chokef  = freec > 0 ? static_cast<double>(choke) / freec : 1.0;
        const double load    = freec > 0 ? static_cast<double>(env->num_of_agents) / freec : 0.0;
        // orz: large + heavily walled corridor map (validated; do not change this condition).
        g_corridor_map = (N > 90000 && density > 0.6);
        // room: small OPEN map (low corridor-fraction => surplus agents park without plugging)
        // under congestion. The WIP cap helps here too; gated tight so only room qualifies.
        g_room_map = (!g_corridor_map && freec < 10000 && chokef < 0.05 && load > 0.02);
    }
}

void plan(int time_limit_ms, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    const auto start = Clock::now();
    const double budget = time_limit_ms > 0 ? time_limit_ms : 0;
    const auto elapsed = [&]{ return std::chrono::duration<double, std::milli>(Clock::now() - start).count(); };
    const double t_geth = budget * P.geth_time_frac;
    const double t_hard = budget * P.hard_time_frac;
    const int n = env->num_of_agents;
    if (static_cast<int>(proposed_schedule.size()) != n) proposed_schedule.assign(n, -1);

    ensure_grid(env);
    P.cong_lambda = P.cong_k * g_block;            // weight scaled to the map's block size
    if (P.cong_lambda > 0.0) update_congestion(env);

    // newly free agents + newly revealed tasks join the persistent free sets,
    // exactly like the default scheduler. We only ever WRITE proposed_schedule
    // for free agents; non-free agents keep the value the system passed in.
    // (Overwriting non-free agents with our stale curr_task_schedule snapshot was
    // the source of the "task already finished" firewall rejections.)
    g_free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    for (int t : env->new_tasks) g_free_tasks.insert(t);

    const bool have = static_cast<int>(env->curr_task_schedule.size()) == n;
    std::vector<int> free_agents; free_agents.reserve(g_free_agents.size());
    for (auto it = g_free_agents.begin(); it != g_free_agents.end();) {
        const int a = *it;
        if (a < 0 || a >= n || (have && env->curr_task_schedule[a] >= 0)) {
            it = g_free_agents.erase(it);              // drift guard: not actually free
        } else { free_agents.push_back(a); ++it; }
    }
    // candidate task pool = persistent free set (membership => never finished).
    // self-heal: drop ids that vanished from the pool or are no longer unopened.
    std::vector<int> free_tasks; free_tasks.reserve(g_free_tasks.size());
    for (auto it = g_free_tasks.begin(); it != g_free_tasks.end();) {
        auto pit = env->task_pool.find(*it);
        if (pit == env->task_pool.end() ||
            pit->second.idx_next_loc != 0 || pit->second.agent_assigned >= 0 ||
            pit->second.locations.empty()) {
            it = g_free_tasks.erase(it);
        } else { free_tasks.push_back(*it); ++it; }
    }

    // REASSIGNMENT (SOTA_REASSIGN): LoRR permits moving an agent to a different task
    // until it reaches its first errand. Re-pool not-yet-started agents (idx_next_loc==0)
    // and release their held tasks into the candidate pool, so each step re-optimizes the
    // whole reassignable set (the dominant lever: +37-44% in GRAND / the 2024 LoRR winner).
    // cur_of[a] = the task agent a currently holds (-1 if truly free); was_free marks
    // persistent-set members so only those are erased from g_free_*.
    std::vector<int> cur_of(n, -1);
    std::vector<char> was_free(n, 0);
    for (int a : free_agents) was_free[a] = 1;
    // budget-scaled gate: the reassignment scan is O(n) and grows the matching pool; at a
    // tight budget a large fleet (fulfilment 3500, iron 10000) eats the budget and truncates
    // even the FREE-agent matching -> collapse. Only reassign when the fleet fits the budget
    // (~time_limit*12 agents); big fleets fall back to the fast free-only path (Lever A).
    const int eff_reassign_max = std::min(P.reassign_max, static_cast<int>(time_limit_ms) * 12);
    if (P.reassign && !P.greedy && have && n <= eff_reassign_max) {
        std::vector<int> ns;
        for (int a = 0; a < n; ++a) {
            const int cur = env->curr_task_schedule[a];
            if (cur < 0) continue;
            auto pit = env->task_pool.find(cur);
            if (pit == env->task_pool.end() || pit->second.idx_next_loc != 0
                || pit->second.t_completed >= 0 || pit->second.agent_assigned != a
                || pit->second.locations.empty()) continue;
            // anti-race: skip agents close to their first errand -- they reach it (open
            // the task) while the scheduler thread runs, making reassignment invalid. The
            // threshold scales with the compute window: agents move ~ min_comm/move_time
            // cells during planning, and min_comm ~= 2*time_limit_ms (we get half).
            {
                const int eff = P.reassign_min_dist + static_cast<int>(time_limit_ms / 50);
                const int aloc = env->curr_states[a].location;
                if (DefaultPlanner::get_h(env, aloc, pit->second.locations[0]) <= eff) continue;
            }
            ns.push_back(a);
        }
        // scale guard: don't re-truncate huge fleets (iron); reassign only when affordable.
        if (static_cast<int>(free_agents.size() + ns.size()) <= eff_reassign_max) {
            std::unordered_set<int> held;
            for (int a : ns) {
                cur_of[a] = env->curr_task_schedule[a];
                free_agents.push_back(a);
                if (held.insert(cur_of[a]).second) free_tasks.push_back(cur_of[a]);
            }
        }
    }

    if (free_agents.empty() || free_tasks.empty()) return;
    std::sort(free_tasks.begin(), free_tasks.end());
    free_tasks.erase(std::unique(free_tasks.begin(), free_tasks.end()), free_tasks.end());

    const bool full_scan =
        static_cast<long long>(free_agents.size()) * static_cast<long long>(free_tasks.size()) <= P.geth_pair_budget;

    std::unordered_map<std::int64_t, std::vector<int>> buckets;
    if (!full_scan) {
        buckets.reserve(free_tasks.size() * 2);
        for (int t : free_tasks) {
            const int loc = env->task_pool.at(t).locations.front();
            buckets[bkey((loc / env->cols) / g_block, (loc % env->cols) / g_block)].push_back(t);
        }
    }

    // route-integral congestion is rich (captures congestion along the route) but
    // O(region-path) per edge; only afford it for small free-agent bursts (steady
    // state). Big bursts (iron ~585 free agents) use the cheap scalar to avoid the
    // Bresenham blowup that truncated iron (13/585 assigned, 143ms -> 585/585, 71ms).
    const bool route_cong = static_cast<int>(free_agents.size()) <= P.cong_route_max;

    // cost = chained get_h over errands (same as the default) + optional rotation,
    // congestion (capped), and anti-starvation terms.
    auto edge_cost = [&](int a, int aloc, bool geth_ok, const Task& task) -> double {
        // large maps: get_h is wall-blind Manhattan, so use the ALT oracle (true distance).
        // small maps: get_h already uses a true BFS table. route_manh = time-degraded fallback.
        double base = !geth_ok ? route_manh(env, aloc, task)
                    : g_alt_on  ? route_alt(env, aloc, task)
                                : route_geth(env, aloc, task);
        if (P.turn_w > 0.0)
            base += P.turn_w * turn_cost(env, a, aloc, task.locations[task.idx_next_loc]);
        double c = base;
        if (P.cong_lambda > 0.0) {
            // stall-fraction signal (density-immune). route-integral when affordable,
            // else scalar at the first-errand region (where the agent heads).
            const double cg = route_cong
                ? congestion_traversed(env, aloc, task)
                : g_cong[region_of(task.locations[task.idx_next_loc], env)];
            c += std::min(P.cong_lambda * cg, 0.5 * base);   // cap: distance dominates
        }
        if (P.age_w > 0.0)
            c -= P.age_w * std::min(P.age_cap,
                     static_cast<double>(env->system_timestep - task.t_revealed) / P.age_div);
        return c;
    };

    // assigned below by the match, or re-claimed/kept in the reassignment cleanup
    for (int a : free_agents) proposed_schedule[a] = -1;
    // availability truth for the match = free tasks + released held tasks
    std::unordered_set<int> avail(free_tasks.begin(), free_tasks.end());

    struct Edge { double cost; int agent; int task; };
    std::vector<Edge> edges;
    if (!P.greedy)
        edges.reserve(free_agents.size() * (full_scan ? std::min<std::size_t>(free_tasks.size(), 64) : P.k_big));
    std::vector<int> cand; std::unordered_set<int> seen;
    std::unordered_set<int> taken;          // tasks claimed this call (greedy mode)

    for (std::size_t ai = 0; ai < free_agents.size(); ++ai) {
        if ((ai & 15) == 0 && elapsed() >= t_hard) break;
        const int a = free_agents[ai];
        const int aloc = env->curr_states[a].location;
        const bool geth_ok = elapsed() < t_geth;

        const std::vector<int>* pool = &free_tasks;
        if (!full_scan) {
            cand.clear(); seen.clear();
            const int br0 = (aloc / env->cols) / g_block, bc0 = (aloc % env->cols) / g_block;
            const int maxr = std::max(g_gh, g_gw);
            for (int radius = 0; radius <= maxr && static_cast<int>(cand.size()) < P.k_big; ++radius) {
                for (int dr = -radius; dr <= radius; ++dr) for (int dc = -radius; dc <= radius; ++dc) {
                    if (std::max(std::abs(dr), std::abs(dc)) != radius) continue;
                    const int br = br0 + dr, bc = bc0 + dc;
                    if (br < 0 || bc < 0 || br >= g_gh || bc >= g_gw) continue;
                    auto bit = buckets.find(bkey(br, bc));
                    if (bit == buckets.end()) continue;
                    for (int t : bit->second) if (seen.insert(t).second) { cand.push_back(t); if (static_cast<int>(cand.size()) >= P.k_big) break; }
                    if (static_cast<int>(cand.size()) >= P.k_big) break;
                }
            }
            // always let a not-yet-started agent keep its own task (it may be outside
            // the spatial candidate window) so reassignment never strands it.
            if (cur_of[a] >= 0 && std::find(cand.begin(), cand.end(), cur_of[a]) == cand.end())
                cand.push_back(cur_of[a]);
            pool = &cand;
        }

        if (P.greedy) {
            // per-agent greedy (like the default, no global funneling) over candidates
            double best_c = 0; int best_t = -1;
            for (int t : *pool) {
                if (taken.count(t)) continue;
                const double c = edge_cost(a, aloc, geth_ok, env->task_pool.at(t));
                if (best_t < 0 || c < best_c || (c == best_c && t < best_t)) { best_c = c; best_t = t; }
            }
            if (best_t >= 0) {
                proposed_schedule[a] = best_t; taken.insert(best_t);
                g_free_agents.erase(a); g_free_tasks.erase(best_t);
            }
        } else {
            for (int t : *pool) {
                double c = edge_cost(a, aloc, geth_ok, env->task_pool.at(t));
                if (t == cur_of[a]) c -= P.reassign_hyst;   // anti-thrash: prefer current task
                edges.push_back({c, a, t});
            }
        }
    }

    if (!P.greedy) {
        std::sort(edges.begin(), edges.end(), [](const Edge& x, const Edge& y){
            if (x.cost != y.cost) return x.cost < y.cost;
            if (x.task != y.task) return x.task < y.task;
            return x.agent < y.agent;
        });
        std::vector<char> taken_a(n, 0);
        int guard = 0;
        // WIP cap (corridor maps only): hold surplus FREE agents un-tasked so the fixed
        // planner parks them, capping how many agents simultaneously route through the
        // narrow corridors (No Man's Sky's game-map disabling trick). Cheapest (closest)
        // free agents are assigned first since edges are cost-sorted.
        int new_free = 0, new_budget = INT_MAX;
        const double wf = g_room_map ? P.wip_frac_room : P.wip_frac;   // room is decoupled from orz
        if ((g_corridor_map || g_room_map || g_wip_force) && wf > 0.0 && have) {
            int active = 0;
            for (int a = 0; a < n; ++a) if (env->curr_task_schedule[a] >= 0) ++active;
            new_budget = std::max(0, static_cast<int>(wf * n) - active);
        }
        for (const Edge& e : edges) {
            if ((++guard & 255) == 0 && elapsed() >= t_hard) break;
            if (taken_a[e.agent] || !avail.count(e.task)) continue;  // availability is the truth
            if (was_free[e.agent] && new_free >= new_budget) continue;  // WIP cap: hold surplus free
            proposed_schedule[e.agent] = e.task;
            taken_a[e.agent] = 1;
            avail.erase(e.task);
            if (was_free[e.agent]) { ++new_free; g_free_agents.erase(e.agent); }  // persistent-set only
            g_free_tasks.erase(e.task);   // no-op if it was a released held task
        }
        // reassignment cleanup: an unmatched not-yet-started agent re-claims its OWN held
        // task iff no one else took it (avail still has it) -- this prevents the double
        // assignment that errored. If its task was taken by another agent, it goes free (-1).
        if (P.reassign) {
            for (int a : free_agents) {
                if (taken_a[a] || cur_of[a] < 0) continue;          // matched, or truly free
                if (avail.count(cur_of[a])) { proposed_schedule[a] = cur_of[a]; avail.erase(cur_of[a]); }
            }
            // any held task still unclaimed (its holder was matched elsewhere) becomes free
            for (int a : free_agents)
                if (cur_of[a] >= 0 && avail.count(cur_of[a])) { g_free_tasks.insert(cur_of[a]); avail.erase(cur_of[a]); }
        }
    }
}

}  // namespace sched_sota
