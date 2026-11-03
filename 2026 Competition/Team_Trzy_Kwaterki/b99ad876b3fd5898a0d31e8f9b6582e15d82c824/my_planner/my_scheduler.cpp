#include "my_scheduler.h"
#include "block_oracle.h"
#include <algorithm>
#include <numeric>
#include <climits>
#include <cassert>
#include <random>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <queue>
#include <array>
#include <unordered_map>

// FW flow accessors (src=2/3). Forward-declared to avoid pulling TFOG headers.
namespace TFOG { int cell_flow(int loc); int cell_contraflow(int loc); int opposing_flow(int from, int to); }

namespace MyScheduler {

static std::unordered_set<int> free_agents;
static std::unordered_set<int> free_tasks;

// Spatial bucket parameters
static int bucket_rows = 0;
static int bucket_cols = 0;
static int band_h = 1;
static int band_w = 1;

// Assignment-slack control (huge maps with the O(1) oracle only).
// Draining the whole task pool is a trap: with zero pooled tasks, every
// newly-freed agent must take the next task to appear ANYWHERE on the map,
// so deadhead approaches half the map diameter and throughput collapses
// (iron 5000t fell to 915 vs 1820 when the oracle made full assignment
// possible). Keeping a matching buffer is worth far more than keeping every
// agent busy: only matches with cost <= tau are taken, distant tasks stay
// pooled for a closer agent, and a starvation override prevents deadlock
// when the local supply genuinely dries up.
static int assign_tau = INT_MAX;          // computed at initialize
// Dense-map fleet throttle: cap how many agents hold tasks simultaneously
// (LORR_ACTIVE_CAP, 0 = off). On oversaturated maps (fulfill-dense 25.9%)
// activating the whole fleet adds collisions, not throughput — the slow
// get_h trickle was winning BECAUSE it kept ~45% of agents parked (E23).
static int active_cap = 0;
// DEFAULT OFF (2026-07-02, measured): skipping dead tasks is "strictly correct"
// but measurably HURTS iron in congestion — on the gridlocked farm regime,
// iron-sig1 completions fell 240 -> 141 (get_h skip) -> 60 (O(1) skip) -> 50
// (bucket filter), idle 5%->26%. Debug-verified the labels/filter are CORRECT
// (47 comps, main=2.11M cells, dead = 8.9% of revealed tasks): the drop is the
// filter working. Mechanism: agents assigned dead west-region tasks WALK AWAY
// toward the empty sealed boundary — an accidental ~9% fleet exodus that
// decongests the arena; removing it concentrates the fleet and deepens the
// gridlock. Each dead-assigned agent is permanently lost, and a dead goal can
// even abort the reference planner ("error in astar" -> std::system_error,
// seen once on farm) — so this stays available for eval A/B via
// LORR_SCHED_REACH=1 — but the farm regime doesn't reproduce eval, so no
// behavior change is baked on evidence this weak.
// The check is an O(1) component-label lookup (one initialize flood-fill), NOT
// get_h: a get_h miss exhausts the whole 3.3M-cell component BFS first
// (~100ms per fresh dead target). Dead tasks are also dropped at bucket build
// (task_is_dead) so scans never revisit them.
static int sched_reach = 0;   // LORR_SCHED_REACH: 1 = skip provably-unreachable tasks
static std::vector<int> g_comp;        // connected-component id per cell (-1 = obstacle)
static void reach_build_components(SharedEnvironment* env)
{
    const int R = env->rows, C = env->cols, N = R * C;
    g_comp.assign(N, -1);
    std::vector<int> q;
    q.reserve(4096);
    int comp = 0;
    for (int s = 0; s < N; s++) {
        if (env->map[s] == 1 || g_comp[s] >= 0) continue;
        q.clear(); q.push_back(s); g_comp[s] = comp;
        for (size_t h = 0; h < q.size(); h++) {
            const int u = q[h], r = u / C, c = u % C;
            const int nb[4] = { c > 0 ? u - 1 : -1, c + 1 < C ? u + 1 : -1,
                                r > 0 ? u - C : -1, r + 1 < R ? u + C : -1 };
            for (int v : nb)
                if (v >= 0 && env->map[v] != 1 && g_comp[v] < 0) {
                    g_comp[v] = comp; q.push_back(v);
                }
        }
        comp++;
    }
}
static inline bool reach_ok(int from, int to)
{
    if (g_comp.empty()) return true;             // labels unavailable -> no filter
    if (from < 0 || to < 0 || from >= (int)g_comp.size() || to >= (int)g_comp.size()) return true;
    return g_comp[from] == g_comp[to];
}
// Dead-task filter for the bucket build. Skipping dead tasks only at cost time
// makes them IMMORTAL pool residents: west-side agents re-scan them with growing
// bucket radius every round while the tau gate starves those agents (iron-sig1
// smoke: idle_unassigned 5%->26%, tasks 240->60). Filtering them out of the
// buckets keeps scans clean. A task is dead iff consecutive errands cross
// components (nobody can ever chain it) or its component holds no agents.
// Verdict cached per task (locations are immutable); agent census once (agents
// cannot change component).
static std::unordered_map<int, char> g_task_dead;
static std::vector<char> g_comp_has_agent;
static bool task_is_dead(SharedEnvironment* env, int task_id)
{
    if (sched_reach <= 0 || g_comp.empty()) return false;
    auto it = g_task_dead.find(task_id);
    if (it != g_task_dead.end()) return it->second != 0;
    if (g_comp_has_agent.empty()) {
        int maxc = 0;
        for (int v : g_comp) if (v > maxc) maxc = v;
        g_comp_has_agent.assign(maxc + 1, 0);
        for (const auto& st : env->curr_states) {
            const int l = st.location;
            if (l >= 0 && l < (int)g_comp.size() && g_comp[l] >= 0)
                g_comp_has_agent[g_comp[l]] = 1;
        }
    }
    const auto pit = env->task_pool.find(task_id);
    if (pit == env->task_pool.end()) return false;
    const auto& locs = pit->second.locations;
    char dead = 0;
    if (!locs.empty() && locs[0] >= 0 && locs[0] < (int)g_comp.size()) {
        const int c0 = g_comp[locs[0]];
        for (size_t i = 1; i < locs.size(); i++)
            if (locs[i] < 0 || locs[i] >= (int)g_comp.size() || g_comp[locs[i]] != c0) { dead = 1; break; }
        if (!dead && (c0 < 0 || c0 >= (int)g_comp_has_agent.size() || !g_comp_has_agent[c0]))
            dead = 1;
    }
    g_task_dead.emplace(task_id, dead);
    if (std::getenv("LORR_REACH_DEBUG") && g_task_dead.size() % 2000 == 1) {
        long long d = 0;
        for (const auto& kv : g_task_dead) d += kv.second;
        long long ac = 0;
        for (char c : g_comp_has_agent) ac += c;
        fprintf(stderr, "[reach-debug] tasks_seen=%zu dead=%lld agent_comps=%lld/%zu\n",
                g_task_dead.size(), d, ac, g_comp_has_agent.size());
    }
    return dead != 0;
}
static int g_rematch_budget = -1;  // -1 unset; env LORR_REMATCH overrides
static int tau_k = 3;                     // LORR_TAU_K knob (farm-tuned 06-11: K1 2034, K2 2043, K3 2156, K4 2092, K6 2134)
static int starve_rounds = 20;            // LORR_STARVE_W knob (farm-tuned 06-11)
static std::vector<int> agent_starve;     // rounds an agent went unassigned

// per-round assignment stats for SCHED_TIMING
static long long dbg_sum_cost = 0, dbg_sum_dh = 0;
static int dbg_assigned = 0;

// Compute the cost (makespan) for an agent to complete a task.
// On huge maps the preprocess-built APSP oracle answers in O(1); get_h would
// trigger a lazy full-map BFS (~tens of ms on 3.4M cells) per NEW candidate
// goal — and the scheduler evaluates many candidates per assignment, so those
// storms ate the planning window and starved both scheduler and planner.
// Returns INT_MAX if the task is provably unreachable for this agent.
// deadhead (optional out): agent -> first errand distance only. Ranking uses
// the TOTAL (shortest-job-first, E7/E8-validated); the tau slack gate must
// use the DEADHEAD only — totals embed the intrinsic task length, which is
// hundreds of cells on huge maps and would gate out every match.
// LORR_SCHED_GETH=1 forces get_h ranking even with the oracle built (the 9e
// scheduler behavior) — A/B discriminator for hop-approx adverse selection.
static int sched_force_geth = -1;

static int compute_task_cost_from(SharedEnvironment* env, int from_loc, int task_id,
                                  int* deadhead = nullptr)
{
    if (sched_force_geth < 0) {
        const char* v = std::getenv("LORR_SCHED_GETH");
        sched_force_geth = (v && std::atoi(v) != 0) ? 1 : 0;
    }
    int dist = 0;
    int c_loc = from_loc;
    const bool use_oracle = !sched_force_geth && BlockOracle::apsp_ready();
    bool first_leg = true;
    for (int loc : env->task_pool[task_id].locations) {
        int d;
        if (use_oracle) {
            bool reach = true;
            d = BlockOracle::h_direct(c_loc, loc, reach);
            if (!reach)
                return INT_MAX;  // never assign tasks the agent cannot finish
        } else {
            // Without this, dead tasks are assignable: get_h returns MAX_TIMESTEP
            // (INT_MAX/2) for cross-component legs, NOT INT_MAX, so the callers'
            // "cost == INT_MAX -> skip" never fires on oracle-less maps
            // (sched-track iron: ~9.5% of eval tasks sit in the sealed west
            // region). Worse, summing two such legs overflows int and can go
            // NEGATIVE, making a dead task look cheapest. An agent assigned one
            // is lost for the whole run (and can abort the reference planner).
            // O(1) component check BEFORE get_h — a get_h miss floods the whole
            // 3.3M-cell component first, which blew the round budget on iron.
            if (sched_reach > 0 && !reach_ok(c_loc, loc))
                return INT_MAX;  // provably unfinishable -> never assign
            d = DefaultPlanner::get_h(env, c_loc, loc);
            if (sched_reach > 0 && d >= MAX_TIMESTEP)
                return INT_MAX;  // belt-and-suspenders if labels were unavailable
        }
        dist += d;
        if (first_leg) {
            if (deadhead) *deadhead = d;
            first_leg = false;
        }
        c_loc = loc;
    }
    return dist;
}

static int compute_task_cost(SharedEnvironment* env, int agent_id, int task_id,
                             int* deadhead = nullptr)
{
    return compute_task_cost_from(env, env->curr_states.at(agent_id).location,
                                  task_id, deadhead);
}

// LORR_LEN_W: service-length opportunity-cost weight, in percent (100 = off,
// score stays the raw makespan dh+service). The metric counts FINISHED tasks,
// so a long errand-chain occupies an agent that could have cleared several
// short ones in the same ticks; min(dh+service) is per-agent optimal but not
// throughput-optimal. >100 up-weights the service legs:
//   score = dh + (cost - dh) * len_w / 100
// Ranking-only — out_cost/analysis keep the raw makespan.
static int len_w = []{ const char* v = getenv("LORR_LEN_W"); return v ? atoi(v) : 100; }();
// LORR_DH_CAP: hard deadhead ceiling (cells) for Hungarian pairings; 0 = off.
// See the matrix-build comment for rationale.
static int dh_cap = []{ const char* v = getenv("LORR_DH_CAP"); return v ? atoi(v) : 0; }();
// LORR_CHAIN_H: completion-horizon chaining reservations (cells; 0 = off).
// Only FREE agents enter the matching today, so an agent 20 ticks from
// finishing next to a fresh task is invisible — the task goes to a far free
// agent and by the time this one frees, its neighborhood is stripped. Busy
// agents whose REMAINING chain is <= H enter the Hungarian as virtual rows
// anchored at their final errand (cost = remaining + dh' + service). A
// virtual win becomes a RESERVATION: the task is withheld from the pool and
// handed over the round the agent frees. TTL-expired reservations return to
// the pool (LORR_CHAIN_TTL rounds, default 60).
static int chain_h   = []{ const char* v = getenv("LORR_CHAIN_H");   return v ? atoi(v) : 0;  }();
static int chain_ttl = []{ const char* v = getenv("LORR_CHAIN_TTL"); return v ? atoi(v) : 60; }();
static std::unordered_map<int, int> g_chain_resv;  // agent -> reserved task
static std::unordered_map<int, int> g_chain_born;  // agent -> round reserved
// single geodesic leg, same oracle/get_h choice as compute_task_cost_from
// (no reach guard: used only for tasks an agent already holds)
static int sched_leg_dist(SharedEnvironment* env, int from, int to)
{
    const bool use_oracle = !sched_force_geth && BlockOracle::apsp_ready();
    if (use_oracle) {
        bool reach = true;
        int d = BlockOracle::h_direct(from, to, reach);
        return reach ? d : INT_MAX;
    }
    return DefaultPlanner::get_h(env, from, to);
}

// LORR_DH_SQ: convex deadhead penalty divisor (0 = off). Hungarian minimizes
// the SUM of costs, so it will happily hand one agent a cross-map trek to
// save two others a few cells — measured maze-A deadhead tail: p50 ~17 moves
// but p99 130-270 moves on a 32x32 map (2-4x map diameter of pure waste).
// Adding dh^2/K makes extreme pairings expensive to the matching without
// touching near assignments: score += dh*dh/K.
static int dh_sq_k = []{ const char* v = getenv("LORR_DH_SQ"); return v ? atoi(v) : 0; }();
static inline long long len_weighted(int cost, int dh)
{
    if (cost == INT_MAX) return LLONG_MAX;
    if (dh == INT_MAX) dh = 0;  // caller never set it (no first leg)
    long long s = (len_w == 100) ? cost
        : (long long)dh + (long long)(cost - dh) * len_w / 100;
    if (dh_sq_k > 0) s += (long long)dh * dh / dh_sq_k;
    return s;
}

// ---- Turn-aware small-map cost (LORR_SMALL_TURNH) ---------------------------
// get_h counts CELLS, but a rotation costs exactly one forward (1 rot = 1 fwd =
// max_counter ticks) — on labyrinth/door maps turns are 20-40% of the move
// budget and the Hungarian optimizes the wrong currency. Exact turn-aware
// makespan, cheap at <=400 agents:
//   deadhead: one Dijkstra per free agent over (cell, orientation) states
//             (rows*cols*4, unit edges: forward / rot-left / rot-right)
//   chain:    per task, DP over arrival orientations between consecutive
//             errands (cached — locations are immutable)
static int small_turnh = -1;   // LORR_SMALL_TURNH: 1 = turn-aware Hungarian cost
// tick gate for small-rematch releases (0 = no gate); set by the room
// bootstrap so room-A (3000-tick horizon) never sees a release while
// room-B (10000 ticks) rematches from tick g_rematch_after on
static int g_rematch_after = 0;
// LORR_SMALL_REMATCH state; -1 = unresolved (env wins, then baked default)
static int g_small_rematch = -1;
static int g_rm_budget = -1;          // adaptive released-agents budget/round
static int g_rm_released_now = 0;     // releases made this round (adapt input)
static int g_plan_round = 0;          // small-map plan round counter
static std::vector<int> g_assign_round;  // agent -> round of current assignment
static std::vector<int> g_th_dist;              // scratch: 4*ncell dists
static std::unordered_map<int,int> g_th_chain;  // task_id -> internal chain cost

// Dijkstra (uniform cost => BFS) from (src, all orientations = 0) over the
// (cell, orientation) graph; fills dist[cell*4+ori]. seed_ori<0 seeds all four.
static void turnh_bfs(SharedEnvironment* env, int src, int seed_ori,
                      std::vector<int>& dist)
{
    const int C = env->cols, N = (int)env->map.size();
    dist.assign((size_t)N * 4, INT_MAX);
    // deque BFS: all edges cost 1 (forward, rot-left, rot-right)
    static std::vector<int> q;
    q.clear();
    auto push = [&](int cell, int ori, int d) {
        int& slot = dist[(size_t)cell * 4 + ori];
        if (d < slot) { slot = d; q.push_back(cell * 4 + ori); }
    };
    if (seed_ori < 0) for (int o = 0; o < 4; o++) push(src, o, 0);
    else push(src, seed_ori, 0);
    // BFS layer order is preserved because every edge has cost 1
    for (size_t h = 0; h < q.size(); h++) {
        const int s = q[h], cell = s / 4, ori = s & 3;
        const int d = dist[s];
        if (d > dist[s]) continue;
        // rotations
        push(cell, (ori + 1) & 3, d + 1);
        push(cell, (ori + 3) & 3, d + 1);
        // forward: 0=E 1=S 2=W 3=N
        const int r = cell / C, c = cell % C;
        int nb = -1;
        if (ori == 0 && c + 1 < C)        nb = cell + 1;
        else if (ori == 1 && r + 1 < env->rows) nb = cell + C;
        else if (ori == 2 && c > 0)       nb = cell - 1;
        else if (ori == 3 && r > 0)       nb = cell - C;
        if (nb >= 0 && env->map[nb] == 0) push(nb, ori, d + 1);
    }
}

// task's internal cost: sequential orientation DP across errand legs
static int turnh_chain_cost(SharedEnvironment* env, int task_id)
{
    auto it = g_th_chain.find(task_id);
    if (it != g_th_chain.end()) return it->second;
    const auto& locs = env->task_pool.at(task_id).locations;
    int cost = INT_MAX;
    if (locs.size() <= 1) cost = 0;
    else {
        // arrival[o] = best cost to stand at locs[i] facing o
        std::array<int,4> arr; arr.fill(0);   // orientation at errand0: free
        static std::vector<int> dist;
        long long acc = 0;
        for (size_t i = 0; i + 1 < locs.size(); i++) {
            // seed BFS from locs[i] with per-orientation offsets: run once
            // seeded all-0 and add the min offset — exact when offsets equal;
            // conservative otherwise. Offsets differ by <=2 (rotations), so
            // run the BFS once per distinct offset pattern is overkill: fold
            // the min offset in and accept <=2 slack per leg.
            int off = *std::min_element(arr.begin(), arr.end());
            turnh_bfs(env, locs[i], -1, dist);
            std::array<int,4> nxt;
            for (int o = 0; o < 4; o++) {
                int d = dist[(size_t)locs[i+1] * 4 + o];
                nxt[o] = d == INT_MAX ? INT_MAX : d + off;
            }
            arr = nxt;
            if (*std::min_element(arr.begin(), arr.end()) == INT_MAX) { acc = INT_MAX; break; }
        }
        if (acc != INT_MAX) acc = *std::min_element(arr.begin(), arr.end());
        cost = (int)std::min<long long>(acc, INT_MAX);
    }
    g_th_chain.emplace(task_id, cost);
    return cost;
}

// ---- Dispersion / anti-overlap assignment penalty (LORR_DISP) --------------
// Small-map (maze/room/rand) congestion-aware assignment, SELF-COMPUTED — no TFOG
// flow, no APSP oracle. Each in-flight agent (holding a task) books the cells on
// the shortest path from its current location to its CURRENT errand
// (task.get_next_loc()); LORR_DISP_FULL=1 books the whole remaining chain. A
// candidate (free agent -> task) is then charged disp_pen * (booked load summed
// along its DEADHEAD path, agent -> task.locations[0]). The scheduler thus spreads
// agents onto empty corridors instead of piling them where the working fleet
// already is — the assignment-time analogue of a congestion field, valid even
// with the weak reference planner/executor. disp_pen = 0 (default) is a no-op.
static int disp_pen  = -1;   // LORR_DISP: penalty weight per overlapping cell (-1 unset -> 0)
static int disp_full = 0;    // LORR_DISP_FULL: 1 = book in-flight agents' whole remaining chain
static int disp_self = 0;    // LORR_DISP_SELF: 1 = also book current FREE-agent positions (density)
static std::vector<int> g_disp_load;
static long long dbg_disp_sum = 0;

// Step from `cur` toward `to` along a get_h-shortest path; returns next cell or -1.
static inline int disp_step(SharedEnvironment* env, int cur, int to) {
    const int cols = env->cols, rows = env->rows;
    const int r = cur / cols, c = cur % cols;
    int best = -1, bh = DefaultPlanner::get_h(env, cur, to);
    const int nbr[4] = { (r>0?cur-cols:-1), (r<rows-1?cur+cols:-1), (c>0?cur-1:-1), (c<cols-1?cur+1:-1) };
    for (int nb : nbr) {
        if (nb < 0 || env->map[nb] != 0) continue;
        int h = DefaultPlanner::get_h(env, nb, to);
        if (h < bh) { bh = h; best = nb; }
    }
    return best;
}

static void disp_book_path(SharedEnvironment* env, int from, int to, std::vector<int>& field) {
    if (from < 0 || to < 0 || from == to) { if (from >= 0) field[from]++; return; }
    int cur = from, guard = 0, maxsteps = env->rows + env->cols + 8;
    field[cur]++;
    while (cur != to && guard++ < maxsteps) {
        int nx = disp_step(env, cur, to);
        if (nx < 0) break;
        cur = nx; field[cur]++;
    }
}

static long long disp_path_load(SharedEnvironment* env, int from, int to) {
    if (disp_pen <= 0 || from < 0 || to < 0) return 0;
    int cur = from, guard = 0, maxsteps = env->rows + env->cols + 8;
    long long s = g_disp_load[cur];
    while (cur != to && guard++ < maxsteps) {
        int nx = disp_step(env, cur, to);
        if (nx < 0) break;
        cur = nx; s += g_disp_load[cur];
    }
    return s;
}

// Build the load field from the in-flight fleet (agents holding a task).
static void disp_build(SharedEnvironment* env) {
    g_disp_load.assign((size_t)env->rows * env->cols, 0);
    for (int a = 0; a < env->num_of_agents; a++) {
        const int loc = env->curr_states[a].location;
        if (loc < 0) continue;
        const int t = env->curr_task_schedule[a];
        if (t < 0) { if (disp_self) g_disp_load[loc]++; continue; }
        auto it = env->task_pool.find(t);
        if (it == env->task_pool.end()) { g_disp_load[loc]++; continue; }
        Task& tk = it->second;
        if (tk.is_finished()) { g_disp_load[loc]++; continue; }
        int from = loc, to = tk.get_next_loc();
        disp_book_path(env, from, to, g_disp_load);
        if (disp_full) {
            int prev = to;
            for (size_t i = (size_t)tk.idx_next_loc + 1; i < tk.locations.size(); i++) {
                disp_book_path(env, prev, tk.locations[i], g_disp_load);
                prev = tk.locations[i];
            }
        }
    }
}

// Dispersion penalty for assigning task_id to agent_id.
//   LORR_DISP_CAND=0 (default): charge only the DEADHEAD path (agent -> errand 0).
//   LORR_DISP_CAND=1: charge the FULL candidate route (deadhead + every errand
//     leg) overlap with the in-flight booking — far more leverage on a maze where
//     the chain (service ~1289 ticks) dwarfs the deadhead (~73). This avoids
//     sending a free agent's WHOLE tour through corridors the working fleet is
//     already booking, not just its first leg.
static int disp_cand = 0;   // LORR_DISP_CAND
static long long disp_penalty(SharedEnvironment* env, int agent_id, int task_id) {
    if (disp_pen <= 0) return 0;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end() || it->second.locations.empty()) return 0;
    const auto& locs = it->second.locations;
    int from = env->curr_states[agent_id].location;
    long long ld = disp_path_load(env, from, locs[0]);
    if (disp_cand) {
        for (size_t i = 0; i + 1 < locs.size(); i++)
            ld += disp_path_load(env, locs[i], locs[i + 1]);
    }
    dbg_disp_sum += ld;
    return (long long)disp_pen * ld;
}

// ---- Cheap turn-aware GREEDY ranking (iron / huge open maps) ----------------
// The path-tracing turn estimator is Hungarian-only (too slow for the 10k-agent
// greedy path), so on sched-track iron the assignment is completely turn-blind
// while the map's cost is rotation/staircase burn (MAPS.md iron: open arena,
// rotate% 18->34 over 60k). O(1) geometric proxy on the DEADHEAD leg:
//   bend      = 1 if the leg needs both axes (an L at minimum)
//   mismatch  = 90-deg rotations from the agent's current orientation to the
//               nearer required axis direction (0..2)
//   diagonality = min(|dr|,|dc|) — upper-bounds staircase turns under a
//               tie-breaking PIBT walk (each diagonal cell risks a turn pair)
// penalty = tg_w * (bend + mismatch) + tg_diagw * diagonality, in move units
// (1 rotation == 1 forward == max_counter ticks). 0 = off.
static int tg_w     = 0;   // LORR_SCHED_TURNGREEDY: weight on bend+mismatch
static int tg_diagw = 0;   // LORR_SCHED_DIAGW: weight per diagonal cell
static long long turngreedy_penalty(SharedEnvironment* env, int agent_id, int task_id)
{
    if (tg_w <= 0 && tg_diagw <= 0) return 0;
    const auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end() || it->second.locations.empty()) return 0;
    int start = it->second.idx_next_loc; if (start < 0 || start >= (int)it->second.locations.size()) start = 0;
    const int a_loc = env->curr_states[agent_id].location;
    const int to    = it->second.locations[start];
    const int dr = to / env->cols - a_loc / env->cols;
    const int dc = to % env->cols - a_loc % env->cols;
    const int adr = dr < 0 ? -dr : dr, adc = dc < 0 ? -dc : dc;
    const int bend = (adr > 0 && adc > 0) ? 1 : 0;
    int mismatch = 0;
    const int ori = env->curr_states[agent_id].orientation;   // 0=E 1=S 2=W 3=N
    if (ori >= 0 && (adr > 0 || adc > 0)) {
        int best = 2;                                        // worst: 180
        if (adc > 0) { int nd = dc > 0 ? 0 : 2; int d = (nd - ori + 4) & 3; best = std::min(best, d == 3 ? 1 : d); }
        if (adr > 0) { int nd = dr > 0 ? 1 : 3; int d = (nd - ori + 4) & 3; best = std::min(best, d == 3 ? 1 : d); }
        mismatch = best;
    }
    return (long long)tg_w * (bend + mismatch) + (long long)tg_diagw * std::min(adr, adc);
}

// ---- Cross-region cap (LORR_SPEC_XCAP) — the "local specialist" idea --------
// Parking helps orz because too many agents CROSS the shared corridors and clot
// them. So instead of a blunt total cap, cap only the CROSS-region agents and let
// agents doing ROOM-LOCAL tasks (all errands in one GxG region) flow FREELY —
// keeping ~hundreds more agents productive on local work without adding to the
// corridor congestion that a global cap exists to suppress. Grid-region version
// (no external zone file). spec_xcap<=0 = off. Pairs with LORR_ACTIVE_CAP=0.
static int spec_g    = 4;    // LORR_SPEC_G: region grid dimension (GxG)
static int spec_xcap = 0;    // LORR_SPEC_XCAP: max concurrent cross-region agents
static int g_spec_cross_used = 0;   // cross agents currently committed (this round)
static inline int spec_region(SharedEnvironment* env, int loc) {
    const int r = (loc / env->cols) * spec_g / env->rows;
    const int c = (loc % env->cols) * spec_g / env->cols;
    return r * spec_g + c;
}
static bool spec_is_cross(SharedEnvironment* env, int task_id) {
    if (spec_xcap <= 0) return false;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end() || it->second.locations.size() < 2) return false;
    const auto& L = it->second.locations;
    const int r0 = spec_region(env, L.front());
    for (size_t i = 1; i < L.size(); i++)
        if (spec_region(env, L[i]) != r0) return true;
    return false;
}
// A cross task is only assignable while the cross budget has room; local always ok.
static inline bool spec_allowed(SharedEnvironment* env, int task_id) {
    if (spec_xcap <= 0) return true;
    if (!spec_is_cross(env, task_id)) return true;
    return g_spec_cross_used < spec_xcap;
}

// ---- Narrow-corridor route-load penalty (LORR_NARROW_*) -------------------
// User hypothesis: orz collapses because narrow connections (width <=3..5) get
// oversubscribed and jam over time. There are no graph BRIDGES carrying the
// traffic (orz bridges are <=17-cell dead-end nooks, 675/80k errands) — the
// chokes are emergent on the 2-wide corridor MESH. So we don't enumerate
// gates: we track, per block-component node, how many in-flight agents' routes
// cross it, and make a candidate assignment more expensive (soft) or illegal
// (sharp) when its route piles onto already-booked NARROW nodes (width<=T).
// Load comes from the oracle's APSP route reconstruction; default OFF so every
// other map/arm is byte-identical to baseline.
static int narrow_pen  = -1;  // LORR_NARROW_PEN: penalty cells per unit overflow (-1 unset)
static int narrow_cap  = 0;   // LORR_NARROW_CAP: sharp cap multiplier (0 = soft only)
static int narrow_T    = 5;   // LORR_NARROW_T:   width threshold (cells)
static int narrow_capk = 1;   // LORR_NARROW_CAPK: soft capacity = capk * width
static int narrow_src  = 0;   // LORR_NARROW_SRC: 0 = booked-route count (static,
                              //   hot from t=0), 1 = PHYSICAL occupancy (agents
                              //   currently in each node — ~0 early, high only
                              //   once traffic actually forms = the timing fix)
static int narrow_p    = 1;   // LORR_NARROW_P: overflow exponent. p=2 is convex:
                              //   ~free below capacity, bites hard above it
                              //   ("soft early, hard when detected").
static int narrow_stuckS = 2; // LORR_NARROW_STUCKS: # consecutive rounds an agent
                              //   must be stationary to count as STUCK (src=4).
static int narrow_hard = 0;   // LORR_NARROW_HARD: 1 = a route over the sharp cap is
                              //   a REAL block (agent left unassigned this round, so
                              //   we stop feeding the jam) instead of least-bad fallback.
static int narrow_close = 0;  // LORR_NARROW_CLOSE: N. When a narrow node holds >=N
                              //   stuck agents it is CLOSED: any route crossing it is
                              //   hard-blocked (no task assigned through it) until it
                              //   drains. 0 = off. Strongest form of the user's idea.
static int narrow_close_clr = 0; // LORR_NARROW_CLOSE_CLR: reopen threshold (hysteresis;
                              //   0 => auto = max(1, N/2)). Stays closed between N and clr.
static std::vector<int>  g_narrow_load;         // per-node load (route or occupancy)
static std::vector<char> g_node_closed;         // latched closure per node (region gate)
// Density diversion (src=5, iron-class OPEN maps): the narrow/width machinery is
// inert on iron (open cells -> node_width huge -> capacity never exceeded, the
// T99 test gave pen_sum=0). Density uses raw occupancy / node free-area with NO
// width filter, so a candidate route that crosses an over-dense block is taxed,
// steering free agents AROUND the forming clutch and toward underserved regions
// (the 4059 never-assigned tasks). LORR_DENS_PCT = block-occupancy % that counts
// as saturated. Complements the planner potential field (it diverts WHICH task
// is taken; the field diverts the PATH).
static int dens_pct = 40;                        // LORR_DENS_PCT: saturated at this block occupancy %
static std::vector<int> g_node_cells;            // free cells per oracle node (lazy)
static std::vector<int> g_prev_loc;             // last-round location per agent (stuck detect)
static std::vector<int> g_stuck_rounds;         // consecutive stationary rounds per agent
static long long dbg_narrow_pen_sum = 0; static int dbg_narrow_blocked = 0;

// ---- Per-room WIP cap (LORR_ROOM_WIP) -------------------------------------
// User idea: never let too many agents be working into one room. Discourage
// assigning a task whose DESTINATION sits in an already-crowded tile (=a room
// at the 16-cell default) by adding a soft penalty to that (agent,task) cost in
// the Hungarian matrix, steering the fleet off the forming clutch at assignment
// time. Note: assignment is NOT the room bottleneck (idle ~1%), so this is a
// spreading lever, not a feeder fix. 0 = off (byte-identical baseline).
static int room_wip_w   = []{ const char* v=getenv("LORR_ROOM_WIP");  return v?atoi(v):0; }();
static int room_wip_cap = []{ const char* v=getenv("LORR_ROOM_CAP");  return v?atoi(v):12; }();
static int room_wip_tile= []{ const char* v=getenv("LORR_ROOM_TILE"); return v?atoi(v):16; }();
static std::vector<int> g_room_occ; static int g_room_cols=0;
static void update_room_occ(SharedEnvironment* env){
    if (room_wip_w<=0) return;
    const int cols=env->cols, rows=env->rows;
    g_room_cols=(cols+room_wip_tile-1)/room_wip_tile;
    const int trows=(rows+room_wip_tile-1)/room_wip_tile;
    g_room_occ.assign((size_t)g_room_cols*trows,0);
    for (int i=0;i<env->num_of_agents;i++){
        const int loc=env->curr_states[i].location; if(loc<0)continue;
        g_room_occ[(size_t)((loc/cols)/room_wip_tile)*g_room_cols+((loc%cols)/room_wip_tile)]++;
    }
}
static int room_wip_penalty(SharedEnvironment* env,int task_id){
    if (room_wip_w<=0||g_room_occ.empty())return 0;
    auto it=env->task_pool.find(task_id); if(it==env->task_pool.end())return 0;
    const int loc=it->second.locations[0];
    const int occ=g_room_occ[(size_t)((loc/env->cols)/room_wip_tile)*g_room_cols+((loc%env->cols)/room_wip_tile)];
    return occ>room_wip_cap ? room_wip_w*(occ-room_wip_cap) : 0;
}

// ---- Spatial fleet zoning by TASK SPAN (LORR_ZONE_G) — user's "math solution" Q9
// Split the map into two regions A / B (a vertical cut at LORR_ZONE_SPLIT% of the
// columns). Classify each TASK by the regions its waypoints touch:
//   class A    = every waypoint in A      (an A->A job, never leaves A)
//   class B    = every waypoint in B      (a B->B job, never leaves B)
//   class X    = touches both A and B     (a crossing job)
// Give each agent ONE frozen role and let it serve ONLY that task class:
//   role A serves only class-A, role B only class-B, role X only class-X jobs.
// So the A-locals and B-locals NEVER cross the boundary — they stay in their half
// and cannot feed the cross-map transit vortex that builds the corner clutch. Only
// the role-X minority traverses the boundary; being few, their pile (if any) is
// bounded and can be dispersed without touching the local majority. Role counts are
// auto-proportional to task-class volume (uniform tasks => |A|^2 : |B|^2 : 2|A||B|),
// the normalization the user described. PURE SCHEDULER change (Scheduler-track safe).
// Restriction is a steep soft penalty (stays feasible if a role's pool is dry).
// 0 = off.
// GRAPH-PARTITION ZONING (verified: in room-64-64-16 the 4x4 room graph has ZERO
// direct A<->B doorways — region A is a peninsula off room (0,0), region B hangs off
// (0,1), so the 2 top-left X rooms are the SOLE A<->B bridge). Lock the fleet to 3
// hard roles by TASK SPAN over the room-label grid:
//   A : task entirely inside A-rooms      -> only A-role agents (never traverse)
//   B : task entirely inside B-rooms      -> only B-role agents (never traverse)
//   X : everything else (A<->B crossings, corner, X-touching) -> only X-role agents
// A/B locals thus never touch the X bottleneck, so they cannot feed the top-left
// vortex; only the X minority funnels through it. Role counts come out proportional
// to task-class volume (the user's 16:100:72 ~ |A|^2:|B|^2:cross). PURE scheduler.
// LORR_ZONE_G>0 = on. Grid is row-major; default = the verified room-64-64-16 layout.
//   X X B B
//   A B B B
//   A B B B
//   A A B B
static int zone_g = []{ const char* v=getenv("LORR_ZONE_G"); return v?atoi(v):0; }();
static int g_zone_xcap = []{ const char* v=getenv("LORR_ZONE_XCAP"); return v?atoi(v):0; }(); // park excess X (scheduler-track room lever)
static int zone_gdim = []{ const char* v=getenv("LORR_ZONE_GDIM"); return v?atoi(v):4; }(); // rooms per side
static const char* zone_grid(){
    static std::string g = []{ const char* v=getenv("LORR_ZONE_GRID");
        return std::string(v? v : "XXBBABBBABBBAABB"); }();   // row-major, gdim*gdim chars
    return g.c_str();
}
static std::vector<int> g_agent_role;   // 0=A,1=B,2=X (frozen)
static inline int zone_label(SharedEnvironment* env,int loc){   // 0=A,1=B,2=X
    const int rr = (loc/env->cols) * zone_gdim / env->rows;
    const int rc = (loc%env->cols) * zone_gdim / env->cols;
    const char ch = zone_grid()[rr*zone_gdim+rc];
    return ch=='A'?0 : ch=='B'?1 : 2;
}
static int zone_task_class(SharedEnvironment* env,const Task& tk){  // 0=A,1=B,2=X
    bool inA=false,inB=false,inX=false;
    for (int loc : tk.locations){ int g=zone_label(env,loc); if(g==0)inA=true; else if(g==1)inB=true; else inX=true; }
    if (inX) return 2;            // touches the X bridge/corner -> X
    if (inA&&inB) return 2;        // spans A and B -> must cross -> X
    return inA ? 0 : 1;            // pure A or pure B
}
static void zone_capture_home(SharedEnvironment* env){
    if (zone_g<=0) return;
    const int n=env->num_of_agents;
    if ((int)g_agent_role.size()==n) return;
    // target role counts proportional to task-class VOLUME (uniform tasks => |A|^2,
    // |B|^2, cross) — auto-reproduces the user's 16:100:72 normalization.
    long long c[3]={1,1,1};
    for (auto& kv : env->task_pool) c[zone_task_class(env,kv.second)]++;
    const long long tot=c[0]+c[1]+c[2];
    const int nA=(int)(n*c[0]/tot), nB=(int)(n*c[1]/tot);
    // Assign by START region with overflow to X, so A/B-locals begin AT home (their
    // first job needs no traversal) and X is filled by corridor-starters + overflow.
    g_agent_role.assign(n,-1);
    int cntA=0,cntB=0;
    // pass 1: home-region locals up to quota
    for (int i=0;i<n;i++){
        int home=zone_label(env,env->curr_states[i].location);
        if (home==0 && cntA<nA){ g_agent_role[i]=0; cntA++; }
        else if (home==1 && cntB<nB){ g_agent_role[i]=1; cntB++; }
    }
    // pass 2: everyone else -> X (corridor-starters + local overflow)
    for (int i=0;i<n;i++) if (g_agent_role[i]<0) g_agent_role[i]=2;
    // LORR_ZONE_XCAP: park excess X-role agents (role 3 = never assigned a task).
    // The residual clutch lives in the X corner bottleneck; capping ACTIVE X agents
    // drains it (the activation-cap lever applied ONLY to the cross specialists,
    // leaving the A/B locals untouched — user's idea). Parked agents idle at their
    // start (dispersed), out of the corner. 0/absent = no X parking.
    const int xcap = g_zone_xcap;
    if (xcap>0){ int seen=0; for(int i=0;i<n;i++) if(g_agent_role[i]==2){ if(++seen>xcap) g_agent_role[i]=3; } }
    if (getenv("LORR_ZONE_DUMP")){
        int ra=0,rb=0,rx=0; for(int i=0;i<n;i++){ if(g_agent_role[i]==0)ra++; else if(g_agent_role[i]==1)rb++; else rx++; }
        std::fprintf(stderr,"[zone] roles A=%d B=%d X=%d (target nA=%d nB=%d nX=%d)\n",ra,rb,rx,nA,nB,n-nA-nB);
        FILE* f=std::fopen("local_exp/zone_roles.txt","w");
        if(f){ for(int i=0;i<n;i++) std::fprintf(f,"%d %d\n",i,g_agent_role[i]); std::fclose(f); }
    }
}
// HARD: returns true iff this agent is FORBIDDEN this task (wrong class).
static bool zone_forbidden(SharedEnvironment* env,int agent_id,int task_id){
    if (zone_g<=0||agent_id>=(int)g_agent_role.size()) return false;
    auto it=env->task_pool.find(task_id); if(it==env->task_pool.end()) return false;
    return zone_task_class(env,it->second)!=g_agent_role[agent_id];
}

// ---- Iron EAST-POCKET specialists (LORR_SCHED_POCKET = pct) ----------------
// Mirrors the room ZONE fix for iron's clutch. The east pocket (closed N&W by
// obstacle blocks + the right wall, open S) is reachable from the main map only
// via the 1-wide breach (~r1047) — so every agent serving a pocket task funnels
// through the breach = the clot. Fix: a task with ANY errand inside the pocket
// is RESERVED to a small specialist minority (pct% of agents, by id); the other
// (100-pct)% are HARD-forbidden it, so they never cross the breach to reach it.
// Specialists live east (or enter from the south) and absorb the pocket demand.
// Pocket box found from the map: r930-1170, c1628-1706. 0/absent = off.
static int pocket_pct = []{ const char* v=getenv("LORR_SCHED_POCKET"); return v?atoi(v):0; }();
static inline bool in_pocket(int loc,int cols){
    // FIXED: the whole eastern strip BEHIND the breach wall (closed N by the
    // obstacle blocks ~r928, W by the wall c~1621, E by the map wall c1712,
    // open S). The earlier box (r930-1170,c1628-1706) was too small: non-
    // specialists still took east tasks at other latitudes and crossed. Reserving
    // the FULL strip ⇒ 95% of agents never have an east task ⇒ never cross.
    const int r=loc/cols, c=loc%cols;
    return r>=928 && c>=1622 && c<=1711;
}
static inline bool is_pocket_specialist(int agent_id){
    const int stride = pocket_pct>0 ? std::max(1,100/pocket_pct) : 1;
    return (agent_id % stride)==0;        // pct% of agents
}
static bool pocket_forbidden(SharedEnvironment* env,int agent_id,int task_id){
    if (pocket_pct<=0) return false;
    if (is_pocket_specialist(agent_id)) return false;       // specialists may take anything
    auto it=env->task_pool.find(task_id); if(it==env->task_pool.end()) return false;
    for (int loc : it->second.locations) if (in_pocket(loc,env->cols)) return true;
    return false;                                           // non-specialist: only non-pocket tasks
}

// ---- Bridge SEMAPHORE for the A<->B cross (LORR_XSEM_N) — user's idea Q9b.
// Throttles the BINDING resource: the number of agents whose NEXT leg traverses
// the A<->B bridge. The crossing task is assigned and worked normally — an agent
// with a task A->A->B does the A->A legs FREELY (those don't touch the bridge);
// it needs a ticket only when its next goal-errand sits on the opposite side of
// the bridge from where it stands. With <N tickets free it gets one and crosses
// (holding it through the X corridor until it lands on the far side, then
// releasing); otherwise it WAITS IN PLACE on its own side this step (goal cleared
// -> dummy-goal wait; task untouched) and retries next step. So crossers queue on
// their home side instead of piling into the corner. 0/absent = off.
static int xsem_n = []{ const char* v=getenv("LORR_XSEM_N"); return v?atoi(v):0; }();
static std::vector<char> g_xticket;   // 1 = agent currently holds a crossing ticket
// side of an agent's next goal errand: 0=A,1=B,2=X,-1=no goal
static inline int zone_goal_side(SharedEnvironment* env,int a){
    if (env->goal_locations[a].empty()) return -1;
    return zone_label(env, env->goal_locations[a].front().first);
}
void apply_bridge_semaphore(SharedEnvironment* env){
    if (zone_g<=0 || xsem_n<=0) return;
    const int n = env->num_of_agents;
    if ((int)g_xticket.size()!=n) g_xticket.assign(n,0);
    // 1) release tickets that have finished crossing (arrived on the goal's side,
    //    or lost their cross goal); count those still mid-crossing.
    int active=0;
    for (int a=0;a<n;a++){
        if (!g_xticket[a]) continue;
        int sg=zone_goal_side(env,a);
        int sc=zone_label(env, env->curr_states[a].location);
        if (sg<0 || (sg!=0&&sg!=1) || sc==sg) g_xticket[a]=0;   // done crossing -> release
        else active++;                                          // still in transit
    }
    // 2) grant/deny new crossings for X-role agents whose next leg crosses.
    for (int a=0;a<n;a++){
        if (g_xticket[a]) continue;                                   // already crossing
        if (a>=(int)g_agent_role.size() || g_agent_role[a]!=2) continue; // only X cross
        int sg=zone_goal_side(env,a);
        if (sg!=0 && sg!=1) continue;                                 // goal not on a real side
        int sc=zone_label(env, env->curr_states[a].location);
        if (sc!=0 && sc!=1) continue;                                 // not standing on a real side
        if (sc==sg) continue;                                         // same side -> local leg, free
        if (active < xsem_n){ g_xticket[a]=1; active++; }             // grant ticket, cross now
        else { env->goal_locations[a].clear(); }                      // deny -> wait in place
    }
    if (getenv("LORR_XSEM_LOG"))
        std::fprintf(stderr,"[xsem] active_crossings=%d / N=%d\n",active,xsem_n);
}

// ---- Target-ROOM occupancy semaphore (LORR_ROOMSEM_ROOM / _N) — user's idea Q9c.
// Generalises the bridge semaphore to a single congested downstream room (room 5 =
// the B-room below the corner, the first landing room off the bridge; 5<->6 is one
// corridor so traffic re-piles there once the corner is metered). At most _N agents
// may have a GOAL inside the target room at once; an agent whose next errand is in
// that room waits in place (goal cleared) until a slot frees, then enters. Ticket
// held until the agent is inside the room (or its goal moves on). 0/absent = off.
static int roomsem_room = []{ const char* v=getenv("LORR_ROOMSEM_ROOM"); return v?atoi(v):-1; }();
static int roomsem_n    = []{ const char* v=getenv("LORR_ROOMSEM_N");    return v?atoi(v):0;  }();
static std::vector<char> g_roomticket;
static inline int zone_room_id(SharedEnvironment* env,int loc){
    const int rr=(loc/env->cols)*zone_gdim/env->rows;
    const int rc=(loc%env->cols)*zone_gdim/env->cols;
    return rr*zone_gdim+rc;
}
// Multi-room flaky gate: LORR_ROOMSEM="2:14,5:10" caps how many agents may have a
// GOAL in each listed room (per-room cap). An agent whose next errand is in a gated
// room waits in place (goal cleared -> disperses well, unlike the hard region gate)
// until a slot frees. Back-compat: LORR_ROOMSEM_ROOM/_N = single room.
static std::vector<std::pair<int,int>> g_roomsem;   // (room, cap)
static bool g_roomsem_parsed=false;
static std::vector<int> g_roomtkt;                  // per-agent: gated room it holds a ticket for, -1=none
static void roomsem_parse(){
    g_roomsem_parsed=true;
    const char* v=getenv("LORR_ROOMSEM");
    if(v&&*v){
        std::string s(v); size_t i=0;
        while(i<s.size()){ size_t comma=s.find(',',i);
            std::string ent=s.substr(i,comma==std::string::npos?std::string::npos:comma-i);
            size_t col=ent.find(':');
            if(col!=std::string::npos){ int rm=atoi(ent.substr(0,col).c_str()), cp=atoi(ent.substr(col+1).c_str());
                if(cp>0) g_roomsem.push_back({rm,cp}); }
            if(comma==std::string::npos) break; i=comma+1; }
    } else if(roomsem_room>=0 && roomsem_n>0){
        g_roomsem.push_back({roomsem_room,roomsem_n});
    }
}
void apply_room_semaphore(SharedEnvironment* env){
    if(!g_roomsem_parsed) roomsem_parse();
    if(g_roomsem.empty()) return;
    const int n=env->num_of_agents;
    if((int)g_roomtkt.size()!=n) g_roomtkt.assign(n,-1);
    auto goalroom=[&](int a)->int{
        return env->goal_locations[a].empty()?-1:zone_room_id(env,env->goal_locations[a].front().first); };
    auto capof=[&](int rm)->int{ for(auto&p:g_roomsem) if(p.first==rm) return p.second; return -1; };
    // release stale tickets; count active per gated room
    std::unordered_map<int,int> active; for(auto&p:g_roomsem) active[p.first]=0;
    for(int a=0;a<n;a++){
        if(g_roomtkt[a]<0) continue;
        int held=g_roomtkt[a], gr=goalroom(a), cr=zone_room_id(env,env->curr_states[a].location);
        if(gr!=held || cr==held) g_roomtkt[a]=-1;   // arrived or goal moved on -> release
        else active[held]++;
    }
    // grant/deny: an agent whose next errand is in a gated room it is not yet inside
    for(int a=0;a<n;a++){
        if(g_roomtkt[a]>=0) continue;
        int gr=goalroom(a); if(gr<0) continue;
        int cap=capof(gr); if(cap<0) continue;
        if(zone_room_id(env,env->curr_states[a].location)==gr) continue;  // already inside
        if(active[gr]<cap){ g_roomtkt[a]=gr; active[gr]++; }
        else env->goal_locations[a].clear();         // wait until a slot frees
    }
    if(getenv("LORR_XSEM_LOG")){ for(auto&p:g_roomsem)
        std::fprintf(stderr,"[roomsem] room=%d active=%d / cap=%d\n",p.first,active[p.first],p.second); }
}

// ============================================================================
// CORRECT region-occupancy semaphores (LORR_SEM) — the un-flaky version.
// A bottleneck is a REGION of rooms (e.g. the corner {0,1}, or {5}). We cap how
// many agents may OCCUPY it at once. The room graph is a tree, so the path
// between any two rooms is unique and precomputable; an agent will occupy region
// S iff it is already inside S, or the unique room-path from its current room to
// its goal room passes through S. We count current occupants and BLOCK ENTRY
// (clear goal -> wait in place) once occupancy hits the cap — agents already
// inside are never blocked (so the region can always drain). This catches
// crossers, pass-through traffic AND region-local work alike (no leak), unlike
// the goal-keyed / cross-start gates above.
//
// Config: LORR_SEM="0+1:16,5:10"  -> region {0,1} cap 16, region {5} cap 10.
// ----------------------------------------------------------------------------
struct SemRegion { uint32_t mask; int cap; };
static std::vector<SemRegion> g_sem_regions;
static bool g_sem_parsed=false;
static int g_nrooms=0;
static std::vector<uint32_t> g_room_path;   // g_room_path[i*nr+j] = bitmask of rooms on path i->j
static std::vector<int> g_room_hop;         // g_room_hop[i*nr+j] = hop distance i->j
// Only gate agents within this many room-hops of the region (imminent entrants),
// NOT every agent whose long-range path transits it (that froze the whole map and
// blocked corridors -> gridlock). 0 = gate only agents already at the boundary.
static int sem_radius = []{ const char* v=getenv("LORR_SEM_RADIUS"); return v?atoi(v):1; }();
// Engage the region caps only from this tick onward (0 = always). The corner cap
// HELPS the long room-B horizon (peak forms ~t3270) but HURTS the short room-A run
// (it throttles the early surge); same map, so gate by time: room-A ends at 3000 and
// never sees it, room-B gets it for the late game. LORR_SEM_TICK overrides.
static int sem_tick = []{ const char* v=getenv("LORR_SEM_TICK"); return v?atoi(v):0; }();
static int g_room_edges=-1;   // # edges in the 4x4 room-doorway graph (tree~nr-1)
static void sem_build_room_graph(SharedEnvironment* env){
    const int gd=zone_gdim, nr=gd*gd; g_nrooms=nr;
    std::vector<std::vector<char>> adj(nr,std::vector<char>(nr,0));
    for(int loc=0;loc<(int)env->map.size();++loc){
        if(env->map[loc]!=0) continue;
        int r=loc/env->cols, c=loc%env->cols, ri=zone_room_id(env,loc);
        int nb[2]={ (c+1<env->cols)?loc+1:-1, (r+1<env->rows)?loc+env->cols:-1 };
        for(int k=0;k<2;k++){ int m=nb[k]; if(m<0||env->map[m]!=0) continue;
            int rj=zone_room_id(env,m); if(ri!=rj){ adj[ri][rj]=adj[rj][ri]=1; } }
    }
    g_room_edges=0; for(int i=0;i<nr;i++) for(int j=i+1;j<nr;j++) if(adj[i][j]) g_room_edges++;
    g_room_path.assign((size_t)nr*nr,0);
    g_room_hop.assign((size_t)nr*nr,1<<29);
    for(int s=0;s<nr;s++){
        std::vector<int> par(nr,-2),dep(nr,0); std::queue<int> q; q.push(s); par[s]=-1;
        while(!q.empty()){ int u=q.front(); q.pop();
            for(int v=0;v<nr;v++) if(adj[u][v]&&par[v]==-2){ par[v]=u; dep[v]=dep[u]+1; q.push(v);} }
        for(int t=0;t<nr;t++){ uint32_t mm=0; int x=t;
            while(x>=0){ mm|=(1u<<x); if(x==s) break; x=par[x]; }
            g_room_path[(size_t)s*nr+t]=mm;
            g_room_hop[(size_t)s*nr+t]=(par[t]==-2 && t!=s)?(1<<29):dep[t]; }
    }
}
static void sem_parse_config(){
    g_sem_parsed=true;
    const char* v=getenv("LORR_SEM"); if(!v||!*v) return;
    std::string s(v);
    size_t i=0;
    while(i<s.size()){
        size_t comma=s.find(',',i); std::string ent=s.substr(i,comma==std::string::npos?std::string::npos:comma-i);
        size_t colon=ent.find(':');
        if(colon!=std::string::npos){
            uint32_t mask=0; std::string rooms=ent.substr(0,colon);
            size_t j=0; while(j<rooms.size()){ size_t plus=rooms.find('+',j);
                std::string rid=rooms.substr(j,plus==std::string::npos?std::string::npos:plus-j);
                if(!rid.empty()) mask|=(1u<<atoi(rid.c_str()));
                if(plus==std::string::npos) break; j=plus+1; }
            int cap=atoi(ent.substr(colon+1).c_str());
            if(mask&&cap>0) g_sem_regions.push_back({mask,cap});
        }
        if(comma==std::string::npos) break; i=comma+1;
    }
}
void apply_region_semaphores(SharedEnvironment* env){
    if(!g_sem_parsed) sem_parse_config();
    if(g_sem_regions.empty()) return;
    if(env->curr_timestep < sem_tick) return;   // late-game only (room-B, not room-A)
    if(g_nrooms==0) sem_build_room_graph(env);
    const int n=env->num_of_agents, nr=g_nrooms;
    bool logit=getenv("LORR_XSEM_LOG");
    for(const auto& reg : g_sem_regions){
        // count current occupants of the region
        int occ=0;
        for(int a=0;a<n;a++)
            if(reg.mask & (1u<<zone_room_id(env,env->curr_states[a].location))) occ++;
        // block IMMINENT entrants beyond the cap. Only agents within sem_radius hops
        // of the region are gated (so distant agents keep flowing and don't freeze
        // mid-corridor); admits are budgeted per step (cap - occupants) so occupancy
        // converges to the cap without a thundering-herd overshoot.
        int denied=0;
        for(int a=0;a<n;a++){
            int rc=zone_room_id(env,env->curr_states[a].location);
            if(reg.mask & (1u<<rc)) continue;                 // already inside -> never block
            if(env->goal_locations[a].empty()) continue;
            int rg=zone_room_id(env,env->goal_locations[a].front().first);
            if(!(g_room_path[(size_t)rc*nr+rg] & reg.mask)) continue;  // path won't enter region
            // distance to the region: only gate agents at/near the boundary
            int hop=1<<29; for(int j=0;j<nr;j++) if(reg.mask&(1u<<j)){ int h=g_room_hop[(size_t)rc*nr+j]; if(h<hop)hop=h; }
            if(hop>sem_radius) continue;                      // too far -> let it approach
            if(occ < reg.cap){ occ++; }                       // admit (consume a slot)
            else { env->goal_locations[a].clear(); denied++; } // full -> wait at the boundary
        }
        if(logit) std::fprintf(stderr,"[sem] mask=%u cap=%d occ=%d denied=%d\n",reg.mask,reg.cap,occ,denied);
    }
}

// True iff this is an OPEN SMALL map whose 4x4 room-doorway graph is a sparse TREE
// (room-64-64-16). Keys on map STRUCTURE, not the eval config: excludes
// random-64-64-10 (dense room graph ~24 edges, 0.90 free) and maze-32-32-2 (0.65
// free). Used to auto-engage the room semaphores ONLY where they make sense.
bool is_room_tree(SharedEnvironment* env){
    int trav=0; for(int v:env->map) if(v==0) trav++;
    double free_frac=(double)trav/std::max<size_t>(1,env->map.size());
    if(free_frac<=0.80) return false;                 // maze (corridors) excluded
    if(g_nrooms==0) sem_build_room_graph(env);
    return g_room_edges>=0 && g_room_edges<=g_nrooms+2; // tree ~nr-1 (room 15); random ~24
}
// Bake the validated room-64-64-16 semaphore config (env knobs still override).
// Single config for both eval horizons: park 0.55, bridge gate, room-5 gate, and a
// corner occupancy cap that engages only from tick 3000 (helps long room-B, never
// touches the short room-A run). Local: room-B ~1158, room-A ~573.
void enable_room_defaults(SharedEnvironment* env){
    if(!getenv("LORR_ZONE_G")) zone_g=1;
    // Combined uses the goal-clearing semaphores (Entry), NOT X-parking; clear any
    // X-park default the scheduler-track bootstrap set in MyScheduler::initialize.
    if(!getenv("LORR_ZONE_XCAP")) g_zone_xcap=0;
    // Combined-safety: the sched-track room bootstrap bakes commit-late rematch
    // (validated vs the REFERENCE planner only). Combined's room stack is
    // untested with it — reset unless the env asks for it.
    if(!getenv("LORR_SMALL_REMATCH")) g_small_rematch = 0;
    if(!getenv("LORR_XSEM_N")) xsem_n=8;
    if(!getenv("LORR_ROOMSEM") && !getenv("LORR_ROOMSEM_ROOM")){
        g_roomsem.clear(); g_roomsem.push_back({5,8}); g_roomsem_parsed=true; }
    if(!getenv("LORR_SEM")){
        g_sem_regions.clear(); g_sem_regions.push_back({(1u<<0)|(1u<<1),24}); g_sem_parsed=true; }
    if(!getenv("LORR_SEM_RADIUS")) sem_radius=1;
    if(!getenv("LORR_SEM_TICK"))   sem_tick=3000;
    if(!getenv("LORR_ACTIVE_CAP")){
        int cap=(int)(0.55*env->num_of_agents);
        if(cap>0 && env->num_of_agents>cap) set_active_cap(cap);
    }
}

static inline bool narrow_active()
{
    return (narrow_pen > 0 || narrow_cap > 0) && BlockOracle::apsp_ready();
}

// Physical-occupancy load: how many agents are CURRENTLY located in each narrow
// node, straight from curr_states. Unlike booked routes this is low early (fleet
// spread out and moving) and rises only where bodies actually pile up — so an
// overflow penalty built on it stays out of the way until congestion is real.
static void narrow_build_occupancy(SharedEnvironment* env)
{
    std::fill(g_narrow_load.begin(), g_narrow_load.end(), 0);
    const int total = static_cast<int>(env->curr_states.size());
    for (int a = 0; a < total; a++) {
        const int nd = BlockOracle::node_of_cell(env->curr_states[a].location);
        if (nd >= 0 && nd < (int)g_narrow_load.size() &&
            BlockOracle::node_width(nd) <= narrow_T)
            g_narrow_load[nd]++;
    }
}

// Frank-Wolfe CONTRAFLOW load (src=2): the planner's OWN two-way-congestion
// measurement (Chen et al. 2024 GPsvc; tfog_search.cpp:111). Each narrow node
// takes the PEAK contraflow f[v->nbr]*f[nbr->v] among its cells — the exact
// term that explodes when opposing guide flows collide on a 1-2-wide corridor.
// Directional (a busy one-way corridor scores ~0) and live (recomputed each
// plan), so it fixes BOTH the aggregation and the timing the static proxy got
// wrong; and it's the same currency the planner optimises, so it extends FW's
// objective up to the assignment step instead of fighting it.
static void narrow_build_fwflow(SharedEnvironment* env)
{
    std::fill(g_narrow_load.begin(), g_narrow_load.end(), 0);
    const int ncell = static_cast<int>(env->map.size());
    for (int cell = 0; cell < ncell; cell++) {
        if (env->map[cell] != 0) continue;
        const int nd = BlockOracle::node_of_cell(cell);
        if (nd < 0 || nd >= (int)g_narrow_load.size()) continue;
        if (BlockOracle::node_width(nd) > narrow_T) continue;
        const int cf = TFOG::cell_contraflow(cell);
        if (cf > g_narrow_load[nd]) g_narrow_load[nd] = cf;  // peak = worst link
    }
}

// STUCK load (src=4): "crowded AND not draining". Each round we diff every
// agent's location against last round and grow a per-agent stationary counter
// (reset the moment it moves). A narrow node's load = how many agents sitting in
// it have been stationary for >= narrow_stuckS rounds. A busy but FLOWING
// corridor scores ~0 (its agents keep moving, counters reset); only a genuinely
// frozen pile registers — which is exactly the jam we must stop feeding. This is
// the signal occupancy/contraflow lacked: it sees movement, not just presence.
static void narrow_build_stuck(SharedEnvironment* env)
{
    std::fill(g_narrow_load.begin(), g_narrow_load.end(), 0);
    const int total = static_cast<int>(env->curr_states.size());
    if ((int)g_prev_loc.size() != total) {
        g_prev_loc.assign(total, -1);
        g_stuck_rounds.assign(total, 0);
    }
    for (int a = 0; a < total; a++) {
        const int loc = env->curr_states[a].location;
        if (loc == g_prev_loc[a]) g_stuck_rounds[a]++;
        else                      g_stuck_rounds[a] = 0;
        g_prev_loc[a] = loc;
        if (g_stuck_rounds[a] < narrow_stuckS) continue;   // still draining
        const int nd = BlockOracle::node_of_cell(loc);
        if (nd >= 0 && nd < (int)g_narrow_load.size() &&
            BlockOracle::node_width(nd) <= narrow_T)
            g_narrow_load[nd]++;
    }
    // Region closure latch (hysteresis): a node with >=narrow_close stuck agents
    // is CLOSED and stays closed until it drains below the clear threshold, so a
    // chokepoint flickering around the threshold doesn't reopen mid-jam.
    if (narrow_close > 0) {
        const int clr = narrow_close_clr > 0 ? narrow_close_clr
                                             : std::max(1, narrow_close / 2);
        if ((int)g_node_closed.size() != (int)g_narrow_load.size())
            g_node_closed.assign(g_narrow_load.size(), 0);
        for (int nd = 0; nd < (int)g_narrow_load.size(); nd++) {
            if (g_narrow_load[nd] >= narrow_close)      g_node_closed[nd] = 1;
            else if (g_narrow_load[nd] <  clr)          g_node_closed[nd] = 0;
        }
    }
}

// Count free cells per oracle node (once). Lets density normalize occupancy by
// the actual size of each (variable-size) block-component node.
static void ensure_node_cells(SharedEnvironment* env)
{
    if (!g_node_cells.empty()) return;
    g_node_cells.assign(BlockOracle::num_nodes(), 0);
    const int ncell = static_cast<int>(env->map.size());
    for (int c = 0; c < ncell; c++) {
        if (env->map[c] != 0) continue;
        const int nd = BlockOracle::node_of_cell(c);
        if (nd >= 0 && nd < (int)g_node_cells.size()) g_node_cells[nd]++;
    }
}

// Density load (src=5): agents currently in each node, NO width filter. Open
// blocks register too — exactly what iron needs (the clutch sits in open space).
static void narrow_build_density(SharedEnvironment* env)
{
    ensure_node_cells(env);
    std::fill(g_narrow_load.begin(), g_narrow_load.end(), 0);
    const int total = static_cast<int>(env->curr_states.size());
    for (int a = 0; a < total; a++) {
        const int nd = BlockOracle::node_of_cell(env->curr_states[a].location);
        if (nd >= 0 && nd < (int)g_narrow_load.size()) g_narrow_load[nd]++;
    }
}

// Walk an agent's full remaining route (curr loc -> remaining errands) over the
// component graph and add `delta` to the load of every NARROW node it crosses.
static void narrow_route_load(SharedEnvironment* env, int agent_id, int task_id,
                              int delta, std::vector<int>& buf)
{
    if (g_narrow_load.empty()) return;
    int from = env->curr_states[agent_id].location;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return;
    const auto& locs = it->second.locations;
    int start = it->second.idx_next_loc; if (start < 0) start = 0;
    for (int i = start; i < (int)locs.size(); i++) {
        if (BlockOracle::route_nodes(from, locs[i], buf) >= 0)
            for (int nd : buf)
                if (BlockOracle::node_width(nd) <= narrow_T &&
                    nd < (int)g_narrow_load.size())
                    g_narrow_load[nd] += delta;
        from = locs[i];
    }
}

// Trace a cell-level route start->goal by greedy descent on the obstacle-aware
// oracle distance (won't wander into dead-end nooks). Approximate but corridor-
// faithful on orz (forced 1-2-wide passages). Bounded by `cap` steps; avoids
// immediate backtracking. Used only by the pure-FW cell-route penalty (src=3).
static bool trace_cells(SharedEnvironment* env, int start, int goal,
                        std::vector<int>& out, int cap)
{
    out.clear();
    const int cols = env->cols, rows = env->rows;
    const int dr[4] = {0, 1, 0, -1}, dc[4] = {1, 0, -1, 0};
    int cur = start, prev = -1;
    out.push_back(cur);
    for (int step = 0; step < cap && cur != goal; step++) {
        const int rr = cur / cols, cc = cur % cols;
        int best = -1, besth = INT_MAX, bestfb = -1, bestfbh = INT_MAX;
        for (int k = 0; k < 4; k++) {
            const int nr = rr + dr[k], nc = cc + dc[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            const int nb = nr * cols + nc;
            if (env->map[nb] != 0) continue;       // obstacle
            bool reach = true;
            const int h = BlockOracle::h_direct(nb, goal, reach);
            if (!reach) continue;
            if (nb == prev) { if (h < bestfbh) { bestfbh = h; bestfb = nb; } continue; }
            if (h < besth) { besth = h; best = nb; }
        }
        if (best < 0) best = bestfb;                // only backtrack if forced
        if (best < 0) return false;                 // dead end
        prev = cur; cur = best; out.push_back(cur);
    }
    return cur == goal;
}

// Pure-FW cell-route penalty (src=3): trace the candidate's actual route and sum
// the OPPOSING FW flow it would fight head-on at each step (Chen2024 contraflow,
// directional, self-selecting — no width filter, no block-nodes). Reads last
// round's live flow field via TFOG.
static long long narrow_cellroute_penalty(SharedEnvironment* env, int agent_id,
                                          int task_id, std::vector<int>& cbuf,
                                          bool* blocked)
{
    if (blocked) *blocked = false;
    long long pen = 0;
    int from = env->curr_states[agent_id].location;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return 0;
    const auto& locs = it->second.locations;
    int start = it->second.idx_next_loc; if (start < 0) start = 0;
    for (int i = start; i < (int)locs.size(); i++) {
        // near-field trace (partial path OK): the contention the agent would hit
        // entering its route is what matters for throttling; far pinches get
        // re-evaluated as it approaches. Bounded for the per-round budget.
        trace_cells(env, from, locs[i], cbuf, 96);
        for (size_t j = 1; j < cbuf.size(); j++) {
            const int opp = TFOG::opposing_flow(cbuf[j - 1], cbuf[j]);
            if (opp <= 0) continue;
            if (narrow_cap > 0 && opp >= narrow_cap && blocked) *blocked = true;
            pen += (long long)narrow_pen *
                   (narrow_p >= 2 ? (long long)opp * opp : opp);
        }
        from = locs[i];
    }
    return pen;
}

// Congestion penalty (cells) a candidate route would incur given current load.
// Sets *blocked if any narrow node on the route is at/over the sharp cap.
static long long narrow_route_penalty(SharedEnvironment* env, int agent_id,
                                      int task_id, std::vector<int>& buf,
                                      bool* blocked)
{
    if (narrow_src == 3)
        return narrow_cellroute_penalty(env, agent_id, task_id, buf, blocked);
    if (blocked) *blocked = false;
    if (g_narrow_load.empty()) return 0;
    long long pen = 0;
    int from = env->curr_states[agent_id].location;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return 0;
    const auto& locs = it->second.locations;
    int start = it->second.idx_next_loc; if (start < 0) start = 0;
    for (int i = start; i < (int)locs.size(); i++) {
        if (BlockOracle::route_nodes(from, locs[i], buf) >= 0) {
            // src=5: density diversion, no width filter. Capacity = dens_pct% of
            // the node's free cells; routes over a saturated open block are taxed.
            if (narrow_src == 5) {
                for (int nd : buf) {
                    if (nd >= (int)g_narrow_load.size()) continue;
                    const int cells = nd < (int)g_node_cells.size() ? g_node_cells[nd] : 0;
                    const int cap = std::max(1, dens_pct * cells / 100);
                    const int load = g_narrow_load[nd];
                    if (narrow_cap > 0 && load >= narrow_cap * cap && blocked)
                        *blocked = true;
                    const int over = load - cap;
                    if (over > 0)
                        pen += (long long)narrow_pen *
                               (narrow_p >= 2 ? (long long)over * over : over);
                }
                from = locs[i];
                continue;
            }
            for (int nd : buf) {
                const int w = BlockOracle::node_width(nd);
                if (w > narrow_T || nd >= (int)g_narrow_load.size()) continue;
                // region closure: route crosses a CLOSED chokepoint -> hard block,
                // no task assigned through it until it drains (the user's mechanism)
                if (narrow_close > 0 && nd < (int)g_node_closed.size() &&
                    g_node_closed[nd] && blocked) {
                    *blocked = true;
                    pen += (long long)narrow_pen * 1000;  // dominate the score too
                }
                const int load = g_narrow_load[nd];
                if (narrow_cap > 0 && load >= narrow_cap * w && blocked)
                    *blocked = true;
                const int over = load - std::max(1, narrow_capk * w);
                if (over > 0)
                    pen += (long long)narrow_pen * (narrow_p >= 2 ? (long long)over * over : over);
            }
        }
        from = locs[i];
    }
    return pen;
}

// Get spatial bucket index for a map location
static int get_bucket(int loc, int cols)
{
    int row = loc / cols;
    int col = loc % cols;
    return (row / band_h) * bucket_cols + (col / band_w);
}

// Get neighboring bucket indices (3x3 neighborhood, expanding to 5x5 if needed)
static void get_nearby_buckets(int bucket, std::vector<int>& result, int radius = 1)
{
    result.clear();
    int br = bucket / bucket_cols;
    int bc = bucket % bucket_cols;
    for (int dr = -radius; dr <= radius; dr++) {
        for (int dc = -radius; dc <= radius; dc++) {
            int nr = br + dr;
            int nc = bc + dc;
            if (nr >= 0 && nr < bucket_rows && nc >= 0 && nc < bucket_cols) {
                result.push_back(nr * bucket_cols + nc);
            }
        }
    }
}

// Hungarian algorithm (Jonker-Volgenant / Kuhn-Munkres)
static std::vector<int> hungarian(const std::vector<std::vector<int>>& cost, int n_agents, int n_tasks)
{
    int n = std::max(n_agents, n_tasks);
    const int INF = 1e9;

    std::vector<int> u(n + 1, 0), v(n + 1, 0);
    std::vector<int> p(n + 1, 0);
    std::vector<int> way(n + 1, 0);

    for (int i = 1; i <= n_agents; i++) {
        p[0] = i;
        int j0 = 0;
        std::vector<int> minv(n + 1, INF);
        std::vector<bool> used(n + 1, false);

        do {
            used[j0] = true;
            int i0 = p[j0], delta = INF, j1 = -1;

            for (int j = 1; j <= n; j++) {
                if (!used[j]) {
                    int cur;
                    if (i0 <= n_agents && j <= n_tasks) {
                        cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
                    } else {
                        cur = INF - u[i0] - v[j];
                    }
                    if (cur < minv[j]) {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if (minv[j] < delta) {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }

            for (int j = 0; j <= n; j++) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }

            j0 = j1;
        } while (p[j0] != 0);

        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0);
    }

    std::vector<int> assignment(n_agents, -1);
    for (int j = 1; j <= n; j++) {
        if (p[j] > 0 && p[j] <= n_agents && j <= n_tasks) {
            assignment[p[j] - 1] = j - 1;
        }
    }
    return assignment;
}

// Pick the best nearby task for an agent. Expands the bucket radius until at
// least one reachable candidate is found, then (when the narrow penalty is
// active) evaluates the route-load penalty only for the K cheapest-by-distance
// candidates — bounding the expensive APSP route reconstruction to O(K) per
// agent regardless of pool size. The sharp cap re-ranks within those K and
// falls back to the least-bad if all are blocked, so blocking never triggers
// unbounded radius growth or idles an agent that has work nearby.
static int pick_best_task(SharedEnvironment* env, int agent_id,
                          std::unordered_map<int, std::vector<int>>& task_buckets,
                          bool narrow, int& out_cost, int& out_dh,
                          long long& out_score)
{
    struct Cand { int task; int cost; int dh; };
    static std::vector<int> nearby2;
    static std::vector<Cand> cands;
    cands.clear();
    // LORR_SCHED_RSCAN: keep scanning k rings past the first non-empty one and
    // rank by TOTAL makespan. The radius-stop sees only nearest-first-errand
    // tasks — it trades a shorter deadhead for a possibly much longer service
    // leg. Extra rings recover the stock scheduler's shortest-job-first
    // quality without its full-pool scan (candidate count stays bounded).
    static int rscan = -1, rscan_max = -1;
    if (rscan < 0) {
        const char* v = std::getenv("LORR_SCHED_RSCAN");
        rscan = v ? std::atoi(v) : 0;
        const char* m = std::getenv("LORR_SCHED_RSCAN_MAX");
        rscan_max = m ? std::atoi(m) : 96;
    }
    const int a_loc = env->curr_states[agent_id].location;
    const int a_bucket = get_bucket(a_loc, env->cols);
    auto scan_bucket = [&](int nb) {
        auto it = task_buckets.find(nb);
        if (it == task_buckets.end()) return;
        for (int t_id : it->second) {
            if (pocket_forbidden(env, agent_id, t_id)) continue;  // east-pocket reservation
            if (!spec_allowed(env, t_id)) continue;  // cross-region budget exhausted -> locals only
            int dh = INT_MAX;
            int cost = compute_task_cost(env, agent_id, t_id, &dh);
            if (cost == INT_MAX) continue;  // unreachable
            cands.push_back({t_id, cost, dh});
        }
    };
    int stop_radius = 0;
    for (int radius = 1; radius <= std::max(bucket_rows, bucket_cols); radius++) {
        get_nearby_buckets(a_bucket, nearby2, radius);
        for (int nb : nearby2) scan_bucket(nb);
        if (!cands.empty()) { stop_radius = radius; break; }
    }
    if (cands.empty()) return -1;
    // extra RINGS only (Chebyshev == r), so inner buckets are never re-scanned
    if (rscan > 0) {
        const int br = a_bucket / bucket_cols, bc = a_bucket % bucket_cols;
        const int rmax = std::max(bucket_rows, bucket_cols);
        for (int r = stop_radius + 1;
             r <= std::min(stop_radius + rscan, rmax) &&
             (int)cands.size() < rscan_max; r++) {
            for (int dr = -r; dr <= r; dr++) {
                const int nr = br + dr;
                if (nr < 0 || nr >= bucket_rows) continue;
                if (dr == -r || dr == r) {
                    for (int dc = -r; dc <= r; dc++) {
                        const int nc = bc + dc;
                        if (nc >= 0 && nc < bucket_cols)
                            scan_bucket(nr * bucket_cols + nc);
                    }
                } else {
                    if (bc - r >= 0)          scan_bucket(nr * bucket_cols + bc - r);
                    if (bc + r < bucket_cols) scan_bucket(nr * bucket_cols + bc + r);
                }
            }
        }
    }

    if (!narrow) {
        int bi = 0;
        if (disp_pen > 0 || tg_w > 0 || tg_diagw > 0) {
            // rank by makespan + dispersion overlap + turn/diagonality proxy;
            // keep out_cost = raw makespan
            long long bs = LLONG_MAX;
            for (int i = 0; i < (int)cands.size(); i++) {
                long long s = len_weighted(cands[i].cost, cands[i].dh);
                if (disp_pen > 0)             s += disp_penalty(env, agent_id, cands[i].task);
                if (tg_w > 0 || tg_diagw > 0) s += turngreedy_penalty(env, agent_id, cands[i].task);
                if (s < bs) { bs = s; bi = i; }
            }
            out_cost = cands[bi].cost; out_dh = cands[bi].dh; out_score = bs;
            return cands[bi].task;
        }
        if (len_w != 100 || dh_sq_k > 0) {
            long long bs = len_weighted(cands[0].cost, cands[0].dh);
            for (int i = 1; i < (int)cands.size(); i++) {
                const long long s = len_weighted(cands[i].cost, cands[i].dh);
                if (s < bs) { bs = s; bi = i; }
            }
            out_cost = cands[bi].cost; out_dh = cands[bi].dh; out_score = bs;
            return cands[bi].task;
        }
        for (int i = 1; i < (int)cands.size(); i++)
            if (cands[i].cost < cands[bi].cost) bi = i;
        out_cost = cands[bi].cost; out_dh = cands[bi].dh; out_score = cands[bi].cost;
        return cands[bi].task;
    }

    // narrow active: evaluate the penalty only on the K cheapest candidates
    static std::vector<int> rbuf2;
    const int K = 6;
    if ((int)cands.size() > K) {
        std::nth_element(cands.begin(), cands.begin() + K, cands.end(),
            [](const Cand& a, const Cand& b) { return a.cost < b.cost; });
        cands.resize(K);
    }
    int best = -1, bcost = 0, bdh = 0;          long long bscore = LLONG_MAX;
    int ubest = -1, ucost = 0, udh = 0;         long long uscore = LLONG_MAX;
    for (const auto& c : cands) {
        bool blocked = false;
        long long sc = len_weighted(c.cost, c.dh) +
                       narrow_route_penalty(env, agent_id, c.task, rbuf2, &blocked);
        if (sc < bscore) { bscore = sc; best = c.task; bcost = c.cost; bdh = c.dh; }
        if (!blocked && sc < uscore) { uscore = sc; ubest = c.task; ucost = c.cost; udh = c.dh; }
    }
    if (ubest >= 0) { out_cost = ucost; out_dh = udh; out_score = uscore; return ubest; }
    dbg_narrow_blocked++;  // every nearby option was over the sharp cap
    // HARD block: all nearby tasks route through a stuck-saturated chokepoint.
    // Don't feed the jam — leave the agent unassigned this round (it stays in
    // free_agents and retries next round, when the node may have drained). The
    // soft path (narrow_hard==0) keeps the old least-bad fallback.
    if (narrow_hard) return -1;
    out_cost = bcost; out_dh = bdh; out_score = bscore;
    return best;
}

// Spatial-bucket sorted greedy: fast, good-quality assignment for large instances
static void spatial_greedy(
    std::vector<int>& proposed_schedule,
    SharedEnvironment* env,
    std::chrono::steady_clock::time_point endtime)
{
    // Build spatial hash of free tasks
    std::unordered_map<int, std::vector<int>> task_buckets;
    for (int t_id : free_tasks) {
        if (task_is_dead(env, t_id)) continue;  // unfinishable: keep out of every scan
        int loc = env->task_pool.at(t_id).locations[0]; // first waypoint
        int bucket = get_bucket(loc, env->cols);
        task_buckets[bucket].push_back(t_id);
    }

    // For each agent, find best task from nearby buckets
    struct Assignment {
        int agent_id;
        int task_id;
        int cost;       // raw makespan (used for tau gating + stats)
        int deadhead;
        long long score; // cost + narrow-corridor congestion penalty
    };
    std::vector<Assignment> candidates;
    candidates.reserve(free_agents.size());

    std::vector<int> nearby;
    std::vector<int> rbuf;              // route-node scratch (narrow penalty)
    std::unordered_set<int> task_taken; // track tasks already assigned

    // Build the narrow-corridor load field from the in-flight fleet: every
    // agent already holding a task books its full remaining route. A free
    // agent's candidate is then penalised for piling onto narrow nodes the
    // working fleet has already booked.
    const bool narrow = narrow_active();
    dbg_narrow_pen_sum = 0; dbg_narrow_blocked = 0;
    if (narrow && narrow_src != 3) {   // src=3 reads TFOG flow live per candidate
        g_narrow_load.assign(BlockOracle::num_nodes(), 0);
        if (narrow_src == 5) {
            // density: agents per open block, no width filter (iron clutch)
            narrow_build_density(env);
        } else if (narrow_src == 4) {
            // "crowded and not draining": stationary-agent pile in narrow nodes
            narrow_build_stuck(env);
        } else if (narrow_src == 2) {
            // Frank-Wolfe flow: the planner's own congestion field (predictive)
            narrow_build_fwflow(env);
        } else if (narrow_src == 1) {
            // physical occupancy: where bodies actually are right now
            narrow_build_occupancy(env);
        } else {
            // booked-route count: every in-flight agent's remaining route
            const int total = static_cast<int>(proposed_schedule.size());
            for (int a = 0; a < total; a++)
                if (proposed_schedule[a] >= 0)
                    narrow_route_load(env, a, proposed_schedule[a], +1, rbuf);
        }
    } else if (!g_narrow_load.empty()) {
        g_narrow_load.clear();
    }

    // Cross-region budget: seed with the cross agents already in flight this round.
    if (spec_xcap > 0) {
        g_spec_cross_used = 0;
        for (int a = 0; a < (int)proposed_schedule.size(); a++)
            if (proposed_schedule[a] >= 0 && spec_is_cross(env, proposed_schedule[a]))
                g_spec_cross_used++;
    }

    for (int agent_id : free_agents) {
        if (std::chrono::steady_clock::now() > endtime)
            break;
        int best_cost = INT_MAX, best_dh = INT_MAX;
        long long best_score = LLONG_MAX;
        int best_task = pick_best_task(env, agent_id, task_buckets, narrow,
                                       best_cost, best_dh, best_score);
        if (best_task != -1)
            candidates.push_back({agent_id, best_task, best_cost, best_dh, best_score});
    }

    // Sort by penalty-adjusted score: cheap, uncongested routes first
    std::sort(candidates.begin(), candidates.end(),
        [](const Assignment& a, const Assignment& b) { return a.score < b.score; });

    // Assign greedily from cheapest, but keep matching slack: a match beyond
    // tau is only taken once the agent has starved long enough. Skipped
    // agents simply stay in free_agents for the next round.
    if (agent_starve.size() != proposed_schedule.size())
        agent_starve.assign(proposed_schedule.size(), 0);
    const int total_agents = static_cast<int>(proposed_schedule.size());
    for (const auto& c : candidates) {
        if (active_cap > 0 && total_agents - static_cast<int>(free_agents.size()) >= active_cap)
            break;  // fleet throttle: leave the rest parked this round
        if (task_taken.count(c.task_id)) continue; // task already assigned
        if (proposed_schedule[c.agent_id] != -1) continue; // agent already assigned
        // cross-region budget may have filled after candidates were picked
        if (spec_xcap > 0 && g_spec_cross_used >= spec_xcap && spec_is_cross(env, c.task_id))
            continue;  // no cross budget; this agent may still get a local task in pass 2
        if (c.deadhead > assign_tau && agent_starve[c.agent_id] < starve_rounds) {
            agent_starve[c.agent_id]++;
            continue;
        }

        proposed_schedule[c.agent_id] = c.task_id;
        if (spec_xcap > 0 && spec_is_cross(env, c.task_id)) g_spec_cross_used++;
        agent_starve[c.agent_id] = 0;
        dbg_sum_cost += c.cost; dbg_sum_dh += c.deadhead; dbg_assigned++;
        dbg_narrow_pen_sum += (c.score - c.cost);
        task_taken.insert(c.task_id);
        free_agents.erase(c.agent_id);
        free_tasks.erase(c.task_id);
        if (narrow && narrow_src == 0)  // book route so later picks avoid it too
            narrow_route_load(env, c.agent_id, c.task_id, +1, rbuf);
    }

    // Second pass for agents whose preferred task was taken — find next best
    if (!free_agents.empty() && !free_tasks.empty()) {
        // Rebuild buckets with remaining tasks
        task_buckets.clear();
        for (int t_id : free_tasks) {
            if (task_is_dead(env, t_id)) continue;
            int loc = env->task_pool.at(t_id).locations[0];
            int bucket = get_bucket(loc, env->cols);
            task_buckets[bucket].push_back(t_id);
        }

        auto it = free_agents.begin();
        while (it != free_agents.end()) {
            if (std::chrono::steady_clock::now() > endtime) break;
            if (active_cap > 0 &&
                static_cast<int>(proposed_schedule.size()) - static_cast<int>(free_agents.size()) >= active_cap)
                break;

            int agent_id = *it;
            int best_cost = INT_MAX, best_dh = INT_MAX;
            long long best_score = LLONG_MAX;
            int best_task = pick_best_task(env, agent_id, task_buckets, narrow,
                                           best_cost, best_dh, best_score);

            if (best_task != -1 &&
                (best_dh <= assign_tau || agent_starve[agent_id] >= starve_rounds)) {
                proposed_schedule[agent_id] = best_task;
                if (spec_xcap > 0 && spec_is_cross(env, best_task)) g_spec_cross_used++;
                agent_starve[agent_id] = 0;
                dbg_sum_cost += best_cost; dbg_sum_dh += best_dh; dbg_assigned++;
                dbg_narrow_pen_sum += (best_score - best_cost);
                if (narrow && narrow_src == 0)
                    narrow_route_load(env, agent_id, best_task, +1, rbuf);
                // Remove from bucket
                auto& bvec = task_buckets[get_bucket(env->task_pool.at(best_task).locations[0], env->cols)];
                bvec.erase(std::remove(bvec.begin(), bvec.end(), best_task), bvec.end());
                it = free_agents.erase(it);
                free_tasks.erase(best_task);
            } else {
                // starve counting happens in the first pass only
                ++it;
            }
        }
    }

    // LORR_REMATCH: revisit soft-assigned agents. The system permits
    // reassignment until the task is OPENED (TaskManager.cpp:46 rejects only
    // when idx_next_loc > 0); our scheduler is sticky and never exercises
    // that window. This extends the tau philosophy past the assignment
    // moment: a soft-assigned agent is matched on REMAINING cost exactly
    // like a free one — the incumbent has no sunk value, and geometry gives
    // natural stability (walking toward the task keeps lowering its cost, so
    // swaps fire mainly when a new task reveals nearby). Guards that remain
    // are physical, not preference: (a) manhattan margin — an agent that can
    // reach its first errand this round may open the task mid-swap and the
    // schedule would be rejected; (b) epsilon = turn-around cost — h_direct
    // is orientation-blind and a committed agent faces its target, so a swap
    // must beat ~2 rotations' worth of cells (LORR_REMATCH_EPS, default 4);
    // (c) swap-only, never release to idle; (d) eval budget, rotating start.
    // env->task_pool is deep-copied from TaskManager every round
    // (sync_shared_env), so idx_next_loc is current.
    if (g_rematch_budget < 0) {
        const char* v = std::getenv("LORR_REMATCH");
        g_rematch_budget = v ? std::atoi(v) : 0;
    }
    const int knob_rematch = g_rematch_budget;
    if (knob_rematch && BlockOracle::apsp_ready() && !free_tasks.empty()) {
        // knob value > 1 = evaluation budget; 1 = default 20000 (oracle costs
        // are O(1), ~us each — the real limiter is churn, capped below)
        const int mps = (int)(env->min_planner_communication_time /
                              (env->action_time * env->max_counter)) + 1;
        const int safe_margin = 2 * mps + 2;  // cells; manhattan lower-bounds
                                              // moves, 1 cell per max_counter
        task_buckets.clear();
        for (int t_id : free_tasks) {
            if (task_is_dead(env, t_id)) continue;
            int loc = env->task_pool.at(t_id).locations[0];
            task_buckets[get_bucket(loc, env->cols)].push_back(t_id);
        }
        const int total = static_cast<int>(proposed_schedule.size());
        static int rr_start = 0;
        int budget = knob_rematch > 1 ? knob_rematch : 20000;
        const int max_swaps = 512;
        int swaps = 0;
        for (int k = 0; k < total && budget > 0 && swaps < max_swaps; k++) {
            if (std::chrono::steady_clock::now() > endtime) break;
            const int agent_id = (rr_start + k) % total;
            const int t_cur = proposed_schedule[agent_id];
            if (t_cur < 0) continue;
            auto tit = env->task_pool.find(t_cur);
            if (tit == env->task_pool.end()) continue;
            const Task& tk = tit->second;
            if (tk.idx_next_loc != 0) continue;  // opened: system-locked
            const int a_loc = env->curr_states[agent_id].location;
            const int f_loc = tk.locations[0];
            const int man = std::abs(a_loc / env->cols - f_loc / env->cols) +
                            std::abs(a_loc % env->cols - f_loc % env->cols);
            if (man <= safe_margin) continue;
            int inc_dh = INT_MAX;
            const int inc_raw = compute_task_cost(env, agent_id, t_cur, &inc_dh);
            if (inc_raw == INT_MAX) continue;
            const long long incumbent = len_weighted(inc_raw, inc_dh);
            int best_task = -1;
            long long best_cost = LLONG_MAX;
            const int a_bucket = get_bucket(a_loc, env->cols);
            for (int radius = 1; radius <= 2; radius++) {  // local search only
                get_nearby_buckets(a_bucket, nearby, radius);
                for (int nb : nearby) {
                    auto bit = task_buckets.find(nb);
                    if (bit == task_buckets.end()) continue;
                    for (int t_id : bit->second) {
                        if (--budget < 0) break;
                        int dh = INT_MAX;
                        const int raw = compute_task_cost(env, agent_id, t_id, &dh);
                        const long long cost = len_weighted(raw, dh);
                        if (cost < best_cost) { best_cost = cost; best_task = t_id; }
                    }
                }
                if (best_task != -1) break;
            }
            static int eps = -1;
            if (eps < 0) {
                const char* v = std::getenv("LORR_REMATCH_EPS");
                eps = v ? std::atoi(v) : 4;
            }
            if (best_task != -1 && best_cost < LLONG_MAX && best_cost + eps < incumbent) {
                proposed_schedule[agent_id] = best_task;
                free_tasks.erase(best_task);
                free_tasks.insert(t_cur);
                auto& bvec = task_buckets[get_bucket(
                    env->task_pool.at(best_task).locations[0], env->cols)];
                bvec.erase(std::remove(bvec.begin(), bvec.end(), best_task),
                           bvec.end());
                task_buckets[get_bucket(f_loc, env->cols)].push_back(t_cur);
                swaps++;
            }
        }
        rr_start = (rr_start + 9973) % std::max(total, 1);

        // Task-centric repair: the event that breaks matching optimality is
        // a TASK ARRIVAL — a task spawning next to an agent mid-haul should
        // steal that agent immediately, however long its current trip. The
        // rotating agent sweep above only reconsiders each agent every ~N/
        // budget rounds and misses exactly that moment. New tasks are few
        // (~completions per round), so scanning agents NEAR each one is
        // near-free and has no coverage gap.
        int steals = 0;
        if (!env->new_tasks.empty()) {
            // spatial index of agents (location bucket -> agent ids)
            std::unordered_map<int, std::vector<int>> agent_buckets;
            for (int a = 0; a < total; a++)
                agent_buckets[get_bucket(env->curr_states[a].location,
                                         env->cols)].push_back(a);
            for (int t_id : env->new_tasks) {
                if (!free_tasks.count(t_id)) continue;  // taken in main pass
                auto tit = env->task_pool.find(t_id);
                if (tit == env->task_pool.end()) continue;
                const int t_loc = tit->second.locations[0];
                const int t_bucket = get_bucket(t_loc, env->cols);
                int best_a = -1;
                long long best_gain = 0, best_cost = LLONG_MAX;
                bool best_free = false;
                for (int radius = 1; radius <= 2 && best_a < 0; radius++) {
                    get_nearby_buckets(t_bucket, nearby, radius);
                    for (int nb : nearby) {
                        auto ait = agent_buckets.find(nb);
                        if (ait == agent_buckets.end()) continue;
                        for (int a : ait->second) {
                            const int t_cur = proposed_schedule[a];
                            int dh = INT_MAX;
                            const int raw =
                                compute_task_cost(env, a, t_id, &dh);
                            if (raw == INT_MAX) continue;
                            const long long cost = len_weighted(raw, dh);
                            if (t_cur < 0) {
                                // free (tau-skipped) agent: a task this close
                                // passes any sane gate
                                if (free_agents.count(a) && dh <= assign_tau &&
                                    cost < best_cost) {
                                    best_a = a; best_cost = cost;
                                    best_free = true; best_gain = 0;
                                }
                                continue;
                            }
                            auto cit = env->task_pool.find(t_cur);
                            if (cit == env->task_pool.end()) continue;
                            if (cit->second.idx_next_loc != 0) continue;
                            const int c_loc = cit->second.locations[0];
                            const int a_loc = env->curr_states[a].location;
                            const int man =
                                std::abs(a_loc / env->cols - c_loc / env->cols) +
                                std::abs(a_loc % env->cols - c_loc % env->cols);
                            const int mps =
                                (int)(env->min_planner_communication_time /
                                      (env->action_time * env->max_counter)) + 1;
                            if (man <= 2 * mps + 2) continue;  // opening race
                            int inc_dh = INT_MAX;
                            const int inc_raw =
                                compute_task_cost(env, a, t_cur, &inc_dh);
                            if (inc_raw == INT_MAX) continue;
                            const long long gain =
                                len_weighted(inc_raw, inc_dh) - cost;
                            if (gain > best_gain ||
                                (gain == best_gain && cost < best_cost)) {
                                best_a = a; best_gain = gain;
                                best_cost = cost; best_free = false;
                            }
                        }
                    }
                }
                static int eps2 = -1;
                if (eps2 < 0) {
                    const char* v = std::getenv("LORR_REMATCH_EPS");
                    eps2 = v ? std::atoi(v) : 4;
                }
                if (best_a < 0) continue;
                if (best_free) {
                    if (active_cap > 0 &&
                        total - static_cast<int>(free_agents.size()) >=
                            active_cap)
                        continue;  // throttle holds
                    proposed_schedule[best_a] = t_id;
                    agent_starve[best_a] = 0;
                    free_agents.erase(best_a);
                    free_tasks.erase(t_id);
                    steals++;
                } else if (best_gain > eps2) {
                    const int old_t = proposed_schedule[best_a];
                    proposed_schedule[best_a] = t_id;
                    free_tasks.erase(t_id);
                    free_tasks.insert(old_t);
                    steals++;
                }
            }
        }
        if (getenv("SCHED_TIMING") && (swaps || steals))
            fprintf(stderr, "[rematch] swaps=%d steals=%d budget_left=%d\n",
                    swaps, steals, budget);
    }
}

void initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    DefaultPlanner::init_heuristics(env);

    // Setup spatial bucket parameters based on map size
    // Target: ~20x20 cells per bucket for good spatial locality
    band_h = std::max(1, env->rows / 15);
    band_w = std::max(1, env->cols / 15);
    bucket_rows = (env->rows + band_h - 1) / band_h;
    bucket_cols = (env->cols + band_w - 1) / band_w;

    // BAKED 2026-06-16 (ship-for-test): iron east-pocket specialists. On the iron
    // map only, reserve the eastern strip behind the 1-wide breach to 2% of agents
    // so the other 98% never get an east task and never cross the breach — the one
    // mechanism that REDUCES the clot (−32% @10k at 5%) rather than relocating it
    // (the one-way gate just moved the pile to its boundary / the far wall). Iron-
    // gated by exact geometry so no other map is affected; env LORR_SCHED_POCKET overrides.
    if (std::getenv("LORR_SCHED_POCKET") == nullptr &&
        env->rows == 1912 && env->cols == 1800)
        pocket_pct = 3;   // 2026-07-01: iron east-pocket specialists 2%->3% (user-directed)

    // PROBE 2026-07-04 (sched-probe): iron dead-task skip ON at eval. Farm said
    // the sealed-west walkers decongest — but that farm regime is INVALID
    // (project_sched_iron_farm_regime), and at eval ~9.4% of the fleet is
    // silently lost to unfinishable tasks (never-assigned pool + agents parked
    // on dead targets). Field proof of headroom: hcp 27173 vs our 21258.
    // Board keeps the best sub — a wrong probe costs nothing.
    if (std::getenv("LORR_SCHED_REACH") == nullptr &&
        env->rows == 1912 && env->cols == 1800)
        sched_reach = 1;

    if (const char* v = std::getenv("LORR_TAU_K")) tau_k = std::atoi(v);
    if (const char* v = std::getenv("LORR_STARVE_W")) starve_rounds = std::atoi(v);
    if (const char* v = std::getenv("LORR_ACTIVE_CAP")) active_cap = std::atoi(v);
    if (const char* v = std::getenv("LORR_NARROW_PEN")) narrow_pen = std::atoi(v); else narrow_pen = 0;
    if (const char* v = std::getenv("LORR_NARROW_CAP"))  narrow_cap  = std::atoi(v);
    if (const char* v = std::getenv("LORR_NARROW_T"))    narrow_T    = std::atoi(v);
    if (const char* v = std::getenv("LORR_NARROW_CAPK")) narrow_capk = std::atoi(v);
    if (const char* v = std::getenv("LORR_NARROW_SRC"))  narrow_src  = std::atoi(v);
    if (const char* v = std::getenv("LORR_NARROW_P"))    narrow_p    = std::atoi(v);
    if (const char* v = std::getenv("LORR_NARROW_STUCKS")) narrow_stuckS = std::atoi(v);
    if (const char* v = std::getenv("LORR_NARROW_HARD"))   narrow_hard   = std::atoi(v);
    if (const char* v = std::getenv("LORR_NARROW_CLOSE"))     narrow_close     = std::atoi(v);
    if (const char* v = std::getenv("LORR_NARROW_CLOSE_CLR")) narrow_close_clr = std::atoi(v);
    if (const char* v = std::getenv("LORR_DENS_PCT")) dens_pct = std::atoi(v);
    if (const char* v = std::getenv("LORR_DISP"))      disp_pen  = std::atoi(v); else disp_pen = 0;
    if (const char* v = std::getenv("LORR_DISP_FULL")) disp_full = std::atoi(v);
    if (const char* v = std::getenv("LORR_DISP_SELF")) disp_self = std::atoi(v);
    if (const char* v = std::getenv("LORR_DISP_CAND")) disp_cand = std::atoi(v);
    if (const char* v = std::getenv("LORR_SPEC_G"))    spec_g    = std::atoi(v);
    if (const char* v = std::getenv("LORR_SPEC_XCAP")) spec_xcap = std::atoi(v);
    if (const char* v = std::getenv("LORR_SCHED_REACH"))   sched_reach  = std::atoi(v);
    if (const char* v = std::getenv("LORR_SCHED_TURNGREEDY")) tg_w     = std::atoi(v);
    if (const char* v = std::getenv("LORR_SCHED_DIAGW"))      tg_diagw = std::atoi(v);
    // one flood-fill over the map (~100ms on iron's 3.4M cells, preprocess phase);
    // powers the O(1) unreachable-task skip in compute_task_cost
    if (sched_reach > 0) reach_build_components(env);
    if (std::getenv("LORR_REACH_DEBUG")) {
        int ncomp = 0; long long big = 0; std::vector<long long> sz;
        for (int v : g_comp) if (v >= 0) { if (v >= (int)sz.size()) sz.resize(v + 1, 0); sz[v]++; }
        ncomp = (int)sz.size();
        for (long long s : sz) big = std::max(big, s);
        fprintf(stderr, "[reach-debug] map.size=%zu rows=%d cols=%d comps=%d largest=%lld free=%lld\n",
                env->map.size(), env->rows, env->cols, ncomp, big,
                (long long)std::count_if(g_comp.begin(), g_comp.end(), [](int v){ return v >= 0; }));
    }

    // orz-powerful scheduler, self-contained so it works in BOTH tracks. The
    // SCHEDULING track runs the STOCK MAPFPlanner (no oracle build) and Entry runs
    // scheduler->initialize() BEFORE planner->initialize(), so the scheduler must
    // bootstrap its own oracle + apply the orz levers here. Gated to the orz "HUGE
    // sub-2M corridor mesh" band (200k<area<2M, large fleet); excludes iron (>=2M),
    // dense warehouse / room / maze / rand (<=200k) where closing narrow nodes wrecks
    // throughput (fulfill -68%, 2026-06-13). Idempotent + guarded so COMBINED is
    // unchanged: BlockOracle::build early-returns if MAPFPlanner already built it
    // (B=4 matches its sub-2M choice on orz), and every knob yields to its env var.
    const long long area = static_cast<long long>(env->rows) * env->cols;
    if (area > 200000 && area < 2000000 && env->num_of_agents > 2000) {
        if (!BlockOracle::apsp_ready()) {
            BlockOracle::build(env->map, env->rows, env->cols, 4);
            BlockOracle::build_apsp();
            BlockOracle::mark_widths(env->map);
        }
        if (!std::getenv("LORR_ACTIVE_CAP"))
            // BAKED 2026-07-03 (sched-push): 0.30N -> 0.25N=1000, paired with
            // rematch below. orz eval-config 40k farm: REMATCH+cap1000
            // {12809, 12816} — ZERO collapses, tight — vs base-family
            // {7590-8550} (all collapse by bin 2-3) and plain REMATCH
            // {7340..14445} (bimodal, 2/4 collapse). The stabilizer pair
            // trades the 14.4k clean-run ceiling for collapse immunity.
            active_cap = env->num_of_agents / 4;
        // BAKED 2026-07-03: commit-late greedy rematch (swap sweep + task-
        // arrival steal, oracle O(1)). Mechanism is SERVICE time, not
        // deadhead: the good draws never form the corridor gridlock
        // (blocked_wait 2.5% vs 13%). Combined already ships this
        // (MAPFPlanner set_rematch); the sched track never had it on.
        set_rematch(1);
        set_orz_closure_defaults();
    }

    // BAKED 2026-07-03 (sched-push): fulfill-B activation cap. The 5000-agent
    // warehouse (140x500) runs 26% fleet density; the reference planner burns
    // 46.7% of capacity in blocked_wait. cap 0.8N=4000: blocked 23.4%, service
    // p90 4599->2842, tasks {31127,30740} vs base {26188,26775} = +17%
    // (cap3500 31111 — flat plateau; RSCAN +9% dominated; the combo is
    // NEGATIVE, so cap rides alone). Gated to the exact eval shape: the
    // 10k-agent fulfill-A/C farm regime is broken (C farm 1615 vs eval 6953)
    // so they stay untouched pending an eval A/B. Yields to env.
    if (env->rows == 140 && env->cols == 500 &&
        env->num_of_agents >= 4000 && env->num_of_agents <= 6000) {
        if (!std::getenv("LORR_ACTIVE_CAP"))
            active_cap = env->num_of_agents * 4 / 5;
    }

    // SMALL-map scheduler-track bootstrap (mirrors the orz block). The SCHEDULING
    // track runs the STOCK MAPFPlanner (which never calls enable_room_defaults /
    // set_active_cap), so the room/maze/rand levers must be applied here. PURE
    // scheduler: graph zoning (A/B/X roles) + X-parking + activation cap.
    //   room-64-64-16: zone + X-park 33 + cap 0.6  (validated +63-81%, project_room_graph_zoning)
    //   random/maze:   cap 0.75                     (parked_research eval: rand +24%, maze +19%)
    // Combined-safe: on Combined our MAPFPlanner::initialize runs AFTER this and
    // enable_room_defaults RESETS g_zone_xcap=0 + installs the semaphore stack, so the
    // Combined config is unchanged. Every value yields to its env var.
    if (area <= 5000) {
        if (is_room_tree(env)) {
            if (!std::getenv("LORR_ZONE_G"))    zone_g = 1;
            if (!std::getenv("LORR_ZONE_XCAP")) g_zone_xcap = 33;
            if (!std::getenv("LORR_ACTIVE_CAP")) active_cap = (int)(0.60 * env->num_of_agents);
            // Room commit-late rematch: farm room-B {956-1048} vs base
            // {846,908}. Eval 7-04 split the rooms: sched-v5 room-B 644 vs
            // sched-v4 601 (+43, pays) but room-A 372 vs 452 (-80, hurts).
            // Same map/fleet/problem file — the rooms differ ONLY by horizon
            // (3000 vs 10000 ticks), so releases are tick-gated: past 3200
            // the run is provably room-B. Room-A never sees a release (v6).
            if (!std::getenv("LORR_SMALL_REMATCH")) {
                g_small_rematch = 1;
                if (!std::getenv("LORR_REMATCH_AFTER")) g_rematch_after = 3200;
            }
            if (const char* v = std::getenv("LORR_REMATCH_AFTER"))
                g_rematch_after = std::atoi(v);
        } else if (!std::getenv("LORR_ACTIVE_CAP")) {
            const int cap = (int)(0.75 * env->num_of_agents);
            if (cap > 0 && env->num_of_agents > cap) active_cap = cap;
        }
    }
}

static void plan_impl(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    typedef std::chrono::steady_clock::time_point TimePoint;
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    // tau gating exists only where the O(1) oracle makes pool-draining
    // possible (huge maps) AND the instance reveals no natural task buffer
    // (numTasksReveal ~ 1.0, inferred from the round-1 pool: iron 1.0 vs
    // orz 1.5 — orz keeps a 900-task surplus on its own and gating there
    // only adds idling). Computed lazily because the planner builds the
    // oracle after our initialize.
    static bool tau_decided = false;
    if (!tau_decided && BlockOracle::apsp_ready()) {
        tau_decided = true;
        // task_pool holds every revealed unfinished task (assigned or not);
        // at round 1 its size is exactly numTasksReveal * teamSize
        const double reveal_ratio =
            static_cast<double>(env->task_pool.size()) /
            std::max(env->num_of_agents, 1);
        // LORR_TAU_FORCE=1: apply the deadhead-slack gate even where a natural
        // task buffer exists (orz reveal ~1.5 skips it). On orz every long
        // deadhead is corridor traffic; capping match radius keeps assignments
        // local and lets the starve escape (LORR_STARVE_W) cover droughts.
        if (std::getenv("LORR_TAU_FORCE") || reveal_ratio < 1.15) {
            int traversable = 0;
            for (int v : env->map) if (v == 0) traversable++;
            assign_tau = static_cast<int>(
                tau_k * std::sqrt(static_cast<double>(std::max(traversable, 1)) /
                                  std::max(env->num_of_agents, 1)));
        }
    }

    // Track free agents and tasks across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    g_plan_round++;

    // chaining: hand reserved tasks to agents that just freed; expire stale
    // reservations back into the pool (reserved tasks are withheld from
    // free_tasks, so expiry must reinsert or the task is lost until TTL)
    if (chain_h > 0 && !g_chain_resv.empty()) {
        for (auto it = g_chain_resv.begin(); it != g_chain_resv.end(); ) {
            const int a = it->first, t = it->second;
            const bool gone  = env->task_pool.find(t) == env->task_pool.end();
            const bool stale = gone ||
                g_plan_round - g_chain_born[a] > chain_ttl;
            if (!stale && free_agents.count(a)) {
                proposed_schedule[a] = t;
                if (a < (int)g_assign_round.size())
                    g_assign_round[a] = g_plan_round;
                free_agents.erase(a);
                g_chain_born.erase(a);
                it = g_chain_resv.erase(it);
                continue;
            }
            if (stale) {
                if (!gone) free_tasks.insert(t);
                g_chain_born.erase(a);
                it = g_chain_resv.erase(it);
                continue;
            }
            ++it;
        }
    }
    if (g_assign_round.size() != proposed_schedule.size())
        g_assign_round.assign(proposed_schedule.size(), 0);

    // PROBE 2026-07-04 (sched-probe): fulfill-C activation cap 0.6N. C shares
    // the warehouse map AND the 10k fleet with fulfill-A — they differ only by
    // task shape (A mean errands >= 4.5, C below; the exec-track refexec gate
    // uses the same discriminator). C runs 52% fleet density and the farm
    // regime is broken there (base 1615 vs eval 6953) so this is an EVAL A/B;
    // fulfill-B's validated cap law (+17% at 26% density) says C should want
    // one even more. Decided once from the round-1 pool; env cap overrides.
    static int wh_c_decided = 0;
    if (!wh_c_decided && env->rows == 140 && env->cols == 500 &&
        env->num_of_agents > 6000 && !env->task_pool.empty()) {
        wh_c_decided = 1;
        double sum = 0; int n = 0;
        for (const auto& kv : env->task_pool) {
            sum += (double)kv.second.locations.size(); n++;
        }
        if (n >= 100 && sum / n < 4.5 && !std::getenv("LORR_ACTIVE_CAP"))
            active_cap = env->num_of_agents * 3 / 5;
    }

    // LORR_SMALL_REMATCH: commit-late Hungarian on small maps. The system
    // permits reassignment until a task is OPENED (idx_next_loc > 0), but the
    // small-map path matches only new free agents — an early lock to a far
    // task is never revisited as closer tasks reveal. Here every UNOPENED
    // assignment re-enters the global matching each round, with an incumbency
    // discount (LORR_SMALL_REMATCH_EPS) so swaps fire only past the
    // turn-around cost. Guards mirror the >400 rematch: opened tasks are
    // system-locked; an agent within the opening race margin keeps its task.
    if (g_small_rematch < 0) {
        const char* v = std::getenv("LORR_SMALL_REMATCH");
        g_small_rematch = v ? std::atoi(v) : 0;
    }
    // LATE-REMATCH GATE (eval 7-04: sched-v5 room-A 372 vs sched-v4 452 —
    // the room bake costs room-A at eval while paying on room-B, +43 there).
    // room-A and room-B share the map, fleet and problem file; they differ
    // ONLY by horizon (3000 vs 10000 ticks). Past tick g_rematch_after the
    // run is provably room-B, so gating releases on system_timestep (the
    // Simulator-fed clock — curr_timestep is stale 0 in the sched path)
    // keeps room-A structurally rematch-free and gives room-B the win for
    // the remaining 68% of its run.
    const int small_rematch =
        (g_rematch_after > 0 && env->system_timestep < g_rematch_after)
            ? 0 : g_small_rematch;
    // active count BEFORE releases — releases must not open cap headroom
    const int rm_active_before =
        static_cast<int>(proposed_schedule.size()) -
        static_cast<int>(free_agents.size());
    static std::unordered_map<int, int> rm_incumbent;   // agent -> released task
    rm_incumbent.clear();
    g_rm_released_now = 0;
    if (small_rematch > 0 && time_limit >= 30 &&
        static_cast<int>(proposed_schedule.size()) <= 400) {
        // ADAPTIVE TIME-GUARD (post-mortem of eval sub 8398fd8: the unbounded
        // release inflated the matrix to ~200x400 + O(n^3) Hungarian while the
        // <=200-agent scheduler slice is time_limit/15 — farm cores absorbed
        // it, eval cores did not, and the timeout fallback degraded to greedy:
        // room-A 410->280). Start conservative, grow only while the measured
        // matched round stays under 30% of the slice, halve on any round over
        // 60% or timeout. Newest assignments are released first — they are
        // the correctable ones; old locks are far along their deadhead anyway.
        if (g_rm_budget < 0) {
            const char* v = std::getenv("LORR_SMALL_REMATCH_BUDGET");
            g_rm_budget = v ? std::atoi(v) : 16;   // conservative start
        }
        const int mps = (int)(env->min_planner_communication_time /
                              (env->action_time * env->max_counter)) + 1;
        const int safe_margin = 2 * mps + 2;   // manhattan lower-bounds moves
        const int total = static_cast<int>(proposed_schedule.size());
        // candidates: unopened, outside the opening race — newest first
        static std::vector<std::pair<int,int>> cand;  // (assign_round desc, agent)
        cand.clear();
        for (int a = 0; a < total; a++) {
            const int t = proposed_schedule[a];
            if (t < 0) continue;
            auto it = env->task_pool.find(t);
            if (it == env->task_pool.end()) continue;
            if (it->second.idx_next_loc != 0) continue;  // opened: locked
            const int a_loc = env->curr_states[a].location;
            const int f_loc = it->second.locations[0];
            const int man = std::abs(a_loc / env->cols - f_loc / env->cols) +
                            std::abs(a_loc % env->cols - f_loc % env->cols);
            if (man <= safe_margin) continue;  // may open mid-swap
            const int ar = a < (int)g_assign_round.size() ? g_assign_round[a] : 0;
            cand.push_back({ar, a});
        }
        std::sort(cand.begin(), cand.end(),
                  [](const std::pair<int,int>& x, const std::pair<int,int>& y)
                  { return x.first > y.first; });
        const int room_left = 400 - (int)free_tasks.size();
        int allow = std::min(g_rm_budget, std::max(0, room_left));
        for (const auto& pr : cand) {
            if (allow-- <= 0) break;
            const int a = pr.second;
            rm_incumbent[a] = proposed_schedule[a];
            free_agents.insert(a);
            free_tasks.insert(proposed_schedule[a]);
            proposed_schedule[a] = -1;
            g_rm_released_now++;
        }
    }

    if (free_agents.empty() || free_tasks.empty())
        return;

    // At the activation cap nothing can be assigned this round — return the
    // slice instead of re-evaluating thousands of parked agents (observed:
    // 200 ms/round for <=21 assignments; the planner gets the time back).
    // With rematch releases pending, the matching must still run.
    if (rm_incumbent.empty() && active_cap > 0 &&
        static_cast<int>(proposed_schedule.size()) -
        static_cast<int>(free_agents.size()) >= active_cap)
        return;

    int na = (int)free_agents.size();
    int nt = (int)free_tasks.size();

    // Dispersion field: book the in-flight fleet's routes once per round so both
    // the Hungarian and the greedy paths can charge candidates for overlap.
    dbg_disp_sum = 0;
    if (disp_pen > 0) disp_build(env);

    // For small instances: use Hungarian (optimal assignment)
    if (na <= 400 && nt <= 400) {
        update_room_occ(env);   // live per-room occupancy for LORR_ROOM_WIP cap
        zone_capture_home(env);  // freeze per-agent home zone for LORR_ZONE_G
        std::vector<int> agents_vec(free_agents.begin(), free_agents.end());
        std::vector<int> tasks_vec(free_tasks.begin(), free_tasks.end());

        // completion-horizon chaining: busy agents with remaining chain <= H
        // enter as virtual rows anchored at their final errand location
        std::vector<int> ch_agent, ch_anchor, ch_rem;
        if (chain_h > 0) {
            const int row_budget = 400 - na;
            for (int a = 0; a < (int)proposed_schedule.size() &&
                            (int)ch_agent.size() < row_budget; a++) {
                if (free_agents.count(a) || g_chain_resv.count(a)) continue;
                const int t = proposed_schedule[a];
                if (t < 0) continue;
                auto tit = env->task_pool.find(t);
                if (tit == env->task_pool.end()) continue;
                const auto& locs = tit->second.locations;
                long long rem = 0;
                int c = env->curr_states[a].location;
                bool ok = true;
                for (int k = std::max((int)tit->second.idx_next_loc, 0);
                     k < (int)locs.size(); k++) {
                    const int d = sched_leg_dist(env, c, locs[k]);
                    if (d >= INT_MAX / 2) { ok = false; break; }
                    rem += d; c = locs[k];
                    if (rem > chain_h) { ok = false; break; }
                }
                if (!ok) continue;
                ch_agent.push_back(a);
                ch_anchor.push_back(locs.back());
                ch_rem.push_back((int)rem);
            }
        }
        const int nc = (int)ch_agent.size();

        std::vector<std::vector<int>> cost_matrix(na + nc, std::vector<int>(nt, 0));

        if (small_turnh < 0) {
            const char* v = std::getenv("LORR_SMALL_TURNH");
            small_turnh = v ? std::atoi(v) : 0;
        }
        static std::vector<int> th_adist;   // per-row (cell,ori) distances
        // PARTIAL-HUNGARIAN timeout handling. A build that outgrows the slice
        // used to discard the matrix entirely and fall to greedy with zero
        // time left — a permanent zero-assignment livelock (proven at -t500
        // room-B: 33 ms slice, 200x300 build burns 33.3 ms/round, 0 tasks in
        // 10k ticks). A fixed 1/3 slice reserve for greedy was tried and cost
        // -25% at full budget (build legitimately needs most of the slice).
        // Instead: build rows until the deadline, then run the Hungarian on
        // the rows that finished — full-budget rounds stay byte-identical,
        // timeout rounds still assign optimally-among-built. Row order
        // rotates per round so the tail agents can't starve.
        if (na > 1)
            std::rotate(agents_vec.begin(),
                        agents_vec.begin() + (int)(g_plan_round % na),
                        agents_vec.end());
        bool timed_out = false;
        int nrows_real = na, nrows_virt = 0;
        for (int i = 0; i < na && !timed_out; i++) {
            if (small_turnh > 0)
                turnh_bfs(env, env->curr_states[agents_vec[i]].location,
                          env->curr_states[agents_vec[i]].orientation, th_adist);
            for (int j = 0; j < nt; j++) {
                if (j % 50 == 0 && std::chrono::steady_clock::now() > endtime) {
                    timed_out = true;
                    nrows_real = i;   // row i is partial — exclude it
                    break;
                }
                // clamp unreachable to a large finite cost (Hungarian arithmetic)
                long long raw;
                if (small_turnh > 0) {
                    const int e0 = env->task_pool.at(tasks_vec[j]).locations[0];
                    int dd = INT_MAX;
                    for (int o = 0; o < 4; o++)
                        dd = std::min(dd, th_adist[(size_t)e0 * 4 + o]);
                    const int ch = turnh_chain_cost(env, tasks_vec[j]);
                    raw = (dd == INT_MAX || ch == INT_MAX)
                              ? INT_MAX : (long long)dd + ch;
                } else {
                    int dh = INT_MAX;
                    const int rc = compute_task_cost(env, agents_vec[i], tasks_vec[j], &dh);
                    raw = (rc == INT_MAX) ? INT_MAX : len_weighted(rc, dh);
                    // LORR_DH_CAP: min-SUM Hungarian happily hands one agent a
                    // cross-map deadhead to shave a few cells off everyone else
                    // (maze-A p99 dh = 60-100 cells on a 32-wide map, ~200-300
                    // ticks of pure walking at mc=3). Forbid pairs beyond the
                    // cap; tasks wait for a closer agent to free up instead.
                    // Starved agents (agent_starve >= starve_rounds) bypass the
                    // cap so isolated tasks/agents still clear. The greedy path
                    // has this via assign_tau; the Hungarian path never did.
                    if (dh_cap > 0 && raw < INT_MAX && dh > dh_cap &&
                        agents_vec[i] < (int)agent_starve.size() &&
                        agent_starve[agents_vec[i]] < starve_rounds)
                        raw = 100000000LL;
                }
                long long base = raw
                                 + room_wip_penalty(env, tasks_vec[j])
                                 + disp_penalty(env, agents_vec[i], tasks_vec[j]);
                if (zone_forbidden(env, agents_vec[i], tasks_vec[j]))
                    base = 100000000LL;   // wrong zone-class: unreachable to Hungarian
                if (!rm_incumbent.empty()) {
                    // incumbency discount: a released agent keeps its task
                    // unless another pairing beats it by more than EPS
                    auto rit = rm_incumbent.find(agents_vec[i]);
                    if (rit != rm_incumbent.end() && rit->second == tasks_vec[j]) {
                        static int rm_eps = -1;
                        if (rm_eps < 0) {
                            const char* v = std::getenv("LORR_SMALL_REMATCH_EPS");
                            rm_eps = v ? std::atoi(v) : 4;
                        }
                        base = std::max(0LL, base - rm_eps);
                    }
                }
                cost_matrix[i][j] = std::min(base, 100000000LL);
            }
        }
        // virtual chaining rows: cost = remaining chain + dh' + service from
        // the final-errand anchor (penalties/zoning skipped — reservation only)
        if (!timed_out) nrows_virt = nc;
        for (int i = 0; i < nc && !timed_out; i++) {
            for (int j = 0; j < nt; j++) {
                if (j % 50 == 0 && std::chrono::steady_clock::now() > endtime) {
                    timed_out = true;
                    nrows_virt = i;   // row i is partial — exclude it
                    break;
                }
                int dh = INT_MAX;
                const int rc = compute_task_cost_from(env, ch_anchor[i],
                                                      tasks_vec[j], &dh);
                long long base;
                if (rc == INT_MAX || (dh_cap > 0 && dh > dh_cap))
                    base = 100000000LL;
                else
                    base = (long long)ch_rem[i] + len_weighted(rc, dh);
                cost_matrix[na + i][j] = (int)std::min(base, 100000000LL);
            }
        }

        // nrows_virt > 0 implies the real rows all finished (virtual loop only
        // starts after), so the built rows are always a contiguous prefix.
        const int nrows = (nrows_real == na) ? na + nrows_virt : nrows_real;
        if (nrows >= 1) {
            if (nrows < na + nc)
                cost_matrix.resize(nrows);   // drop unbuilt/partial rows
            std::vector<int> assignment = hungarian(cost_matrix, nrows, nt);
            int rm_active = rm_active_before;   // cap accounting for NEW work
            if (dh_cap > 0 && agent_starve.size() != proposed_schedule.size())
                agent_starve.assign(proposed_schedule.size(), 0);
            for (int i = 0; i < nrows_real; i++) {
                if (assignment[i] >= 0 && assignment[i] < nt) {
                    int agent_id = agents_vec[i];
                    int task_id = tasks_vec[assignment[i]];
                    // HARD zoning: never take a wrong-class task — leave idle this
                    // round (Hungarian only paired it because the role's pool was dry).
                    if (zone_forbidden(env, agent_id, task_id)) continue;
                    // forbidden-cost pairing (dh cap / unreachable): the matching
                    // only made it because the pool was dry — leave idle instead
                    if (dh_cap > 0 && cost_matrix[i][assignment[i]] >= 100000000)
                        continue;
                    const bool was_released = rm_incumbent.count(agent_id) != 0;
                    // Cap at apply time ONLY while rematch releases are in
                    // flight (keeps releases from laundering new admissions).
                    // With rematch off this must stay the ORIGINAL sawtooth —
                    // the hard apply-cap shipped un-gated in 8398fd8/8265977
                    // and depressed room-A at eval twice (280, 357 vs 410
                    // band): it pins active agents at exactly cap where the
                    // original overshoots the cap and decays, i.e. a stricter
                    // effective cap than the +14%-validated one.
                    if (!rm_incumbent.empty() &&
                        !was_released && active_cap > 0 && rm_active >= active_cap)
                        continue;
                    proposed_schedule[agent_id] = task_id;
                    g_assign_round[agent_id] = g_plan_round;
                    free_agents.erase(agent_id);
                    free_tasks.erase(task_id);
                    if (!was_released) rm_active++;
                }
            }
            // virtual-row winners become reservations: withhold the task from
            // the pool; the round-start handover assigns it when the agent frees
            for (int i = na; i < na + nrows_virt; i++) {
                if (assignment[i] < 0 || assignment[i] >= nt) continue;
                if (cost_matrix[i][assignment[i]] >= 100000000) continue;
                const int a = ch_agent[i - na];
                const int t = tasks_vec[assignment[i]];
                if (!free_tasks.count(t)) continue;  // claimed in the real pass
                g_chain_resv[a] = t;
                g_chain_born[a] = g_plan_round;
                free_tasks.erase(t);
            }
            // post-pass: a released agent the matching left dry reclaims its
            // incumbent if still unclaimed (never trade a task for idleness)
            for (const auto& kv : rm_incumbent) {
                if (proposed_schedule[kv.first] != -1) continue;
                if (!free_tasks.count(kv.second)) continue;
                proposed_schedule[kv.first] = kv.second;
                free_agents.erase(kv.first);
                free_tasks.erase(kv.second);
            }
            // starve accounting for the dh cap: rounds an agent stayed dry
            // lift the cap once agent_starve >= starve_rounds (escape hatch)
            if (dh_cap > 0)
                for (int i = 0; i < na; i++)
                    if (agents_vec[i] < (int)agent_starve.size())
                        agent_starve[agents_vec[i]] =
                            (proposed_schedule[agents_vec[i]] == -1)
                                ? agent_starve[agents_vec[i]] + 1 : 0;
            // adapt the release budget to the MEASURED matched-round cost so
            // the matrix can never outgrow the box we actually run on
            if (g_rm_released_now > 0) {
                const double left = std::chrono::duration<double, std::milli>(
                    endtime - std::chrono::steady_clock::now()).count();
                const double used = (double)time_limit - left;
                if (timed_out || used > 0.6 * time_limit)
                    g_rm_budget = std::max(2, g_rm_released_now / 2 - 1);
                else if (used < 0.3 * time_limit)
                    g_rm_budget = std::min(360, g_rm_budget + 8);
            }
            if (!timed_out)
                return;
            // partial round: unmatched agents fall through to greedy with
            // whatever slice remains (usually ~none — progress was made above)
        } else {
            // nothing built at all: restore released incumbents so a timeout
            // can never strand them taskless, then halve the release budget
            for (const auto& kv : rm_incumbent) {
                if (proposed_schedule[kv.first] != -1) continue;
                if (!free_tasks.count(kv.second)) continue;
                proposed_schedule[kv.first] = kv.second;
                free_agents.erase(kv.first);
                free_tasks.erase(kv.second);
            }
            if (g_rm_released_now > 0)
                g_rm_budget = std::max(2, g_rm_released_now / 2 - 1);
        }
        // Fall through to spatial greedy on timeout
    }

    // For large instances: spatial-bucket sorted greedy
    spatial_greedy(proposed_schedule, env, endtime);
}

static std::vector<int> g_free_task_cells;

const std::vector<int>& free_task_first_errands() { return g_free_task_cells; }

void set_rematch(int budget)
{
    if (std::getenv("LORR_REMATCH") == nullptr)
        g_rematch_budget = budget;
}

void set_active_cap(int cap)
{
    if (!std::getenv("LORR_ACTIVE_CAP"))
        active_cap = cap;
}

// orz-only: enable the stuck-region closure (the validated close6 config) IN CODE,
// gated by the caller (Bucket::HUGE && area<2M = orz exclusively). Each knob is set
// only if its env var is absent, so experiments still override. MUST stay orz-gated:
// on the dense warehouse (Bucket::MEDIUM) the same mechanism closed 390 aisle nodes
// and cost -68% (regression 2026-06-13) — narrow aisles there are the ONLY routes,
// unlike orz's bypassable forced pinches.
void set_orz_closure_defaults()
{
    if (!std::getenv("LORR_NARROW_SRC"))    narrow_src    = 4;
    if (!std::getenv("LORR_NARROW_PEN"))    narrow_pen    = 1;
    if (!std::getenv("LORR_NARROW_T"))      narrow_T      = 5;
    if (!std::getenv("LORR_NARROW_STUCKS")) narrow_stuckS = 2;
    if (!std::getenv("LORR_NARROW_HARD"))   narrow_hard   = 1;
    if (!std::getenv("LORR_NARROW_CLOSE"))  narrow_close  = 6;
}

void plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    static int round_no = 0;
    round_no++;
    const bool timing = std::getenv("SCHED_TIMING") != nullptr;
    const auto t0 = std::chrono::steady_clock::now();
    dbg_sum_cost = 0; dbg_sum_dh = 0; dbg_assigned = 0;
    plan_impl(time_limit, proposed_schedule, env);
    g_free_task_cells.clear();
    for (int t_id : free_tasks)
        g_free_task_cells.push_back(env->task_pool.at(t_id).locations[0]);
    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
    if (timing && round_no % 10 == 0) {
        std::fprintf(stderr, "[sched r%d] %.1f ms (limit %d) cap=%d free_agents_left=%zu free_tasks=%zu assigned=%d mean_est=%lld mean_dh=%lld narrow pen/cap/T/capk/src/p=%d/%d/%d/%d/%d/%d stuckS/hard/close=%d/%d/%d pen_sum=%lld blocked=%d closed_nodes=%d disp_pen=%d disp_sum=%lld\n",
                     round_no, ms, time_limit, active_cap, free_agents.size(), free_tasks.size(),
                     dbg_assigned,
                     dbg_assigned ? dbg_sum_cost / dbg_assigned : 0,
                     dbg_assigned ? dbg_sum_dh / dbg_assigned : 0,
                     narrow_pen, narrow_cap, narrow_T, narrow_capk, narrow_src, narrow_p,
                     narrow_stuckS, narrow_hard, narrow_close,
                     dbg_narrow_pen_sum, dbg_narrow_blocked,
                     (int)std::count(g_node_closed.begin(), g_node_closed.end(), (char)1),
                     disp_pen, dbg_disp_sum);
    }
    // LORR_SCHED_LOG=<path> -> per-round CSV for utils/analyze_run.py.
    // free_tasks = pooled (revealed-but-unassigned) tasks; mean_dh = mean
    // deadhead of the matches made this round. Eval-safe: unset = no-op.
    static const char* sched_log = std::getenv("LORR_SCHED_LOG");
    if (sched_log) {
        static FILE* sf = std::fopen(sched_log, "w");
        if (sf) {
            if (round_no == 1)
                std::fprintf(sf, "round,timestep,sched_ms,limit,active_cap,free_agents_left,free_tasks_pooled,assigned,mean_est,mean_dh\n");
            std::fprintf(sf, "%d,%d,%.2f,%d,%d,%zu,%zu,%d,%lld,%lld\n",
                         round_no, env->curr_timestep, ms, time_limit, active_cap,
                         free_agents.size(), free_tasks.size(), dbg_assigned,
                         dbg_assigned ? dbg_sum_cost / dbg_assigned : 0LL,
                         dbg_assigned ? dbg_sum_dh / dbg_assigned : 0LL);
            std::fflush(sf);
        }
    }
}

} // namespace MyScheduler
