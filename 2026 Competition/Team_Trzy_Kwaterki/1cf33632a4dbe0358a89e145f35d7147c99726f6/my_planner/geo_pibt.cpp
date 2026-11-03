#include "geo_pibt.h"
#include "block_oracle.h"
#include "lane_field.h"
#include "lever_config.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <climits>
#include <cstdint>
#include <queue>
#include <unordered_set>
#include <utility>
#include <vector>

namespace GeoPIBT {

namespace {

// monotone priorities persisting ACROSS planning rounds (classic PIBT):
// grows while an agent hasn't reached its goal, resets on arrival/new goal.
// Without this, two head-on convoy leaders alternate pushing each other
// every round and nobody backs out (orz 702 vs 719 — E33).
std::vector<long long> g_prio;
std::vector<int> g_last_goal;

// WAIT-FIELD (LORR_GEO_WAITW weight / LORR_GEO_WAITDECAY per-round decay /16):
// dynamic jam repulsion. The iron stuck fleet OSCILLATES (moves every round,
// net ~0 — census 07-14), so pins are detected by a NET-DISPLACEMENT window:
// anchor each agent's position every 16 plan() rounds; pinned iff net
// manhattan < 4 cells while off-goal (healthy flow ~1 cell/round, advancing
// queues ~0.5). Pinned/frozen agents deposit decaying penalty at their cell;
// neighbor scoring prices entering jam cells (w*field/64, chronic standoff
// ~2w units), so INFLOW detours and the standoff drains instead of being fed.
// Escape-style levers (shed heading bonuses when pinned) are REFUTED
// (monotone dose-DOWN); heading bonuses are load-bearing even for pinned
// agents — only reroute OTHERS. Validated: sig-20k ref 31,170 / W4 31,699;
// 60k ref 93,350 / W4 94,601 (+1.34%) on the pocket profile.
// Values from config at plan-time (patch_defaulted pattern); env overrides.
static int g_waitw = -1;          // -1 = unread; 0 = off
static int g_waitdecay = 14;
static std::vector<int> g_waitfield;
std::vector<int> g_stuck_rounds;  // consecutive zero-displacement rounds
std::vector<int> g_last_loc;
std::vector<int> g_anchor_loc;    // position 16 rounds ago
std::vector<int> g_anchor_age;
std::vector<uint8_t> g_pinned;    // net displacement < 4 cells over window

// MICRO-THREADING (LORR_GEO_THREADW weight / _THREADR radius / _THREADOCC
// occupied-cell soft cost / _THREADMAX agents per round): the counterfactual
// (07-14) showed geodesic corridors are 92% FREE at arrival — a pinned
// agent's wall is almost always transient and one-step greedy scoring cannot
// see around it. Per pinned agent, Dijkstra over a (2R+1)^2 window of the
// LIVE world (occupied +THREADOCC, jam cells priced by the wait-field), pick
// the exit minimizing detour + oracle-h (must beat h(start) by >2 cells),
// mark the first 4 path cells; rollout scoring pulls the agent onto them.
// Re-threaded every round, no commits (hard commits gridlock); only pinned
// agents touched. Farm: 60k W4-stack ref 94,022 / +T500 94,782 / +T200
// 96,057; half-budget (-t 500) stress PASSED (+3.3%). T200 > T500 on all
// three instruments — light pull. Values from config at plan-time.
static int g_threadw   = -1;      // -1 = unread; 0 = off
static int g_threadR   = 20;
static int g_threadocc = 32;
static int g_threadmax = 2000;
static std::vector<int> g_thread_cells;   // n x 4 target cells, -1 = none

// per-ensemble-member scratch (thread-private)
struct Scratch {
    std::vector<int> loc, ori;          // simulated agent state
    std::vector<int> claim;             // cell -> agent claiming it this step (round-stamped)
    std::vector<int> claim_stamp;
    std::vector<int> moved_to;          // agent -> cell it moves to this step (-1 stay)
    std::vector<uint8_t> acted;         // agent processed this step
    std::vector<int> stuck;             // consecutive non-FW steps (priority)
    std::vector<int> order;             // processing order
    std::vector<int> occ;               // cell -> agent currently there (-1)
    std::vector<int> yield_to;          // agent -> pusher agent id (-1 none)
    std::vector<int> prev_loc;          // agent -> cell vacated last step (-1)
    std::vector<std::vector<Action>> acts;
    long long progress = 0;             // sum of h-decrease (score)
};

// congestion: agents per 16x16 tile, built once per plan() from live state
struct Congestion {
    int tile_cols = 0;
    int tile_rows = 0;
    std::vector<uint16_t> count;
    std::vector<int> pot;       // diffused congestion potential (guidance field)
    int tile_of(int cell, int cols) const {
        const int r = cell / cols, c = cell % cols;
        return (r / 16) * tile_cols + (c / 16);
    }
    // Build the max-minus-decay potential cone around dense tiles. Seeds are
    // tiles with count >= floor; iter passes propagate the cone one tile/pass
    // (double-buffered so propagation is exactly `decay` per tile of distance).
    void build_pot(int iters, int decay, int floor) {
        const int N = (int)count.size();
        pot.assign(N, 0);
        for (int i = 0; i < N; i++)
            if (count[i] >= floor) pot[i] = count[i];
        if (iters <= 0 || decay <= 0) return;
        std::vector<int> nxt(N);
        for (int it = 0; it < iters; it++) {
            for (int t = 0; t < N; t++) {
                int best = pot[t];
                const int r = t / tile_cols, c = t % tile_cols;
                if (r > 0)               best = std::max(best, pot[t - tile_cols] - decay);
                if (r < tile_rows - 1)   best = std::max(best, pot[t + tile_cols] - decay);
                if (c > 0)               best = std::max(best, pot[t - 1] - decay);
                if (c < tile_cols - 1)   best = std::max(best, pot[t + 1] - decay);
                nxt[t] = best;
            }
            pot.swap(nxt);
        }
    }
};

const int DIRS_ROW[4] = {0, 1, 0, -1};  // E S W N
const int DIRS_COL[4] = {1, 0, -1, 0};

// LORR_GEO_ROTW: rotation weight in neighbor scoring. At max_counter ticks
// per action a rotation costs exactly one move, but weight 1 prices it at a
// quarter of an h-cell (h is scaled x4) — the fleet staircases along diagonal
// gradients and burns 30% of all capacity rotating (E38). Weight 4 prices a
// turn at its true cost.
static int g_rotw = []{ const char* v = getenv("LORR_GEO_ROTW"); return v ? atoi(v) : 4; }();  // default 4: E48 +30.4% at the real iron config

// Anti-livelock knobs (AUDIT_deadlock.md). Defaults off pending A/Bs.
// PRIOCAP bounds the priority arms race so the seed tiebreak (the ensemble's
// only diversity) keeps firing late-game. ANTIOSC: (a) rotation no longer
// resets stuck; (b) re-entering the cell vacated last step is penalized
// unless it strictly improves h — kills flip-flops and slow rings.
static int g_priocap = []{ const char* v = getenv("LORR_GEO_PRIOCAP"); return v ? atoi(v) : 0; }();
static int g_antiosc = []{ const char* v = getenv("LORR_GEO_ANTIOSC"); return v ? atoi(v) : 0; }();

// STRAIGHT-COMMIT (LORR_GEO_STRAIGHT, ported from iron-stripe wip 84dfa84):
// dominant bonus for continuing the current heading when it strictly improves h
// (oracle-gated h_n < h_here: no wall-ward commit, no overshoot-livelock like
// raw inertia). Collapses block-graph staircase walking into clean L-runs.
// Validated +2.06% @iron 60k, rotate -3.4% (06-29). Default 0 = off.
static int g_straight = []{ const char* v = getenv("LORR_GEO_STRAIGHT"); return v ? atoi(v) : 1000; }();  // SHIPPED default (iron-only: GeoPIBT gated area>=2M)

// Lane field (DESIGN_v7): DIRW = wrong-way penalty in neighbor scoring
// (h is scaled x4, so 8 ~= 2 h-cells of detour pressure). LANEWMAX bounds
// which passage widths the field applies to. LANEGATE=1 additionally treats
// a width<=2 lane cell occupied by an opposing-facing agent as a wall
// (hard head-on prevention; fallback if soft weights leave residual meets).
// Heading inertia (v7.2, iron rotate% 30 even at rotw4): sub-h-cell bonus
// for continuing straight — breaks h-equal diagonal-staircase ties toward
// the current heading instead of alternating turns. 0 = off.
// BAKED 2026-06-15: default 2 = +29% iron at the real 10k/60k config (43.8k vs
// 33.9k base, 5 samples; plateau over 1..3, catastrophic at >=6). A 2-point
// straight-continuation bonus (< one h-cell = 4) suppresses the diagonal-
// staircase rotation (22% of capacity) WITHOUT overriding goal-seeking h. Iron-
// only (GeoPIBT runs on area>=2M; other maps use TFOG). See IRON_CLUTCH.md.
static int g_inertia = []{ const char* v = getenv("LORR_GEO_INERTIA"); return v ? atoi(v) : 2; }();
static int g_dirw = []{ const char* v = getenv("LORR_GEO_DIRW"); return v ? atoi(v) : 8; }();
static int g_lanewmax = []{ const char* v = getenv("LORR_GEO_LANEWMAX"); return v ? atoi(v) : 4; }();
static int g_lanegate = []{ const char* v = getenv("LORR_GEO_LANEGATE"); return v ? atoi(v) : 0; }();

// ---- Congestion potential field (guidance graph) -------------------------
// The legacy congestion term (`2*count/8` at the candidate cell) is LOCAL: it
// only discriminates among the 4 immediate neighbours, so it is useless inside
// a large jam where every neighbour sits in an equally dense tile — the agent
// just keeps pushing toward its goal THROUGH the blob (iron clutch). To route
// AROUND a forming blob the heuristic itself must be congestion-aware. We build
// a diffused potential from the live per-tile counts: a cone of penalty that
// rises at each dense tile and decays linearly with distance (max-minus-decay,
// a chamfer-style distance potential). Its gradient reaches CONGDIFF tiles out,
// so an agent feels — and curves around — a jam from far away, and an agent
// INSIDE the jam is pushed down-gradient toward the nearest edge (drains it).
// The field is rebuilt every plan() from current positions, so as the blob
// grows the repulsion grows: a self-LIMITING field replacing the self-
// REINFORCING sink. Default CONGW=0 -> field off -> byte-identical to baseline.
static int g_congw    = []{ const char* v = getenv("LORR_GEO_CONGW");    return v ? atoi(v) : 0; }();   // weight (0 = off)
static int g_congdiff = []{ const char* v = getenv("LORR_GEO_CONGDIFF"); return v ? atoi(v) : 12; }();  // diffusion radius (tiles)
static int g_congdecay= []{ const char* v = getenv("LORR_GEO_CONGDECAY");return v ? atoi(v) : 30; }();  // potential drop per tile
static int g_congden  = []{ const char* v = getenv("LORR_GEO_CONGDEN");  return v ? atoi(v) : 16; }();  // score denominator
static int g_congmin  = []{ const char* v = getenv("LORR_GEO_CONGMIN");  return v ? atoi(v) : 60; }();  // ignore tiles below this count (don't repel from light traffic)

// ---- STATIC demand-betweenness guidance graph (LORR_GEO_BTW) --------------
// The reactive potential field chases INSTANTANEOUS congestion and oscillates
// (agents flee the current jam, re-jam elsewhere next round; net ~neutral on
// iron). The fix is PROACTIVE, STABLE guidance: precompute once which oracle
// blocks carry the most shortest-paths over the (uniform) task demand, and
// permanently bias routing AWAY from those high-betweenness blocks onto the
// map's parallel routes. No oscillation (static), and it pre-spreads load
// toward a balanced (Wardrop-ish) equilibrium instead of all funnelling onto
// geodesics. Built lazily on the first plan() once the APSP oracle is ready,
// from N random origin-destination samples routed over the block graph.
// btw[node] is scaled 0..100 (100 = busiest). Default weight 0 = off.
static int g_btw_w   = []{ const char* v = getenv("LORR_GEO_BTW");      return v ? atoi(v) : 0; }();    // weight (0 = off)
static int g_btw_n   = []{ const char* v = getenv("LORR_GEO_BTW_N");    return v ? atoi(v) : 20000; }(); // OD samples
static int g_btw_den = []{ const char* v = getenv("LORR_GEO_BTW_DEN");  return v ? atoi(v) : 16; }();   // score denominator
static std::vector<int> g_btw;          // per-node betweenness 0..100
static bool g_btw_ready = false;

// ---- Targeted static clot patch (LORR_GEO_PATCH) -------------------------
// User's idea: "artificially patch the clot so agents simply never choose it."
// A surgical, ALWAYS-ON repulsion bump centered on the KNOWN iron clot
// (chokepoint where the narrow c~1600 N-S corridor meets the open west). Unlike
// the reactive field (broad, oscillates, only nudges to adjacent cells) this is
// a fixed, steep, local cost cone so agents skirt the chokepoint entirely and
// take the open-west bypass — with zero collateral diversion elsewhere. SOFT
// (a cost, not a wall) so connectivity is never broken. Penalty = w*(R-manh)/R,
// max at center, 0 at radius R. Default off. Center/radius env-overridable.
static int g_patch_w  = []{ const char* v = getenv("LORR_GEO_PATCH");    return v ? atoi(v) : 0; }();   // weight (0=off)
static int g_patch_r  = []{ const char* v = getenv("LORR_GEO_PATCH_R");  return v ? atoi(v) : 110; }();  // radius (cells, manhattan)
static int g_patch_rc = []{ const char* v = getenv("LORR_GEO_PATCH_RC"); return v ? atoi(v) : 1040; }(); // clot center row
static int g_patch_cc = []{ const char* v = getenv("LORR_GEO_PATCH_CC"); return v ? atoi(v) : 1600; }(); // clot center col
// LORR_GEO_PATCH_LET = % of agents that IGNORE the patch and may still pass
// through the chokepoint (user's idea): keeps a controlled trickle of flow so
// the corridor's capacity isn't wholly abandoned while the bulk divert to the
// open-west bypass. Deterministic per-agent (stable hash) so each agent's
// see/no-see is fixed across the run. 0 = nobody passes (full wall).
static int g_patch_let = []{ const char* v = getenv("LORR_GEO_PATCH_LET"); return v ? atoi(v) : 0; }();
// ---- ONE-WAY breach (LORR_GEO_ONEWAY) -------------------------------------
// The right-side wall has its only E-W crossing for ~325 rows at a ~1-wide
// breach (~r1047) between two N-S lanes; bidirectional use head-on-deadlocks it.
// Make it one-way: 1 = West->East only (forbid eastward... no: forbid the
// WESTward FW into the breach), 2 = East->West only. The blocked direction
// detours to the wide crossings (r757-847 N / r1173-1334 S). Breach box below.
static int g_oneway = []{ const char* v = getenv("LORR_GEO_ONEWAY"); return v ? atoi(v) : 0; }();
static inline bool in_breach(int r,int c){ return r>=1033 && r<=1062 && c>=1611 && c<=1626; }
// AWARENESS steering (user's insight): the hard gate alone just relocates the
// queue to the gate mouth because the oracle still routes wrong-way agents AT the
// breach. So additionally make the WRONG-WAY direction expensive in a radius
// around the breach — a directional repulsion cone that pushes wrong-way traffic
// to the wide N/S crossings BEFORE it arrives, while the allowed direction is
// untouched. Small radius so it doesn't also block the alternate crossings.
static int g_oneway_w = []{ const char* v = getenv("LORR_GEO_ONEWAY_W"); return v ? atoi(v) : 0; }();   // steer weight (0=off)
static int g_oneway_r = []{ const char* v = getenv("LORR_GEO_ONEWAY_R"); return v ? atoi(v) : 130; }();  // steer radius (manhattan)
static const int BREACH_RC = 1047, BREACH_CC = 1618;
static inline bool patch_sees(int agent) {        // true => this agent is repelled
    if (g_patch_let <= 0) return true;
    return (unsigned)(agent * 2654435761u) % 100u >= (unsigned)g_patch_let;
}

// cliff-guard recovery: wrapper calls trigger_recovery(R) when the fleet has
// completed nothing for a long window; we zero all priorities (re-shuffles
// the stable order that froze into deadlock geometry) and require strict
// h-descent for FW for the next R planning rounds (rings cannot survive
// strict descent).
static int g_recovery_rounds = 0;
static bool g_reset_pending = false;

inline int rot_steps(int from, int to)
{
    const int d = (to - from + 4) % 4;
    return d == 0 ? 0 : (d == 2 ? 2 : 1);
}

inline Action rot_action(int from, int to)
{
    const int d = (to - from + 4) % 4;
    return d == 1 ? Action::CR : Action::CCR;  // d==2: CR twice (handled stepwise)
}

// Build the static demand-betweenness field: route N random OD pairs over the
// block graph and count per-node crossings (∝ how much traffic each block must
// carry under uniform demand). Deterministic LCG so the field is reproducible.
// One-time, ~ms (route_nodes is O(1)-per-edge on the prebuilt APSP).
static void build_betweenness(SharedEnvironment* env)
{
    const int nn = BlockOracle::num_nodes();
    g_btw.assign(nn, 0);
    std::vector<long long> cnt(nn, 0);
    std::vector<int> freecells;
    const int ncell = static_cast<int>(env->map.size());
    freecells.reserve(ncell / 4);
    for (int c = 0; c < ncell; c++) if (env->map[c] == 0) freecells.push_back(c);
    if (freecells.empty()) { g_btw_ready = true; return; }
    unsigned long long s = 0x2545F4914F6CDD1DULL;
    const int M = static_cast<int>(freecells.size());
    auto rnd = [&](int m) {
        s = s * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<int>((s >> 33) % static_cast<unsigned>(m));
    };
    std::vector<int> buf;
    for (int k = 0; k < g_btw_n; k++) {
        const int a = freecells[rnd(M)], b = freecells[rnd(M)];
        if (a == b) continue;
        if (BlockOracle::route_nodes(a, b, buf) >= 0)
            for (int nd : buf) if (nd >= 0 && nd < nn) cnt[nd]++;
    }
    long long mx = 1;
    for (int i = 0; i < nn; i++) if (cnt[i] > mx) mx = cnt[i];
    for (int i = 0; i < nn; i++) g_btw[i] = static_cast<int>(100 * cnt[i] / mx);
    g_btw_ready = true;
}

}  // namespace

void plan(SharedEnvironment* env, const std::vector<int>& goals,
          std::vector<std::vector<Action>>& actions, int steps,
          int time_budget_ms, int ensemble_max)
{
    LaneField::ensure(env);
    const auto t_end = std::chrono::steady_clock::now() +
                       std::chrono::milliseconds(time_budget_ms);
    const int n = env->num_of_agents;
    const int cols = env->cols, rows = env->rows;
    const size_t ncells = env->map.size();

    if (static_cast<int>(g_prio.size()) != n) {
        g_prio.assign(n, 0);
        g_last_goal.assign(n, -1);
    }
    if (g_reset_pending) {
        std::fill(g_prio.begin(), g_prio.end(), 0);
        g_reset_pending = false;
    }
    for (int i = 0; i < n; i++) {
        if (goals[i] < 0 || goals[i] != g_last_goal[i] ||
            env->curr_states[i].location == goals[i]) {
            g_prio[i] = 0;
            g_last_goal[i] = goals[i];
        } else if (g_priocap <= 0 || g_prio[i] < g_priocap) {
            g_prio[i]++;
        }
    }

    // wait-field: read config once (plan-time, after lever_config::load), then
    // maintain the pin detector + deposit/decay each round. env overrides.
    if (g_waitw < 0) {
        const char* v = getenv("LORR_GEO_WAITW");
        g_waitw = v ? atoi(v) : lever_config::get_int("LORR_GEO_WAITW");
        const char* vd = getenv("LORR_GEO_WAITDECAY");
        if (vd) g_waitdecay = atoi(vd);
        else if (lever_config::has("LORR_GEO_WAITDECAY"))
            g_waitdecay = lever_config::get_int("LORR_GEO_WAITDECAY");
    }
    if (g_threadw < 0) {
        const char* v = getenv("LORR_GEO_THREADW");
        g_threadw = v ? atoi(v) : lever_config::get_int("LORR_GEO_THREADW");
        if (const char* vr = getenv("LORR_GEO_THREADR"))   g_threadR   = atoi(vr);
        if (const char* vo = getenv("LORR_GEO_THREADOCC")) g_threadocc = atoi(vo);
        if (const char* vm = getenv("LORR_GEO_THREADMAX")) g_threadmax = atoi(vm);
    }
    if (g_waitw > 0 || g_threadw > 0) {
        if (static_cast<int>(g_stuck_rounds.size()) != n) {
            g_stuck_rounds.assign(n, 0);
            g_last_loc.assign(n, -1);
            g_anchor_loc.assign(n, -1);
            g_anchor_age.assign(n, 0);
            g_pinned.assign(n, 0);
        }
        for (int i = 0; i < n; i++) {
            const int loc = env->curr_states[i].location;
            if (goals[i] >= 0 && loc != goals[i] && loc == g_last_loc[i])
                g_stuck_rounds[i]++;
            else
                g_stuck_rounds[i] = 0;
            g_last_loc[i] = loc;
            if (++g_anchor_age[i] >= 16) {
                if (g_anchor_loc[i] >= 0 && goals[i] >= 0 && loc != goals[i]) {
                    const int dr = std::abs(loc / cols - g_anchor_loc[i] / cols);
                    const int dc = std::abs(loc % cols - g_anchor_loc[i] % cols);
                    g_pinned[i] = (dr + dc) < 4;
                } else {
                    g_pinned[i] = 0;
                }
                g_anchor_loc[i] = loc;
                g_anchor_age[i] = 0;
            }
            if (goals[i] < 0 || loc == goals[i]) g_pinned[i] = 0;
        }
        if (g_waitfield.size() != ncells) g_waitfield.assign(ncells, 0);
        for (auto& v : g_waitfield) v = v * g_waitdecay / 16;
        for (int i = 0; i < n; i++)
            if (g_pinned[i] || g_stuck_rounds[i] > 0)
                g_waitfield[g_last_loc[i]] += 16;
    }
    const bool strict_descent = g_recovery_rounds > 0;
    if (g_recovery_rounds > 0) g_recovery_rounds--;

    // congestion snapshot from live positions
    Congestion cong;
    cong.tile_cols = (cols + 15) / 16;
    cong.tile_rows = (rows + 15) / 16;
    cong.count.assign(static_cast<size_t>(cong.tile_rows) * cong.tile_cols, 0);
    for (int i = 0; i < n; i++)
        cong.count[cong.tile_of(env->curr_states[i].location, cols)]++;
    if (g_congw > 0)
        cong.build_pot(g_congdiff, g_congdecay, g_congmin);
    if (g_btw_w > 0 && !g_btw_ready)
        build_betweenness(env);
    // BAKED 2026-06-15: iron clot patch. On the iron map (scene_mp_2p_01,
    // 1912x1800) a medium static repulsion bump at the clot chokepoint
    // (1040,1600) offloads transit traffic to the open-west bypass = +10% on top
    // of inertia (47.8k vs 43.4k, 2 samples; W=400 is the peak — 300 weak,
    // 500/800 over-repel). Gated to the exact iron geometry so no other map can
    // trigger it; env LORR_GEO_PATCH still overrides. Per-map tuning is allowed.
    // Iron clot patch comes from config (scene_mp_2p_01.json sets GEO_PATCH=400;
    // geometry rc/cc/r/let from default.json). Read here (plan-time, after load) so
    // the per-map file is authoritative. env LORR_GEO_PATCH* still overrides.
    static bool patch_defaulted = false;
    if (!patch_defaulted) {
        patch_defaulted = true;
        g_patch_w   = lever_config::get_int("LORR_GEO_PATCH");
        g_patch_r   = lever_config::get_int("LORR_GEO_PATCH_R");
        g_patch_rc  = lever_config::get_int("LORR_GEO_PATCH_RC");
        g_patch_cc  = lever_config::get_int("LORR_GEO_PATCH_CC");
        g_patch_let = lever_config::get_int("LORR_GEO_PATCH_LET");
    }

    // SMOOTHH (port of iron-line 911e1dc): use the route-aware smooth oracle
    // (BlockOracle::h_smooth) instead of the block-flat h_direct. Fixes the
    // open-terrain "grille" (no within-block gradient) and wall-hugging
    // (manhattan fallback pointing through obstacles). Validated +5.6% on iron
    // 60k (OMP=24, same-binary A/B); no-regression by construction: the
    // open/manhattan regime is byte-identical to h_direct, only the
    // oracle-dominated plateau gains a within-block exit gradient. Gated to
    // iron-class (area >= 2M) so corridor maps are untouched. Value from config
    // (default.json LORR_GEO_SMOOTHH; env overrides): 0=off, 1=grille-only,
    // 2=+wall-hug regime test (the mode split lives in block_oracle.cpp).
    static const int g_smoothh = lever_config::get_int("LORR_GEO_SMOOTHH");
    const bool use_smooth = g_smoothh > 0 &&
        static_cast<long long>(rows) * cols >= 2000000;

    auto h_to = [&](int cell, int goal) {
        if (goal < 0) return 0;
        bool reach = true;
        const int h = use_smooth ? BlockOracle::h_smooth(cell, goal, reach)
                                 : BlockOracle::h_direct(cell, goal, reach);
        return reach ? h : INT_MAX / 4;
    };

    // micro-threading pass: local live-world Dijkstra per pinned agent (see
    // lever comment). Serial section before the rollouts; read-only inside.
    if (g_threadw > 0) {
        g_thread_cells.assign(static_cast<size_t>(n) * 4, -1);
        static std::vector<uint8_t> occ_now;
        occ_now.assign(ncells, 0);
        for (int i = 0; i < n; i++)
            occ_now[env->curr_states[i].location] = 1;
        std::vector<int> cand;
        for (int i = 0; i < n; i++)
            if (g_pinned[i] && goals[i] >= 0) cand.push_back(i);
        if (static_cast<int>(cand.size()) > g_threadmax)
            cand.resize(g_threadmax);
        const int R = g_threadR;
        #pragma omp parallel for schedule(dynamic, 8)
        for (int ci = 0; ci < static_cast<int>(cand.size()); ci++) {
            if (std::chrono::steady_clock::now() >= t_end) continue;
            const int i = cand[ci];
            const int sc = env->curr_states[i].location;
            const int sr = sc / cols, scc = sc % cols;
            const int r0 = std::max(0, sr - R), c0 = std::max(0, scc - R);
            const int r1 = std::min(rows - 1, sr + R), c1 = std::min(cols - 1, scc + R);
            const int wh = r1 - r0 + 1, ww = c1 - c0 + 1;
            std::vector<int> dist(static_cast<size_t>(wh) * ww, INT_MAX);
            std::vector<int16_t> par(static_cast<size_t>(wh) * ww, -1);
            auto lidx = [&](int r, int c) { return (r - r0) * ww + (c - c0); };
            using QE = std::pair<int, int>;  // (dist, local idx)
            std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
            dist[lidx(sr, scc)] = 0;
            pq.push({0, lidx(sr, scc)});
            while (!pq.empty()) {
                const QE top = pq.top(); pq.pop();
                const int dcur = top.first, li = top.second;
                if (dcur > dist[li]) continue;
                const int r = r0 + li / ww, c = c0 + li % ww;
                for (int d = 0; d < 4; d++) {
                    const int nr = r + DIRS_ROW[d], nc = c + DIRS_COL[d];
                    if (nr < r0 || nr > r1 || nc < c0 || nc > c1) continue;
                    const int ncell = nr * cols + nc;
                    if (env->map[ncell] != 0) continue;
                    int w = 4;                       // one move (h scale x4)
                    if (occ_now[ncell]) w += g_threadocc;
                    if (g_waitw > 0 && !g_waitfield.empty())
                        w += g_waitw * g_waitfield[ncell] / 64;
                    const int nd = dcur + w;
                    const int nli = lidx(nr, nc);
                    if (nd < dist[nli]) {
                        dist[nli] = nd;
                        par[nli] = static_cast<int16_t>(li);
                        pq.push({nd, nli});
                    }
                }
            }
            // best exit: min detour-cost + oracle h; must beat standing at the
            // start's h by more than a 2-cell margin to be worth steering.
            const int h0 = h_to(sc, goals[i]);
            long long best = static_cast<long long>(h0) - 8;
            int bestli = -1;
            for (int li = 0; li < wh * ww; li++) {
                if (dist[li] == INT_MAX) continue;
                const int cell = (r0 + li / ww) * cols + (c0 + li % ww);
                const long long tot =
                    static_cast<long long>(dist[li]) + h_to(cell, goals[i]);
                if (tot < best) { best = tot; bestli = li; }
            }
            if (bestli < 0) continue;
            // walk back to start, record the first 4 path cells
            std::vector<int> rev;
            for (int li = bestli; li >= 0 && par[li] >= 0; li = par[li])
                rev.push_back((r0 + li / ww) * cols + (c0 + li % ww));
            const int len = static_cast<int>(rev.size());
            for (int k = 0; k < 4 && k < len; k++)
                g_thread_cells[static_cast<size_t>(i) * 4 + k] = rev[len - 1 - k];
        }
    }

    // one ensemble member: full multi-step rollout under a priority seed
    auto run_member = [&](Scratch& S, uint32_t seed) {
        S.loc.resize(n); S.ori.resize(n);
        S.moved_to.assign(n, -1);
        S.acted.assign(n, 0);
        S.stuck.assign(n, 0);
        S.claim.assign(ncells, -1);
        S.claim_stamp.assign(ncells, -1);
        S.occ.assign(ncells, -1);
        S.yield_to.assign(n, -1);
        S.prev_loc.assign(n, -1);
        S.acts.assign(n, {});
        S.progress = 0;
        for (int i = 0; i < n; i++) {
            S.loc[i] = env->curr_states[i].location;
            S.ori[i] = env->curr_states[i].orientation;
            S.acts[i].reserve(steps);
        }
        S.order.resize(n);
        for (int i = 0; i < n; i++) S.order[i] = i;

        for (int t = 0; t < steps; t++) {
            // priority: most-stuck first; seed-hashed tiebreak for diversity
            std::stable_sort(S.order.begin(), S.order.end(), [&](int a, int b) {
                if (g_prio[a] != g_prio[b]) return g_prio[a] > g_prio[b];
                if (S.stuck[a] != S.stuck[b]) return S.stuck[a] > S.stuck[b];
                return ((a + 1) * seed) % 1000003u < ((b + 1) * seed) % 1000003u;
            });
            const int stamp = t;
            // pass 1: everyone claims its own cell by default (wait)
            for (int i = 0; i < n; i++) {
                S.moved_to[i] = -1;
                S.acted[i] = 0;
                S.occ[S.loc[i]] = i;
                if (S.claim_stamp[S.loc[i]] != stamp) {
                    S.claim[S.loc[i]] = i;
                    S.claim_stamp[S.loc[i]] = stamp;
                }
            }
            // pass 2: in priority order, try to act
            for (int idx = 0; idx < n; idx++) {
                const int i = S.order[idx];
                const int goal = goals[i];
                const int cur = S.loc[i];
                S.acted[i] = 1;
                // yielding: pusher's cell is forbidden while it stands there
                int forbid = -1;
                if (S.yield_to[i] >= 0) {
                    const int pusher = S.yield_to[i];
                    const int pc = S.loc[pusher];
                    const int dr = std::abs(pc / cols - cur / cols);
                    const int dc = std::abs(pc % cols - cur % cols);
                    if (dr + dc == 1)
                        forbid = pc;
                    else
                        S.yield_to[i] = -1;  // pusher gone
                }
                if (goal < 0 || (cur == goal && forbid < 0)) {
                    S.acts[i].push_back(Action::W);
                    S.stuck[i] = 0;
                    continue;
                }
                // rank the 4 neighbors by oracle h + congestion + turn cost;
                // free candidates beat occupied ones; remember the best
                // unacted blocker for a push (corridor head-on resolution)
                int best_dir = -1, best_score = INT_MAX;
                int push_dir = -1, push_score = INT_MAX;
                const int h_here = h_to(cur, goal);
                for (int d = 0; d < 4; d++) {
                    const int nr = cur / cols + DIRS_ROW[d];
                    const int nc = cur % cols + DIRS_COL[d];
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    const int ncell = nr * cols + nc;
                    if (env->map[ncell] == 1 || ncell == forbid) continue;
                    // general one-way field: against-flow moves are illegal at
                    // the executor too (the oracle already routes around them).
                    if (BlockOracle::oneway_blocked(cur, ncell)) continue;
                    if (g_oneway && in_breach(nr, nc)) {
                        if (g_oneway == 1 && d == 2) continue;  // W->E only: block westward entry
                        if (g_oneway == 2 && d == 0) continue;  // E->W only: block eastward entry
                    }
                    if (g_lanegate && LaneField::narrow(ncell)) {
                        // head-on into a narrow lane: opposing-facing
                        // occupant makes the cell a wall this step
                        const int who = S.occ[ncell];
                        if (who >= 0 && who != i &&
                            S.ori[who] == ((d + 2) & 3))
                            continue;
                    }
                    const int h_n = goal < 0 ? 0 : h_to(ncell, goal);
                    if (h_n >= INT_MAX / 4) continue;
                    if (strict_descent && goal >= 0 && h_n >= h_here &&
                        forbid < 0)
                        continue;  // recovery: only strictly improving moves
                    int score = h_n * 4 + rot_steps(S.ori[i], d) * g_rotw +
                                2 * cong.count[cong.tile_of(ncell, cols)] / 8;
                    if (g_congw > 0)
                        score += g_congw * cong.pot[cong.tile_of(ncell, cols)] / g_congden;
                    if (g_btw_w > 0 && !g_btw.empty()) {
                        const int bnd = BlockOracle::node_of_cell(ncell);
                        if (bnd >= 0 && bnd < (int)g_btw.size())
                            score += g_btw_w * g_btw[bnd] / g_btw_den;
                    }
                    if (g_patch_w > 0 && patch_sees(i)) {
                        const int manh = std::abs(nr - g_patch_rc) +
                                         std::abs(nc - g_patch_cc);
                        if (manh < g_patch_r)
                            score += g_patch_w * (g_patch_r - manh) / g_patch_r;
                    }
                    // directional awareness steer: wrong-way moves near the breach
                    // are FLAT huge cost -> never chosen, so wrong-way traffic
                    // detours to the wide N/S crossings before it ever arrives.
                    if (g_oneway && g_oneway_w > 0) {
                        const bool wrong = (g_oneway == 1 && d == 2) ||
                                           (g_oneway == 2 && d == 0);
                        if (wrong && std::abs(nr - BREACH_RC) + std::abs(nc - BREACH_CC) < g_oneway_r)
                            score += g_oneway_w;
                    }
                    if (d == S.ori[i]) score -= g_inertia;
                    // straight-commit: prefer continuing the heading among h-improving
                    // moves only (oracle-gated -> no wall-ward straight, no overshoot).
                    if (g_straight > 0 && goal >= 0 && d == S.ori[i] && h_n < h_here)
                        score -= g_straight;
                    if (g_antiosc && ncell == S.prev_loc[i] && h_n >= h_here)
                        score += 64;  // do not re-enter the cell just vacated
                    // wait-field: entering a cell where agents sit pinned is
                    // priced by the live jam intensity — inflow detours, the
                    // standoff drains instead of being fed.
                    if (g_waitw > 0 && !g_waitfield.empty())
                        score += g_waitw * g_waitfield[ncell] / 64;
                    // micro-thread: dominant pull onto this agent's computed
                    // thread cells — a pinned agent walks its multi-step line
                    // around the transient wall instead of oscillating at it.
                    if (g_threadw > 0 && !g_thread_cells.empty()) {
                        const size_t tb = static_cast<size_t>(i) * 4;
                        if (ncell == g_thread_cells[tb] ||
                            ncell == g_thread_cells[tb + 1] ||
                            ncell == g_thread_cells[tb + 2] ||
                            ncell == g_thread_cells[tb + 3])
                            score -= g_threadw;
                    }
                    // yielding agents: any legal cell will do, prefer cheap
                    if (forbid >= 0 && goal >= 0)
                        score = rot_steps(S.ori[i], d) * 4 + h_n;
                    if (LaneField::wrong_way(ncell, d, g_lanewmax))
                        score += g_dirw;  // soft one-way: applies to yields too
                    const int occupant = S.occ[ncell];
                    const bool claimed_other =
                        S.claim_stamp[ncell] == stamp && S.claim[ncell] != i;
                    if (!claimed_other && score < best_score) {
                        best_score = score;
                        best_dir = d;
                    }
                    if (occupant >= 0 && occupant != i && !S.acted[occupant] &&
                        score < push_score) {
                        push_score = score;
                        push_dir = d;
                    }
                }
                // if the best move targets a standing unacted agent, push it:
                // flag it to yield and wait this step; chains propagate as
                // each yielder finds ITS best cell blocked in turn
                if (best_dir >= 0) {
                    const int bcell = (cur / cols + DIRS_ROW[best_dir]) * cols +
                                      cur % cols + DIRS_COL[best_dir];
                    const int occupant = S.occ[bcell];
                    if (occupant >= 0 && occupant != i && !S.acted[occupant]) {
                        S.yield_to[occupant] = i;
                        S.acts[i].push_back(Action::W);
                        S.stuck[i]++;
                        continue;
                    }
                }
                if (best_dir < 0) {
                    if (push_dir >= 0) {
                        const int pcell = (cur / cols + DIRS_ROW[push_dir]) * cols +
                                          cur % cols + DIRS_COL[push_dir];
                        S.yield_to[S.occ[pcell]] = i;
                    }
                    S.acts[i].push_back(Action::W);
                    S.stuck[i]++;
                    continue;
                }
                if (S.ori[i] != best_dir) {
                    S.acts[i].push_back(rot_action(S.ori[i], best_dir));
                    S.ori[i] = (S.acts[i].back() == Action::CR)
                                   ? (S.ori[i] + 1) % 4
                                   : (S.ori[i] + 3) % 4;
                    if (!g_antiosc)
                        S.stuck[i] = 0;  // rotating is progress
                    continue;
                }
                // move forward: claim target, release own cell claim
                const int nr = cur / cols + DIRS_ROW[best_dir];
                const int nc = cur % cols + DIRS_COL[best_dir];
                const int ncell = nr * cols + nc;
                S.claim[ncell] = i;
                S.claim_stamp[ncell] = stamp;
                // release own cell so a follower can take it (convoys!)
                if (S.claim_stamp[cur] == stamp && S.claim[cur] == i) {
                    S.claim[cur] = -1;
                    S.claim_stamp[cur] = -1;
                }
                S.acts[i].push_back(Action::FW);
                S.moved_to[i] = ncell;
                S.occ[cur] = -1;
                S.occ[ncell] = i;
                if (goal >= 0) {
                    const int h_n = h_to(ncell, goal);
                    S.progress += (h_here - h_n);
                }
                S.prev_loc[i] = cur;
                S.loc[i] = ncell;
                if (!g_antiosc || goal < 0 || h_to(ncell, goal) < h_here)
                    S.stuck[i] = 0;
                S.yield_to[i] = -1;
            }
        }
    };

    // ensemble: members are independent rollouts over thread-private Scratch
    // (g_prio/goals/cong read-only inside run_member; the oracle is
    // thread-safe after build) — run them in PARALLEL. The sealed planner is
    // single-threaded and the eval box has 32 vCPUs; sequentially we fit ~32
    // members at 10k agents, in parallel the same budget buys the full
    // ensemble in ~1/8 the wall (or 4x the members in fast-mode sims).
    // Member 0 always runs; workers skip members whose start is past t_end.
    std::vector<Scratch> members(std::max(1, ensemble_max));
    std::vector<uint8_t> ran(members.size(), 0);
    #pragma omp parallel for schedule(dynamic, 1)
    for (int mi = 0; mi < static_cast<int>(members.size()); mi++) {
        if (mi != 0 && std::chrono::steady_clock::now() >= t_end)
            continue;
        run_member(members[mi], 0x9E3779B9u * (mi + 1) + (mi ? 12345u : 0u));
        ran[mi] = 1;
    }
    int best = 0;
    for (int mi = 1; mi < static_cast<int>(members.size()); mi++)
        if (ran[mi] && members[mi].progress > members[best].progress)
            best = mi;

    const Scratch& W = members[best];
    actions.assign(n, {});
    for (int i = 0; i < n; i++) actions[i] = W.acts[i];
}

void trigger_recovery(int rounds)
{
    g_reset_pending = true;
    g_recovery_rounds = rounds;
}

}  // namespace GeoPIBT
