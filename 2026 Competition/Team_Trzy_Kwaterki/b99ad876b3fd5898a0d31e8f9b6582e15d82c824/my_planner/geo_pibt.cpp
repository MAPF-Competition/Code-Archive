#include "geo_pibt.h"
#include "block_oracle.h"
#include "lane_field.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <climits>
#include <cstdint>
#include <unordered_set>
#include <vector>

namespace GeoPIBT {

namespace {

// monotone priorities persisting ACROSS planning rounds (classic PIBT):
// grows while an agent hasn't reached its goal, resets on arrival/new goal.
// Without this, two head-on convoy leaders alternate pushing each other
// every round and nobody backs out (orz 702 vs 719 — E33).
std::vector<long long> g_prio;
std::vector<int> g_last_goal;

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
// SMOOTHH: use the route-aware smooth oracle (BlockOracle::h_smooth) instead of
// the block-flat h_direct. Fixes the open-terrain "grille" (no within-block
// gradient) and wall-hugging (manhattan fallback points through obstacles).
// BAKED ON by default (validated +5.6% on iron 60k, OMP=24; no-regression by
// construction: the open/manhattan regime is byte-identical to h_direct, only the
// oracle-dominated plateau gains a within-block exit gradient). Gated to iron-class
// (area >= 2M) at the call site so corridor maps (if GeoPIBT runs there via lanes)
// are untouched. env LORR_GEO_SMOOTHH=0 disables (A/B ablation).
static int g_smoothh = []{ const char* v = getenv("LORR_GEO_SMOOTHH"); return v ? atoi(v) : 1; }();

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

// ---- TURN-AWARE heuristic (LORR_GEO_TURNH) --------------------------------
// h_direct/h_smooth are TURN-BLIND distance fields: in open terrain every
// monotone-h path looks equal, so among the many manhattan-shortest routes
// (the 1-turn "L" and the N-turn "staircase" alike) only the myopic per-step
// rotw/inertia terms discriminate. They price the IMMEDIATE turn but not the
// FUTURE turns a route still owes. TURNH closes that: it adds the minimum
// remaining turns from (neighbor cell, heading-after-the-move) to the goal,
// priced at one rotation each (== a move at mc ticks; score is x4 so a turn is
// g_turnh, default 4 when on). This makes the guidance prefer cells from which
// the goal is reached with fewer turns -> commit to one axis, take the corner
// optimally, and stop overshooting (which is what lets inertia be raised). Only
// applied in the OPEN/manhattan regime (h_n == manhattan), where the closed-form
// below is exact; in the oracle/detour plateau it is skipped (the straight-L
// assumption is invalid behind obstacles). Default 0 = off (A/B). Iron-class
// only at the call site (gated like SMOOTHH).
static int g_turnh = []{ const char* v = getenv("LORR_GEO_TURNH"); return v ? atoi(v) : 0; }();

// ---- DETOUR penalty (LORR_GEO_DETOURPEN) ----------------------------------
// iron is a huge OPEN arena, travel-bound (sparse agents, no map-wide
// congestion). Agents nonetheless walk ~35% farther than the geodesic: PIBT
// greedy lets an agent step AWAY from its goal (h_n > h_here) to dodge, then
// come back. On a sparse map those dodges are mostly unforced and just lengthen
// the path. DETOURPEN adds a soft extra cost per cell of h-increase, so an agent
// only backs away when the alternative is genuinely blocked (the push/yield
// machinery still resolves true head-ons). SOFT (a cost, not strict_descent's
// hard ban) so it cannot gridlock the way rotw>=6 does. Default 0 = off (A/B).
// Iron-class only (gated with big_map at the call site).
static int g_detourpen = []{ const char* v = getenv("LORR_GEO_DETOURPEN"); return v ? atoi(v) : 0; }();

// ---- PORTFOLIO ensemble (LORR_GEO_PORTFOLIO) ------------------------------
// Instead of an ensemble that varies only the priority-seed, give members
// DIFFERENT path-efficiency configs (inertia, detourpen) and let the existing
// progress-selection keep the round's winner. Aggressive straight-line/anti-
// detour configs shorten paths when traffic allows but gridlock when it
// doesn't; a global setting must pick one (the rotw>=6 / detourpen cliff). A
// portfolio sidesteps the cliff: member 0 is always the safe base, so the
// chosen plan is >= base every round, while in calm rounds a sharper member
// wins and trims the ~35% over-geodesic travel. Default 0 = off (identical to
// the seed-only ensemble). Iron-class only (big_map gates the levers anyway).
static int g_portfolio = []{ const char* v = getenv("LORR_GEO_PORTFOLIO"); return v ? atoi(v) : 0; }();
// per-member (inertia, detourpen) overrides cycled across members 1..N
// (member 0 always = base globals). Tuned for the iron travel-bound regime.
static const int PF_INERTIA[]   = {3, 2, 4, 3, 2, 4};
static const int PF_DETOURPEN[] = {2, 3, 2, 4, 1, 6};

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

// ---- (REMOVED 2026-06-28) Targeted static clot patch (LORR_GEO_PATCH) ------
// The clot patch (a static repulsion bump at the east-pocket chokepoint that
// shoved transit traffic onto the open-west bypass) was +10% in the 2026-06-15
// config but became REDUNDANT once the iron one-way field landed (one-way already
// diverts that traffic). On the current travel-bound config its forced ~110-cell
// detour costs more travel than the congestion it relieves: removing it = +7.8%
// at the real 60k config (51,567 vs 47,858, polimi OMP8; replicate 51,509, so
// not noise). Fully removed. See project_iron_pathefficiency_refuted / _60k_diagnosis.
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

// Minimum number of 90-degree turns to reach a goal offset (dr,dc) from a cell
// while currently facing `ori`, assuming open terrain (a clear manhattan L
// exists). dr = goal_row - cur_row, dc = goal_col - cur_col. Dirs E=0 S=1 W=2 N=3
// (DIRS_ROW/COL above). Exact for the open regime:
//   aligned (one axis): 0 if facing it, 1 if perpendicular, 2 if opposite.
//   both axes (an L):    1 if facing one of the two needed dirs, else 2.
inline int min_turns(int dr, int dc, int ori)
{
    const bool needE = dc > 0, needW = dc < 0, needS = dr > 0, needN = dr < 0;
    const bool faceE = ori == 0, faceS = ori == 1, faceW = ori == 2, faceN = ori == 3;
    const int axes = (dr != 0) + (dc != 0);
    if (axes == 0) return 0;                          // at goal
    const bool facing_needed = (needE && faceE) || (needW && faceW) ||
                               (needS && faceS) || (needN && faceN);
    if (axes == 2) return facing_needed ? 1 : 2;      // L-shape
    // aligned on one axis
    if (facing_needed) return 0;                      // straight shot
    const bool facing_opposite = (needE && faceW) || (needW && faceE) ||
                                 (needS && faceN) || (needN && faceS);
    return facing_opposite ? 2 : 1;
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

    // smooth oracle only on iron-class maps (>=2M cells); validated there. Other
    // GeoPIBT maps (corridor lanes/rescue) keep the proven h_direct.
    const bool big_map = static_cast<long long>(rows) * cols >= 2000000;
    const bool use_smooth = g_smoothh && big_map;
    const bool use_turnh = g_turnh > 0 && big_map;
    auto h_to = [&](int cell, int goal) {
        if (goal < 0) return 0;
        bool reach = true;
        const int h = use_smooth ? BlockOracle::h_smooth(cell, goal, reach)
                                 : BlockOracle::h_direct(cell, goal, reach);
        return reach ? h : INT_MAX / 4;
    };

    // one ensemble member: full multi-step rollout under a priority seed.
    // p_inertia/p_detourpen are per-member (PORTFOLIO mode varies them across
    // members; the progress-selection then keeps whichever config did best this
    // round, so an aggressive config that would gridlock globally is simply not
    // chosen — never worse than the base member).
    auto run_member = [&](Scratch& S, uint32_t seed, int p_inertia, int p_detourpen) {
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
                const int gr = goal >= 0 ? goal / cols : -1;
                const int gc = goal >= 0 ? goal % cols : -1;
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
                    // turn-aware future-turn cost: only in the open/manhattan
                    // regime (h_n == straight-line dist), where the closed-form
                    // min_turns is exact. Heading after this FW step is d.
                    if (use_turnh && goal >= 0) {
                        const int manh_n = std::abs(nr - gr) + std::abs(nc - gc);
                        if (h_n == manh_n)
                            score += g_turnh * min_turns(gr - nr, gc - nc, d);
                    }
                    // soft detour penalty: discourage stepping away from goal
                    if (p_detourpen > 0 && big_map && goal >= 0 && h_n > h_here)
                        score += p_detourpen * (h_n - h_here);
                    if (g_congw > 0)
                        score += g_congw * cong.pot[cong.tile_of(ncell, cols)] / g_congden;
                    if (g_btw_w > 0 && !g_btw.empty()) {
                        const int bnd = BlockOracle::node_of_cell(ncell);
                        if (bnd >= 0 && bnd < (int)g_btw.size())
                            score += g_btw_w * g_btw[bnd] / g_btw_den;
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
                    if (d == S.ori[i]) score -= p_inertia;
                    if (g_antiosc && ncell == S.prev_loc[i] && h_n >= h_here)
                        score += 64;  // do not re-enter the cell just vacated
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
    const int pf_n = (int)(sizeof(PF_INERTIA) / sizeof(PF_INERTIA[0]));
    #pragma omp parallel for schedule(dynamic, 1)
    for (int mi = 0; mi < static_cast<int>(members.size()); mi++) {
        if (mi != 0 && std::chrono::steady_clock::now() >= t_end)
            continue;
        // member 0 always = base globals; portfolio varies the rest
        int p_in = g_inertia, p_dp = g_detourpen;
        if (g_portfolio && big_map && mi > 0) {
            p_in = PF_INERTIA[(mi - 1) % pf_n];
            p_dp = PF_DETOURPEN[(mi - 1) % pf_n];
        }
        run_member(members[mi], 0x9E3779B9u * (mi + 1) + (mi ? 12345u : 0u), p_in, p_dp);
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
