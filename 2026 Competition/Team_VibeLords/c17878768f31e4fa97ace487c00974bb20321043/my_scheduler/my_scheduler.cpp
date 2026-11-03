#include "my_scheduler.h"

#include "heuristics.h"  // DefaultPlanner::get_h (true-distance / Manhattan oracle)

#include <algorithm>
#include <chrono>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <strings.h>  // strcasecmp
#include <queue>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace MyScheduler {

// ---------------------------------------------------------------------
// Tunables
// ---------------------------------------------------------------------
// k-nearest candidate tasks generated per reassignable agent. Caps the
// pairwise get_h work and keeps the matching graph sparse.
static const int    KNN          = 8;
// Hysteresis: only accept a same-coverage re-match if it saves at least
// this many units of total makespan. Prevents inter-step churn / flapping.
static const long long HYST      = 4;
// Coverage weight in the lexicographic score: must dominate any plausible
// total makespan so that covering one more task always wins.
static const long long COVER_W   = 1000000000LL;  // 1e9
// Auction (C1) safety caps.
static const int    AUCTION_EPS  = 1;     // minimum bid increment
// Check the wall clock every this many heuristic evaluations.
static const int    CLOCK_EVERY  = 256;

// --- C1PLUS knobs (anti-churn / commitment). Active only in MODE_C1PLUS; in
//     MODE_C1 both are forced to 0 => byte-identical c1. -----------------
// #1 Incumbency bonus: a net-value bonus added to an agent's OWN seed edge
// inside solve_auction. Benchmarks (real density, random-1810) showed it is
// neutral alone (-0.1%) and CANCELS the locking gain when combined (c1plus
// default -1%), so it is DROPPED: shipped default 0. Kept as a 0-default,
// env-overridable knob (SCHED_INCUMBENCY) for future experiments only.
static const long long INCUMBENCY_DEFAULT = 0;
// #2 Imminent-pickup locking radius: if a reassignable agent is within this
// many (true-distance) cells of its seed task's first errand it is about to
// open that task -> keep it committed (do NOT pool it), killing the
// about-to-open validator race. LOCK_RADIUS sweep on random-1810 peaked at
// r=3 (+3.23%, vs +2.76% r=1, -1.34% r=5) -> shipped default 3.
// 0 => disabled => exact c1. Env override: SCHED_LOCK_RADIUS.
static const int    LOCK_RADIUS_DEFAULT   = 3;
// #2 gate: locking is Pareto-safe only on roomy maps. On small/tight maps
// (e.g. maze-32-32-2 = 1024 cells) committing an agent onto its pickup blocks
// narrow passages -> deadlock (-5.24% regression). Above this cell count the
// win holds (room-64-64-16 = 4096 cells, +1.6%). The threshold cleanly
// separates maze (1024) from room (4096+). Maps with fewer total cells than
// this disable locking (lock_radius treated as 0 => exact c1). Env override:
// SCHED_LOCK_MIN_CELLS.
static const long long LOCK_MIN_CELLS     = 2000;

// ---------------------------------------------------------------------
// Persistent state (forked from default scheduler).
// ---------------------------------------------------------------------
static std::mt19937 mt;
static std::unordered_set<int> free_agents;
static std::unordered_set<int> free_tasks;

// ---------------------------------------------------------------------
// Mode resolution
// ---------------------------------------------------------------------
#ifndef SCHED_DEFAULT_MODE
#define SCHED_DEFAULT_MODE 3   // 0=default, 1=c2, 2=c1, 3=c1plus  (c1+incumbency+locking = shipped mode; compiled default for submission)
#endif

SchedMode active_mode()
{
    static SchedMode cached = []() -> SchedMode {
#ifdef SCHED_FORCE_MODE
        // Compile-time pin: ignore the environment entirely.
        return static_cast<SchedMode>(SCHED_FORCE_MODE);
#else
        const char* e = std::getenv("MY_SCHEDULER");
        if (e != nullptr) {
            if (strcasecmp(e, "default") == 0 || std::strcmp(e, "0") == 0)
                return MODE_DEFAULT;
            if (strcasecmp(e, "c2") == 0 || std::strcmp(e, "2c") == 0 ||
                std::strcmp(e, "1") == 0 || strcasecmp(e, "regret") == 0)
                return MODE_C2;
            if (strcasecmp(e, "c1plus") == 0 || strcasecmp(e, "c1+") == 0 ||
                std::strcmp(e, "3") == 0)
                return MODE_C1PLUS;
            if (strcasecmp(e, "c1") == 0 || std::strcmp(e, "2") == 0 ||
                strcasecmp(e, "lap") == 0 || strcasecmp(e, "auction") == 0)
                return MODE_C1;
        }
        return static_cast<SchedMode>(SCHED_DEFAULT_MODE);
#endif
    }();
    static bool logged = [&]() {
        const char* nm = (cached == MODE_DEFAULT) ? "default"
                       : (cached == MODE_C2) ? "c2-regret"
                       : (cached == MODE_C1) ? "c1-auction"
                       : "c1plus = c1 + lock(r=3, gated by map size)";
        std::fprintf(stderr, "[my_scheduler] active mode = %s\n", nm);
        return true;
    }();
    (void)logged;
    return cached;
}

// ---------------------------------------------------------------------
// C1PLUS knob resolution (env override, mode-gated). Both knobs are ONLY
// active in MODE_C1PLUS; every other mode (incl. plain MODE_C1) pins them to
// 0 so the auction / graph are byte-identical to c1. Resolved once + cached.
// ---------------------------------------------------------------------
static int env_int(const char* name, int dflt)
{
    const char* e = std::getenv(name);
    if (e == nullptr || *e == '\0')
        return dflt;
    return std::atoi(e);
}

// Net-value bonus on an agent's own seed (incumbent) edge inside solve_auction.
long long incumbency_bonus()
{
    static long long cached = []() -> long long {
        if (active_mode() != MODE_C1PLUS)
            return 0;  // exact c1 / c2 / default
        int v = env_int("SCHED_INCUMBENCY", (int)INCUMBENCY_DEFAULT);
        return (v < 0) ? 0 : (long long)v;
    }();
    return cached;
}

// Imminent-pickup lock radius used in build_graph. 0 => locking disabled.
int lock_radius()
{
    static int cached = []() -> int {
        if (active_mode() != MODE_C1PLUS)
            return 0;
        int v = env_int("SCHED_LOCK_RADIUS", LOCK_RADIUS_DEFAULT);
        return (v < 0) ? 0 : v;
    }();
    return cached;
}

// Minimum total map cells for locking to be active (Pareto-safety gate).
// Maps below this disable locking -> exact c1 (e.g. maze). Resolved once.
long long lock_min_cells()
{
    static long long cached =
        (long long)env_int("SCHED_LOCK_MIN_CELLS", (int)LOCK_MIN_CELLS);
    return cached;
}

// ---------------------------------------------------------------------
// AGENT METERING (parking excess robots to relieve over-saturation).
//
// Density data showed the warehouse is over-saturated: ~3000 active robots
// deliver MORE total tasks than all 6900 (per-robot throughput collapses as
// density rises). So we cap the number of ACTIVELY-WORKING robots at K and
// PARK the rest out of the way (WPPL SoCS'24 "disabling agents" trick, §4.2):
// a parked robot is left UNASSIGNED here (proposed_schedule = -1). The planner
// then gives it a dummy goal = its current cell and the LOWEST PIBT priority,
// so active robots simply push it aside (it drifts to low-traffic spots and
// does not hard-block). See default_planner/planner.cpp (METER_ON path).
//
// OFF (METER_ON unset/0) => this whole block is skipped => byte-identical to
// the sched_v2 baseline.
//
// Knobs (all read once, cached):
//   METER_ON    gate (1/true/yes/on). Off => no metering.
//   METER_K     absolute cap on active working robots.
//   METER_FRAC  fraction of teamSize active (e.g. 0.45); used iff METER_K
//               unset/<=0. If neither is set, defaults to METER_FRAC_DEFAULT.
// ---------------------------------------------------------------------
static const double METER_FRAC_DEFAULT = 0.5;  // active half if METER_ON but no K/FRAC given

// ---------------------------------------------------------------------
// AUTO-GATE: compiled-default enablement of the fast-seed + metering fix.
//
// Measured per-map (sim, K=3500): the fix (cheap-distance "fast seed" that
// does not time out + cap active robots at K, parking the excess) is a big WIN
// on large maps -- warehouse-6900 +79%, warehouse-10000 +601%, bos-3100 +49%,
// orz-8600 +25%, iron-10000 +137% -- but a LOSS on small maps -- random-1810
// -21% (there the exact-BFS seed the baseline can afford makes better
// assignments than our cheap seed). The discriminator is the MAP SIZE, not the
// team size: bos has only 3100 agents but a 65k-cell map and WINS, so an
// agent-count gate would wrongly exclude it. So we AUTO-ENABLE on big MAPS,
// decided ONCE at init from the cell count:
//     enable  <=>  (cols * rows) > SCHED_GATE_CELLS   (default 50000)
// This captures warehouse(70k), bos(65k), orz(978k), iron(3.4M) and excludes
// random/room(4096), maze(1024).
//
// COMPILED DEFAULT = gate ACTIVE with NO env vars set (the eval sets none):
// the fix turns itself on iff the map is big enough. When the gate is OFF the
// binary is byte-identical to sched_v2 (original exact-BFS greedy_seed, no
// metering).
//
// Env OVERRIDES (testing/tuning only -- the eval sets none of these):
//   SCHED_GATE_OFF=1     force the pure sched_v2 baseline (gate never fires).
//   SCHED_GATE_CELLS     map cell-count threshold for auto-enable (default 50000).
//   SCHED_GATE_K         active-robot cap K when gated on (default 3500).
//   SCHED_FAST_SEED=1/0  manual override of the fast seed; wins over the gate.
//   METER_ON=1/0         manual override of metering; wins over the gate.
//   METER_K / METER_FRAC manual cap override; METER_K wins over SCHED_GATE_K.
// ---------------------------------------------------------------------
static const long long SCHED_GATE_CELLS_DEFAULT = 50000;
static const int       SCHED_GATE_K_DEFAULT     = 3500;
// Active-robot cap as a fraction of map cells (capacity-scaled). warehouse 70k ->
// 3500 (metered, as on the eval); iron 3.4M -> 172k (never throttles its ~10k
// fleet); orz 978k -> 49k; bos 65k -> 3277 (> its 3100 agents, so no throttle).
static const double    SCHED_GATE_CAP_FRAC      = 0.05;

static inline bool env_truthy(const char* v)
{
    return v != nullptr && (strcasecmp(v, "1") == 0 || strcasecmp(v, "true") == 0 ||
                            strcasecmp(v, "yes") == 0 || strcasecmp(v, "on") == 0);
}

// Tri-state read of a boolean env override: 1 = explicitly truthy,
// 0 = explicitly falsy (present but "0"/"false"/...), -1 = unset/empty.
static inline int env_override(const char* name)
{
    const char* e = std::getenv(name);
    if (e == nullptr || *e == '\0') return -1;
    return env_truthy(e) ? 1 : 0;
}

static inline double env_double(const char* name, double dflt)
{
    const char* e = std::getenv(name);
    if (e == nullptr || *e == '\0') return dflt;
    return std::atof(e);
}

// SCHED_DEBUG=1 -> emit per-window / per-pair mechanism traces on stderr.
static inline bool sched_debug()
{
    static int c = env_truthy(std::getenv("SCHED_DEBUG")) ? 1 : 0;
    return c != 0;
}

// =====================================================================
// SCHED_V6 features. Adaptive metering (FEATURE 1) is COMPILED DEFAULT-ON:
// the active-agent cap tracks task backlog, bounded by the proven sched_v4
// cap (SCHED_ADAPTIVE_METER=0 restores exact sched_v4). The cost terms
// (FEATURE 2 turn-cost, FEATURE 3 kernel-cost) stayed DEAD in A/B testing and
// remain env-gated DEFAULT-OFF (add exactly 0 unless explicitly enabled).
// =====================================================================

// ---- FEATURE 2: turn-aware assignment cost -------------------------------
// Penalise the robot's INITIAL heading mismatch toward a task's first errand.
// A 90-degree turn costs ~maxCounter (~10) ticks in the 2026 model, so the
// per-turn weight defaults to 10 (override SCHED_TURN_W). Turns needed to face
// the task are 0 (aligned), 1 (perpendicular) or 2 (behind).
static inline bool turn_cost_on()
{
    static int c = (env_override("SCHED_TURN_COST") == 1) ? 1 : 0;
    return c != 0;
}
static inline double turn_cost_w()
{
    static double w = env_double("SCHED_TURN_W", 10.0);
    return w;
}
// Number of 90-degree turns (0,1,2) to rotate `orientation` toward the bearing
// from `from_loc` to `target_loc`. Returns 0 if orientation unknown or coincident.
static inline int turns_to_face(SharedEnvironment* env, int orientation,
                                int from_loc, int target_loc)
{
    if (orientation < 0 || from_loc == target_loc) return 0;
    const int cols = env->cols;
    int dx = (target_loc % cols) - (from_loc % cols);   // +east
    int dy = (target_loc / cols) - (from_loc / cols);   // +south
    int desired;
    if (std::abs(dx) >= std::abs(dy)) desired = (dx > 0) ? 0 : 2;  // E : W
    else                              desired = (dy > 0) ? 1 : 3;  // S : N
    int diff = std::abs(orientation - desired);
    if (diff > 2) diff = 4 - diff;   // wrap: {0,1,2}
    return diff;
}

// ---- FEATURE 3: kernel local-obstacle (corridor) cost --------------------
// Per-cell FREE-SPACE DENSITY = fraction of free cells in the KxK neighbourhood
// (default 3x3). Cost term penalises low density (tight corridor) at the robot
// cell + the task's first-errand cell: W * ((1-dens_from)+(1-dens_target)).
static inline bool kernel_cost_on()
{
    static int c = (env_override("SCHED_KERNEL_COST") == 1) ? 1 : 0;
    return c != 0;
}
static inline double kernel_cost_w()
{
    static double w = env_double("SCHED_KERNEL_W", 10.0);
    return w;
}
static inline int kernel_size()
{
    static int k = env_int("SCHED_KERNEL_SIZE", 3);
    if (k < 1) k = 1;
    return k;
}

// Lazily-built per-cell free density (built once, first time it is needed and
// only when the kernel feature is ON). Uses a 2D prefix sum so it is O(cells)
// regardless of kernel size -- safe even on iron (3.4M cells).
static std::vector<float> g_free_density;
static void ensure_density(SharedEnvironment* env)
{
    if (!g_free_density.empty()) return;
    const int R = env->rows, C = env->cols;
    const long long N = (long long)R * C;
    // Prefix sum P of freeness: P[(r)*(C+1)+c] = sum of free over rows<r, cols<c.
    std::vector<int> P((long long)(R + 1) * (C + 1), 0);
    auto Pat = [&](int r, int c) -> int& { return P[(long long)r * (C + 1) + c]; };
    for (int r = 0; r < R; ++r)
        for (int c = 0; c < C; ++c) {
            int freev = (env->map[(long long)r * C + c] == 0) ? 1 : 0;
            Pat(r + 1, c + 1) = Pat(r, c + 1) + Pat(r + 1, c) - Pat(r, c) + freev;
        }
    const int rad = (kernel_size() - 1) / 2;
    g_free_density.assign(N, 0.0f);
    for (int r = 0; r < R; ++r)
        for (int c = 0; c < C; ++c) {
            int r0 = std::max(0, r - rad), r1 = std::min(R - 1, r + rad);
            int c0 = std::max(0, c - rad), c1 = std::min(C - 1, c + rad);
            int freec = Pat(r1 + 1, c1 + 1) - Pat(r0, c1 + 1)
                      - Pat(r1 + 1, c0) + Pat(r0, c0);
            int total = (r1 - r0 + 1) * (c1 - c0 + 1);
            g_free_density[(long long)r * C + c] =
                total > 0 ? (float)freec / (float)total : 1.0f;
        }
    if (sched_debug()) {
        // Histogram of free-density over FREE cells (obstacles excluded): proves
        // corridors (low density) are separated from open space (density ~1).
        long long buckets[10] = {0};
        long long nfree = 0;
        for (long long i = 0; i < N; ++i) {
            if (env->map[i] != 0) continue;   // only cells a robot/task can occupy
            ++nfree;
            int b = (int)(g_free_density[i] * 9.999f);
            if (b < 0) b = 0; if (b > 9) b = 9;
            ++buckets[b];
        }
        std::fprintf(stderr, "[kernel] built free-density KxK=%d cells=%lld free=%lld\n",
                     kernel_size(), N, nfree);
        for (int b = 0; b < 10; ++b)
            std::fprintf(stderr, "[kernel] density [%.1f-%.1f): %lld free cells\n",
                         b / 10.0, (b + 1) / 10.0, buckets[b]);
    }
}
static inline float free_density(int loc)
{
    return (loc >= 0 && loc < (int)g_free_density.size()) ? g_free_density[loc] : 1.0f;
}

// ---- FEATURE 1: adaptive metering gate -----------------------------------
// COMPILED DEFAULT-ON (sched_v6): the fixed capacity cap becomes a homeostatic
// controller that tracks task backlog (see current_meter_cap). It only ever
// acts where metering already fires (big, over-saturated maps) and stays inside
// [0.2*K_cap, K_cap], so the worst case is bounded by the proven sched_v4 cap.
// Set SCHED_ADAPTIVE_METER=0 to fall back to exact fixed-cap sched_v4 behaviour.
static inline bool adaptive_meter_on()
{
    static int c = (env_override("SCHED_ADAPTIVE_METER") != 0) ? 1 : 0;
    return c != 0;
}

// Additive assignment-cost penalty (turn + kernel) for putting agent `a`
// (currently at `from_loc`, heading orientation) on `task`. Target for both
// terms is the task's first (next) errand cell. Returns 0 when both features
// are OFF => auction/score costs identical to sched_v4. Added on TOP of the
// pure-distance task_cost in build_graph's candidate edges and in score(), so
// the strict-improvement gate compares seed vs new on the SAME augmented cost.
static inline int extra_cost(SharedEnvironment* env, int a, int from_loc,
                             const Task& task)
{
    const bool tc = turn_cost_on(), kc = kernel_cost_on();
    if (!tc && !kc) return 0;
    int target = task.locations[task.idx_next_loc];   // first (next) errand
    double add = 0.0;
    if (tc) {
        int ori = env->curr_states.at(a).orientation;
        add += turn_cost_w() * (double)turns_to_face(env, ori, from_loc, target);
    }
    if (kc) {
        add += kernel_cost_w() *
               ((1.0 - free_density(from_loc)) + (1.0 - free_density(target)));
    }
    return (int)(add + 0.5);
}

// Capacity cap K for this run: explicit SCHED_GATE_K wins; else CAP_FRAC*cells.
// Scales with the map so a fixed cap can't throttle a huge sparse map (iron)
// below its productive fleet -- the bug that crushed iron on the eval.
static long long gate_cap_value(SharedEnvironment* env)
{
    const char* eg = std::getenv("SCHED_GATE_K");
    if (eg && *eg) { long long g = std::atoll(eg); if (g > 0) return g; }
    const long long cells = env ? (long long)env->cols * env->rows : 0;
    return (long long)(SCHED_GATE_CAP_FRAC * (double)cells + 0.5);
}

// Auto-gate decision, resolved ONCE and cached (map size + team size are fixed
// for a run). SCHED_GATE_OFF=1 hard-disables (pure baseline). Otherwise the fix
// enables iff the map is BIG (cols*rows > SCHED_GATE_CELLS) AND over-saturated
// (num_of_agents > capacity cap). The over-saturation test is what keeps the
// warehouse ON but leaves iron/orz/bos on the pure baseline (a fixed K=3500
// throttled iron's ~10k-agent fleet to 3500 and halved its score on the eval).
bool gate_active(SharedEnvironment* env)
{
    static int cached = [&]() -> int {
        if (env_truthy(std::getenv("SCHED_GATE_OFF"))) {
            std::fprintf(stderr,
                "[autogate] OFF (SCHED_GATE_OFF set) -> pure sched_v2 baseline\n");
            return 0;
        }
        const char* et = std::getenv("SCHED_GATE_CELLS");
        long long thr = (et && *et) ? std::atoll(et) : SCHED_GATE_CELLS_DEFAULT;
        if (thr <= 0) thr = SCHED_GATE_CELLS_DEFAULT;
        const long long cells = env ? (long long)env->cols * env->rows : 0;
        const long long cap   = gate_cap_value(env);
        const int       team  = env ? env->num_of_agents : 0;
        const bool on = cells > thr && (long long)team > cap;
        std::fprintf(stderr,
            "[autogate] %s cells=%lld threshold=%lld teamSize=%d cap=%lld -> fast-seed+metering %s\n",
            on ? "ON " : "OFF", cells, thr, team, cap,
            on ? "AUTO-ENABLED (big + over-saturated)" : "disabled (small or under-saturated)");
        return on ? 1 : 0;
    }();
    return cached != 0;
}

// Fast-seed enabled? Manual SCHED_FAST_SEED env (1/0) wins; else the auto-gate.
// When ON, the greedy seed ranks tasks by a CHEAP O(1) Manhattan distance over
// a coarse spatial grid instead of the exact-BFS DefaultPlanner::get_h, so it
// assigns ~every targeted agent a task WITHOUT timing out on mid-size maps
// (warehouse 140x500 = 70k < 90k cells => get_h is exact lazy-BFS, the
// confirmed bottleneck). The metering cap then trims the active set to K.
bool fast_seed_on(SharedEnvironment* env)
{
    const int ov = env_override("SCHED_FAST_SEED");
    if (ov >= 0) return ov == 1;     // manual override wins
    return gate_active(env);
}

// Metering enabled? Manual METER_ON env (1/0) wins; else the auto-gate.
bool metering_on(SharedEnvironment* env)
{
    const int ov = env_override("METER_ON");
    if (ov >= 0) return ov == 1;     // manual override wins
    return gate_active(env);
}

// Resolve the active-robot cap K for this run (clamped to [0, num_of_agents]).
// Priority: METER_K (explicit absolute) wins; else if the AUTO-GATE enabled the
// fix, K = SCHED_GATE_K (default 3500); else METER_FRAC * teamSize; else frac.
static int meter_cap(SharedEnvironment* env)
{
    static int cached = [&]() -> int {
        const int n = env->num_of_agents;
        const char* ek = std::getenv("METER_K");
        if (ek != nullptr && *ek != '\0') {
            int k = std::atoi(ek);
            if (k > 0) return std::min(k, n);     // manual METER_K wins
        }
        // Auto-gate cap: when the gate enabled metering (compiled default, no
        // METER_K given), cap at SCHED_GATE_K (default 3500), clamped to n.
        if (gate_active(env)) {
            const long long capv = gate_cap_value(env);
            int gk = (int)std::min(capv, (long long)n);
            if (gk <= 0) gk = n;
            std::fprintf(stderr,
                "[metering] ON  cap K=%d of %d agents (capacity cap = 5%% of cells = %lld)\n",
                gk, n, capv);
            return gk;
        }
        const char* ef = std::getenv("METER_FRAC");
        double frac = METER_FRAC_DEFAULT;
        if (ef != nullptr && *ef != '\0') {
            double f = std::atof(ef);
            if (f > 0.0) frac = f;
        }
        int k = (int)(frac * (double)n + 0.5);
        if (k < 0) k = 0;
        if (k > n) k = n;
        std::fprintf(stderr,
            "[metering] ON  cap K=%d of %d agents (METER_K=%s METER_FRAC=%s)\n",
            k, n, ek ? ek : "(unset)", ef ? ef : "(unset)");
        return k;
    }();
    return cached;
}

// Forward decl: full remaining-makespan oracle, defined below with the other
// cost helpers (apply_metering uses it to rank parkable robots by usefulness).
static inline int task_cost(SharedEnvironment* env, int from_loc, const Task& task);

// ---------------------------------------------------------------------
// FEATURE 1: ADAPTIVE QUEUE-DRIVEN METERING (env SCHED_ADAPTIVE_METER=1).
//
// The fixed metering cap K (== meter_cap(): 0.05*cells or METER_K) becomes an
// UPPER BOUND K_cap. The EFFECTIVE cap current_K is driven by task backlog:
//   signal = QUEUE LENGTH = # ready-but-unpicked tasks (task_pool entries with
//            idx_next_loc==0). This is the literal "tasks piling up in the
//            queue" the user asked for, and is independent of the parking
//            decision itself (avoids a self-reinforcing feedback loop).
// Every W steps (SCHED_METER_WINDOW, default 50) we compare the queue to the
// previous window and step current_K with hysteresis (a dead-band):
//   queue rising  -> deploy more  (current_K += step_up)
//   queue falling -> park more    (current_K -= step_down)
//   queue empty   -> extra park nudge (we are comfortably keeping up)
// Asymmetric steps (deploy fast, park slow: step_down = step_up/2, like the
// user's +100/-50) damp oscillation. current_K is clamped to [K_min, K_cap]
// with K_min = SCHED_METER_KMIN (default 0.2*K_cap). Starts at the midpoint so
// it can move both ways. Default OFF => current_meter_cap == fixed meter_cap.
//
// Knobs: SCHED_METER_WINDOW (W=50), SCHED_METER_STEP (step_up frac of K_cap,
// default 0.05), SCHED_METER_KMIN (absolute floor, default 0.2*K_cap).
// ---------------------------------------------------------------------
static int current_meter_cap(SharedEnvironment* env)
{
    const int K_cap = meter_cap(env);
    if (!adaptive_meter_on()) return K_cap;

    static bool init = false;
    static int  K_min = 0, cur_K = 0, step_up = 1, step_down = 1, deadband = 1, W = 50;
    static int  last_win = -1;
    static long long prev_q = -1;
    if (!init) {
        W       = std::max(1, env_int("SCHED_METER_WINDOW", 50));
        double sf = env_double("SCHED_METER_STEP", 0.05);
        step_up   = std::max(1, (int)(sf * (double)K_cap + 0.5));
        step_down = std::max(1, step_up / 2);
        deadband  = std::max(1, (int)(0.02 * (double)K_cap + 0.5));
        K_min     = env_int("SCHED_METER_KMIN", (int)(0.2 * (double)K_cap + 0.5));
        if (K_min < 1) K_min = 1;
        if (K_min > K_cap) K_min = K_cap;
        cur_K = (K_min + K_cap) / 2;             // start at midpoint
        init = true;
    }

    const int win = env->system_timestep / W;
    if (win != last_win) {
        // Queue length = ready, not-yet-picked tasks.
        long long q = 0;
        for (auto& kv : env->task_pool) {
            const Task& tk = kv.second;
            if (tk.idx_next_loc == 0 && !tk.locations.empty()) ++q;
        }
        if (prev_q >= 0) {
            if (q > prev_q + deadband)       cur_K += step_up;    // backlog rising
            else if (q < prev_q - deadband)  cur_K -= step_down;  // backlog falling
            if (q == 0)                      cur_K -= step_down;  // keeping up easily
            if (cur_K < K_min) cur_K = K_min;
            if (cur_K > K_cap) cur_K = K_cap;
        }
        if (sched_debug())
            std::fprintf(stderr,
                "[adaptive] step=%d win=%d queue=%lld prev=%lld K=%d [%d,%d] up=%d down=%d\n",
                env->system_timestep, win, q, prev_q, cur_K, K_min, K_cap,
                step_up, step_down);
        prev_q = q;
        last_win = win;
    }
    return cur_K;
}

// Cheap (Manhattan, O(1), NO BFS) full remaining-makespan, used to RANK parkable
// robots under the fast seed without the get_h BFS the fast seed exists to
// avoid. Ranking by FULL makespan (not just pickup distance) keeps the cap
// favouring SHORT, quick-turnover tasks -- which empirically maximises
// warehouse throughput: pickup-distance-only ranking kept long-delivery tasks,
// which then piled up undelivered and stalled throughput.
static inline int task_cost_cheap(SharedEnvironment* env, int from_loc, const Task& task)
{
    int dist = 0, c = from_loc;
    for (size_t idx = task.idx_next_loc; idx < task.locations.size(); ++idx) {
        dist += DefaultPlanner::manhattanDistance(c, task.locations[idx], env);
        c = task.locations[idx];
    }
    return dist;
}

// Park excess robots: keep tasks assigned to the most-useful K workers, set the
// rest UNASSIGNED (-1). NEVER parks a protected robot:
//   * mid-delivery (idx_next_loc > 0): the validator would force it back anyway,
//     and update_goal_locations reads proposed_schedule BEFORE that validation,
//     so parking it would blank its goal this step -> we must keep it.
//   * imminent-pickup-locked (within lock_r of its first errand): respects the
//     existing c1plus locking; a locked robot stays active.
// Protected robots count toward K. Among the remaining (assigned, unopened,
// unlocked) robots we keep the cheapest `K - protected` by task_cost (== the
// auction's notion of value: closest/most-useful) and park the rest. Because
// the auction re-matches the whole pool every step, parked robots ROTATE
// naturally (re-evaluated each step) rather than being permanently starved.
static void apply_metering(SharedEnvironment* env,
                           std::vector<int>& proposed_schedule, int lock_r)
{
    const int n = (int)proposed_schedule.size();
    const int K = current_meter_cap(env);
    // With the fast seed the schedule assigns ~all agents, so the cap must rank
    // and protect thousands of them. Use the cheap Manhattan cost/lock here too,
    // otherwise apply_metering would re-introduce the exact-BFS get_h bottleneck
    // the fast seed removed and the cap would itself time out / starve.
    const bool cheap = fast_seed_on(env);

    int protectedc = 0;                          // active & un-parkable
    int raw_assigned = 0;                        // DIAG: non-(-1) entries
    int stale_assigned = 0;                      // DIAG: assigned but not in task_pool
    std::vector<std::pair<int, int>> eligible;   // (task_cost, agent) parkable
    eligible.reserve(n);

    for (int a = 0; a < n; ++a) {
        int t = proposed_schedule[a];
        if (t == -1)
            continue;                            // already idle -> not active
        ++raw_assigned;
        if (env->task_pool.find(t) == env->task_pool.end()) ++stale_assigned;
        auto it = env->task_pool.find(t);
        if (it == env->task_pool.end() || it->second.locations.empty())
            continue;                            // malformed -> leave as-is
        const Task& tk = it->second;
        if (tk.idx_next_loc > 0) {               // mid-delivery -> protected
            ++protectedc;
            continue;
        }
        int aloc = env->curr_states.at(a).location;
        // Imminent-pickup lock -> protected. Under the fast seed the original
        // c1plus lock (radius lock_r over EXACT get_h) is replaced by the cheap
        // Manhattan near-pickup guard below; the get_h lock is both too slow
        // (thousands of BFS) and over-protective here (the seed assigns each
        // agent its nearest task, so almost all are within lock_r -> protected
        // ~5918 >> K, cap never bites). Baseline path keeps the original lock.
        if (!cheap && lock_r > 0) {
            int d = DefaultPlanner::get_h(env, aloc, tk.locations[0]);
            if (d <= lock_r) {
                ++protectedc;
                continue;
            }
        }
        // Park ranking by FULL remaining makespan (cheap Manhattan under the fast
        // seed, exact get_h otherwise): keep the budget-cheapest (shortest,
        // quickest-turnover tasks) active and park the rest. Short-task selection
        // is what keeps warehouse throughput high.
        eligible.emplace_back(cheap ? task_cost_cheap(env, aloc, tk)
                                    : task_cost(env, aloc, tk), a);
    }

    int budget = K - protectedc;                 // extra new workers allowed
    if (budget < 0) budget = 0;

    int parked = 0;
    if ((int)eligible.size() > budget) {
        // Keep the `budget` cheapest (most useful) active; park the rest.
        std::nth_element(eligible.begin(), eligible.begin() + budget, eligible.end());
        for (int i = budget; i < (int)eligible.size(); ++i) {
            proposed_schedule[eligible[i].second] = -1;   // park
            ++parked;
        }
    }

    std::fprintf(stderr,
        "[metering] step=%d K=%d raw_assigned=%d stale=%d protected=%d eligible=%d parked=%d working=%d\n",
        env->system_timestep, K, raw_assigned, stale_assigned, protectedc,
        (int)eligible.size(), parked,
        protectedc + (int)eligible.size() - parked);
}

// ---------------------------------------------------------------------
// Cost oracle helpers
// ---------------------------------------------------------------------
// Full remaining-makespan to complete `task` starting from `from_loc`:
// sum of get_h over the task's *unfinished* errands, in order.
static inline int task_cost(SharedEnvironment* env, int from_loc, const Task& task)
{
    int dist = 0;
    int c = from_loc;
    for (size_t idx = task.idx_next_loc; idx < task.locations.size(); ++idx) {
        int loc = task.locations[idx];
        dist += DefaultPlanner::get_h(env, c, loc);
        c = loc;
    }
    return dist;
}

// First (next) errand location of a task -- used for cheap k-NN ranking.
static inline int first_errand(const Task& task)
{
    return task.locations[task.idx_next_loc];
}

// Rebuild the "free == currently unassigned" invariant for the persistent sets
// from the finalized schedule + the authoritative task_pool. Used by C1/C2 only.
static void reconcile_free_sets(SharedEnvironment* env,
                                const std::vector<int>& proposed_schedule)
{
    std::unordered_set<int> assigned;
    for (int a = 0; a < (int)proposed_schedule.size(); ++a) {
        int t = proposed_schedule[a];
        if (t != -1) {
            assigned.insert(t);
            free_agents.erase(a);
        } else {
            free_agents.insert(a);  // unassigned -> reconsider next step
        }
    }
    for (int t : assigned)
        free_tasks.erase(t);
    // Any well-formed, unopened, currently-unassigned task is free again.
    for (auto& kv : env->task_pool) {
        const Task& tk = kv.second;
        if (tk.idx_next_loc == 0 && !tk.locations.empty() &&
            assigned.find(kv.first) == assigned.end())
            free_tasks.insert(kv.first);
    }
}

// ---------------------------------------------------------------------
// Forked default greedy scheduler (mode "default" AND the seed for C1/C2).
// Behaviour is identical to default_planner/scheduler.cpp::schedule_plan
// (for valid tasks; the find()/skip below only differs on malformed or
// already-removed task ids, which never occur in the default path).
// ---------------------------------------------------------------------
static void greedy_seed(int time_limit, std::vector<int>& proposed_schedule,
                        SharedEnvironment* env, std::chrono::steady_clock::time_point endtime)
{
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    int min_task_i, min_task_makespan, dist, c_loc, count;

    std::unordered_set<int>::iterator it = free_agents.begin();
    while (it != free_agents.end()) {
        if (std::chrono::steady_clock::now() > endtime)
            break;
        int i = *it;

        min_task_i = -1;
        min_task_makespan = INT_MAX;
        count = 0;

        for (int t_id : free_tasks) {
            if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime)
                break;
            // find() (not operator[]) so a stale/removed task id can never
            // phantom-insert an empty Task into the shared task_pool. Skip
            // malformed/removed tasks rather than indexing them.
            auto tit = env->task_pool.find(t_id);
            if (tit == env->task_pool.end() || tit->second.locations.empty()) {
                count++;
                continue;
            }
            dist = 0;
            c_loc = env->curr_states.at(i).location;
            for (int loc : tit->second.locations) {
                dist += DefaultPlanner::get_h(env, c_loc, loc);
                c_loc = loc;
            }
            if (dist < min_task_makespan) {
                min_task_i = t_id;
                min_task_makespan = dist;
            }
            count++;
        }

        if (min_task_i != -1) {
            proposed_schedule[i] = min_task_i;
            it = free_agents.erase(it);
            free_tasks.erase(min_task_i);
        } else {
            proposed_schedule[i] = -1;
            ++it;
        }
    }
}

// ---------------------------------------------------------------------
// FAST greedy seed (env SCHED_FAST_SEED=1). Drop-in replacement for
// greedy_seed that trades exact-BFS optimality for COVERAGE + speed:
//   * cheap distance: Manhattan (O(1)) instead of get_h (exact lazy-BFS), and
//   * a coarse spatial grid bucketing each free task by its first-errand cell,
//     so each agent finds a NEAR task by scanning only nearby grid blocks
//     (O(1)-ish) instead of a full O(#free_tasks) linear scan.
// Baseline greedy_seed ranks every (free agent x free task) pair with get_h,
// which on a sub-"large" map (warehouse 70k < 90k cells => exact BFS, NOT
// Manhattan) is so slow it only assigns ~2000 of 6900 agents per step -- the
// rest sit IDLE forever and warehouse throughput is starved. This variant
// gives every targeted free agent *a* task quickly.
//
// It ASSIGNS ALL free agents a nearby task (it does NOT cap at K here). The cap
// is enforced afterwards by apply_metering, which parks the excess down to K.
// Capping in the seed instead was tried and REGRESSED throughput badly: it
// leaves the SAME ~(N-K) agents persistently unassigned (static parked blockers
// that clog corridors), whereas metering re-decides the parked set every step
// so would-be-parked agents keep getting a goal and stay mobile. So: assign all
// here, let metering rotate-park the excess.
// ---------------------------------------------------------------------
static void greedy_seed_fast(std::vector<int>& proposed_schedule,
                             SharedEnvironment* env,
                             std::chrono::steady_clock::time_point endtime)
{
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    const int cols = env->cols;
    const int rows = env->rows;
    const int B    = 8;                               // grid block size (cells)
    const int bcols = (cols + B - 1) / B;
    const int brows = (rows + B - 1) / B;
    const int max_brad = std::max(bcols, brows);

    // Bucket each well-formed free task by the grid block of its first errand.
    // Drop stale/malformed task ids from free_tasks while we are here. Each
    // bucket entry is (first_errand_cell, task_id); a tombstoned (-1) task_id
    // marks one already taken this call.
    std::vector<std::vector<std::pair<int, int>>> grid(bcols * brows);
    for (auto tIt = free_tasks.begin(); tIt != free_tasks.end(); ) {
        auto tit = env->task_pool.find(*tIt);
        if (tit == env->task_pool.end() || tit->second.locations.empty()) {
            tIt = free_tasks.erase(tIt);              // stale/removed task id
            continue;
        }
        const Task& tk = tit->second;
        int cell = tk.locations[tk.idx_next_loc];     // first (next) errand
        int bx = (cell % cols) / B;
        int by = (cell / cols) / B;
        grid[by * bcols + bx].emplace_back(cell, *tIt);
        ++tIt;
    }

    int processed = 0;
    std::unordered_set<int>::iterator it = free_agents.begin();
    while (it != free_agents.end()) {
        // Infrequent clock guard (safety only; this path is designed to finish
        // well within budget even for all agents).
        if ((processed++ & 1023) == 0 &&
            std::chrono::steady_clock::now() > endtime)
            break;

        int i    = *it;
        int aloc = env->curr_states.at(i).location;
        int acol = aloc % cols, arow = aloc / cols;
        int abx  = acol / B,    aby  = arow / B;

        int best_task = -1, best_d = INT_MAX, best_bidx = -1, best_pos = -1;
        int first_hit_ring = -1;

        // Scan the cheapest non-empty Manhattan/block ring, plus ONE extra ring
        // (a closer task can sit one block further out because blocks are
        // square), then stop. Picks an approximately-nearest free task.
        auto scan_block = [&](int bx, int by) {
            if (bx < 0 || bx >= bcols || by < 0 || by >= brows) return;
            int bidx = by * bcols + bx;
            std::vector<std::pair<int, int>>& bucket = grid[bidx];
            for (int p = 0; p < (int)bucket.size(); ++p) {
                int tid = bucket[p].second;
                if (tid < 0) continue;                // tombstoned (taken)
                int cell = bucket[p].first;
                int d = std::abs((cell % cols) - acol) +
                        std::abs((cell / cols) - arow);
                if (d < best_d) {
                    best_d = d; best_task = tid; best_bidx = bidx; best_pos = p;
                }
            }
        };

        for (int r = 0; r <= max_brad; ++r) {
            if (r == 0) {
                scan_block(abx, aby);
            } else {
                for (int bx = abx - r; bx <= abx + r; ++bx) {
                    scan_block(bx, aby - r);
                    scan_block(bx, aby + r);
                }
                for (int by = aby - r + 1; by <= aby + r - 1; ++by) {
                    scan_block(abx - r, by);
                    scan_block(abx + r, by);
                }
            }
            if (best_task != -1) {
                if (first_hit_ring == -1) first_hit_ring = r;  // scan one more ring
                else break;                                    // scanned hit + extra
            }
        }

        if (best_task != -1) {
            proposed_schedule[i] = best_task;
            grid[best_bidx][best_pos].second = -1;    // tombstone so others skip
            free_tasks.erase(best_task);
            it = free_agents.erase(it);
        } else {
            proposed_schedule[i] = -1;                // no free task left
            ++it;
        }
    }
}

// ---------------------------------------------------------------------
// Reassignable pool + sparse candidate graph (shared by C1 and C2).
// ---------------------------------------------------------------------
struct ReoptGraph {
    std::vector<int> agents;                 // reassignable agent ids
    std::vector<int> tasks;                   // reassignable (unopened) task ids
    // Pointers into env->task_pool, parallel to `tasks`. Lets every consumer
    // dereference a task by its LOCAL index without ever touching the mutating
    // task_pool::operator[] (which would phantom-insert empty Tasks).
    std::vector<const Task*> task_ptr;
    std::unordered_map<int, int> task_index;  // task_id -> index into `tasks`
    // Per agent: sorted (ascending cost) candidate edges as (cost, task_local_index).
    std::vector<std::vector<std::pair<int, int>>> cand;
    std::vector<int> seed_task;               // seed task id per agent (-1 if none)
    bool timed_out = false;
};

// A reassignable agent is one NOT locked to an opened task: either it has no
// task (-1) or its current task is still unopened (idx_next_loc == 0).
// A reassignable task is any task whose idx_next_loc == 0.
static bool build_graph(SharedEnvironment* env, const std::vector<int>& seed,
                        std::chrono::steady_clock::time_point endtime, ReoptGraph& g,
                        int lock_r)
{
    const int n = (int)seed.size();
    for (int a = 0; a < n; ++a) {
        int t = seed[a];
        if (t == -1) {
            g.agents.push_back(a);
        } else {
            auto it = env->task_pool.find(t);
            if (it != env->task_pool.end() && it->second.idx_next_loc == 0) {
                // #2 Imminent-pickup locking: if the agent is within lock_r of
                // its seed task's first errand it is about to OPEN that task;
                // keep it committed (do not pool it) so we don't trip the
                // about-to-open validator race or discard near-done travel.
                // lock_r == 0 => locking disabled => identical to c1.
                if (lock_r > 0 && !it->second.locations.empty()) {
                    int aloc = env->curr_states.at(a).location;
                    int d = DefaultPlanner::get_h(env, aloc, it->second.locations[0]);
                    if (d <= lock_r)
                        continue;  // locked -> leave exactly as seeded
                }
                g.agents.push_back(a);  // assigned but unopened -> still movable
            }
            // else: locked to an opened task -> leave it exactly as seeded.
        }
    }
    for (auto& kv : env->task_pool) {
        // Reassignable == unopened. Also require a well-formed task: a non-empty
        // errand list with idx_next_loc in range. This is the ROOT guard that
        // keeps any malformed/empty task out of the graph, so first_errand()
        // can never index out of bounds.
        const Task& tk = kv.second;
        if (tk.idx_next_loc == 0 &&
            !tk.locations.empty() &&
            tk.idx_next_loc < (int)tk.locations.size()) {
            g.task_index[kv.first] = (int)g.tasks.size();
            g.tasks.push_back(kv.first);
            g.task_ptr.push_back(&tk);
        }
    }
    if (g.agents.empty() || g.tasks.empty())
        return false;

    g.cand.assign(g.agents.size(), {});
    g.seed_task.assign(g.agents.size(), -1);

    long long evals = 0;
    // Temp buffer of (first-errand dist, task_local_index) for k-NN selection.
    std::vector<std::pair<int, int>> scratch;
    scratch.reserve(g.tasks.size());

    for (size_t ai = 0; ai < g.agents.size(); ++ai) {
        int a = g.agents[ai];
        int aloc = env->curr_states.at(a).location;
        int seed_t = seed[a];
        g.seed_task[ai] = seed_t;

        scratch.clear();
        for (size_t ti = 0; ti < g.tasks.size(); ++ti) {
            if ((++evals % CLOCK_EVERY) == 0 &&
                std::chrono::steady_clock::now() > endtime) {
                g.timed_out = true;
                return false;
            }
            const Task& tk = *g.task_ptr[ti];
            int d = DefaultPlanner::get_h(env, aloc, first_errand(tk));
            scratch.emplace_back(d, (int)ti);
        }
        // Keep the KNN nearest by first-errand distance.
        int keep = std::min<int>(KNN, (int)scratch.size());
        std::partial_sort(scratch.begin(), scratch.begin() + keep, scratch.end());

        // Build full-makespan candidate edges for the kept tasks; always
        // include the seed task so the seed matching is reproducible
        // (=> coverage_new >= coverage_seed is always attainable).
        bool seed_in = false;
        g.cand[ai].reserve(keep + 1);
        for (int j = 0; j < keep; ++j) {
            int ti = scratch[j].second;
            int t_id = g.tasks[ti];
            int c = task_cost(env, aloc, *g.task_ptr[ti])
                  + extra_cost(env, a, aloc, *g.task_ptr[ti]);
            g.cand[ai].emplace_back(c, ti);
            if (t_id == seed_t) seed_in = true;
        }
        if (seed_t != -1 && !seed_in) {
            auto it = g.task_index.find(seed_t);
            if (it != g.task_index.end()) {
                int c = task_cost(env, aloc, *g.task_ptr[it->second])
                      + extra_cost(env, a, aloc, *g.task_ptr[it->second]);
                g.cand[ai].emplace_back(c, it->second);
            }
        }
        std::sort(g.cand[ai].begin(), g.cand[ai].end());

        // One-shot mechanism trace for FEATURES 2/3: for the first few pool
        // agents dump pure distance cost vs turn/kernel penalties per candidate.
        if (sched_debug() && (turn_cost_on() || kernel_cost_on())) {
            static int dumped = 0;
            if (dumped < 4 && !g.cand[ai].empty()) {
                ++dumped;
                int ori = env->curr_states.at(a).orientation;
                std::fprintf(stderr,
                    "[costdump] agent=%d aloc=%d ori=%d  (0=E,1=S,2=W,3=N)\n",
                    a, aloc, ori);
                for (int j = 0; j < std::min<int>(3, (int)g.cand[ai].size()); ++j) {
                    int ti = g.cand[ai][j].second;
                    const Task& tk = *g.task_ptr[ti];
                    int tgt  = tk.locations[tk.idx_next_loc];
                    int pure = task_cost(env, aloc, tk);
                    int turns = turns_to_face(env, ori, aloc, tgt);
                    int tpen = turn_cost_on() ? (int)(turn_cost_w() * turns + 0.5) : 0;
                    int kpen = kernel_cost_on()
                        ? (int)(kernel_cost_w() *
                            ((1.0 - free_density(aloc)) + (1.0 - free_density(tgt))) + 0.5)
                        : 0;
                    std::fprintf(stderr,
                        "   task=%d tgt=%d pure=%d turns=%d turn_pen=%d kernel_pen=%d "
                        "(dens_from=%.2f dens_tgt=%.2f) total=%d\n",
                        g.tasks[ti], tgt, pure, turns, tpen, kpen,
                        free_density(aloc), free_density(tgt), g.cand[ai][j].first);
                }
            }
        }

        if ((evals % CLOCK_EVERY) == 0 &&
            std::chrono::steady_clock::now() > endtime) {
            g.timed_out = true;
            return false;
        }
    }
    return true;
}

// Lexicographic score of an assignment over the pool: coverage dominates,
// then lower total makespan is better. Larger is better.
// `local_assign[ai]` is a LOCAL task index into g.tasks/g.task_ptr (-1 == none) --
// NOT a task_id. It is resolved through g.task_ptr, never task_pool::operator[].
static long long score(const ReoptGraph& g, const std::vector<int>& local_assign,
                       SharedEnvironment* env)
{
    long long cover = 0, cost = 0;
    for (size_t ai = 0; ai < g.agents.size(); ++ai) {
        int li = local_assign[ai];
        if (li == -1) continue;
        ++cover;
        int a = g.agents[ai];
        int aloc = env->curr_states.at(a).location;
        cost += task_cost(env, aloc, *g.task_ptr[li])
              + extra_cost(env, a, aloc, *g.task_ptr[li]);
    }
    return cover * COVER_W - cost;
}

// Apply a pool assignment (local task indices, -1 == none) into the full
// proposed_schedule for the pool agents only.
static void apply(const ReoptGraph& g, const std::vector<int>& local_assign,
                  std::vector<int>& proposed_schedule)
{
    for (size_t ai = 0; ai < g.agents.size(); ++ai) {
        int li = local_assign[ai];
        proposed_schedule[g.agents[ai]] = (li == -1) ? -1 : g.tasks[li];
    }
}

// ---------------------------------------------------------------------
// C2 -- Regret-k anytime insertion (lazy max-regret heap).
// Returns local assignment (task local index per pool agent, -1 if none).
// ---------------------------------------------------------------------
static std::vector<int> solve_regret(const ReoptGraph& g, SharedEnvironment* env,
                                     std::chrono::steady_clock::time_point endtime,
                                     bool& ok)
{
    ok = false;
    const int A = (int)g.agents.size();
    const int T = (int)g.tasks.size();
    std::vector<int> assign(A, -1);
    std::vector<char> taken(T, 0);

    // Find an agent's best/2nd-best *available* candidate.
    // Returns regret (cost2 - cost1, or a large value if only one available),
    // and sets best_cost / best_task_local. regret = -1 => no available task.
    auto eval_agent = [&](int ai, long long& regret, int& best_task_local) {
        int c1 = INT_MAX, c2 = INT_MAX, t1 = -1;
        for (auto& e : g.cand[ai]) {            // sorted ascending by cost
            if (taken[e.second]) continue;
            if (t1 == -1) { c1 = e.first; t1 = e.second; }
            else { c2 = e.first; break; }       // second available -> done
        }
        best_task_local = t1;
        if (t1 == -1) { regret = -1; return; }
        regret = (c2 == INT_MAX) ? COVER_W : (long long)(c2 - c1);
    };

    // Max-heap by regret; lazy: re-evaluate on pop, re-push if stale.
    typedef std::pair<long long, int> HItem;   // (regret, agent_local)
    std::priority_queue<HItem> pq;
    long long reg; int bt;
    long long evals = 0;
    for (int ai = 0; ai < A; ++ai) {
        eval_agent(ai, reg, bt);
        if (bt != -1) pq.push({reg, ai});
    }

    while (!pq.empty()) {
        if ((++evals % CLOCK_EVERY) == 0 &&
            std::chrono::steady_clock::now() > endtime)
            return assign;  // ok stays false -> caller discards, keeps seed
        HItem top = pq.top();
        pq.pop();
        int ai = top.second;
        if (assign[ai] != -1) continue;          // already placed
        eval_agent(ai, reg, bt);
        if (bt == -1) continue;                  // nothing left for this agent
        if (reg != top.first) {                  // stale -> re-push fresh
            pq.push({reg, ai});
            continue;
        }
        // Commit: assign agent ai to its best available task.
        assign[ai] = bt;
        taken[bt] = 1;
    }
    ok = true;
    return assign;
}

// ---------------------------------------------------------------------
// C1 -- Bounded global re-matching via a sparse auction (Bertsekas).
// Maximizes benefit = -cost on the k-NN candidate graph.
// ---------------------------------------------------------------------
static std::vector<int> solve_auction(const ReoptGraph& g, SharedEnvironment* env,
                                      std::chrono::steady_clock::time_point endtime,
                                      bool& ok, long long incumbency)
{
    ok = false;
    const int A = (int)g.agents.size();
    const int T = (int)g.tasks.size();
    std::vector<long long> price(T, 0);
    std::vector<int> owner(T, -1);    // task -> agent_local
    std::vector<int> assign(A, -1);   // agent_local -> task_local

    std::queue<int> unassigned;
    for (int ai = 0; ai < A; ++ai)
        if (!g.cand[ai].empty()) unassigned.push(ai);

    // Bound the number of bids; clock is the hard stop, this guards livelock.
    long long max_iters = (long long)(A + 1) * 64 + 1024;
    long long iters = 0;

    while (!unassigned.empty()) {
        if ((++iters) > max_iters) return assign;          // ok=false -> keep seed
        if ((iters % CLOCK_EVERY) == 0 &&
            std::chrono::steady_clock::now() > endtime)
            return assign;                                  // ok=false -> keep seed

        int ai = unassigned.front();
        unassigned.pop();

        // Best and second-best net value (benefit - price) over candidates.
        // #1 Incumbency bonus: an agent's OWN seed edge gets a sticky net-value
        // bonus, so it wins ties / near-ties and is only out-bid when a rival
        // beats it by more than `incumbency`. The bonus is INVISIBLE to score()
        // (which still uses pure task_cost), so the strict-improvement gate is
        // unchanged and can't-regress holds. incumbency == 0 => identical to c1.
        long long seed_t = g.seed_task[ai];
        long long v1 = LLONG_MIN, v2 = LLONG_MIN;
        int t1 = -1;
        for (auto& e : g.cand[ai]) {
            long long v = (long long)(-e.first) - price[e.second];
            if (incumbency != 0 && (long long)g.tasks[e.second] == seed_t)
                v += incumbency;
            if (v > v1) { v2 = v1; v1 = v; t1 = e.second; }
            else if (v > v2) { v2 = v; }
        }
        if (t1 == -1) continue;  // no candidate (shouldn't happen, guarded above)

        long long gap = (v2 == LLONG_MIN) ? (long long)AUCTION_EPS
                                          : (v1 - v2) + AUCTION_EPS;
        price[t1] += gap;

        if (owner[t1] != -1) {            // displace previous owner
            int prev = owner[t1];
            assign[prev] = -1;
            unassigned.push(prev);
        }
        owner[t1] = ai;
        assign[ai] = t1;
    }
    ok = true;
    return assign;
}

// ---------------------------------------------------------------------
// Public entry points
// ---------------------------------------------------------------------
void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    (void)preprocess_time_limit;
    (void)env;
    mt.seed(0);
    free_agents.clear();
    free_tasks.clear();
}

void schedule_plan(int time_limit, std::vector<int>& proposed_schedule,
                   SharedEnvironment* env)
{
    using clock = std::chrono::steady_clock;
    clock::time_point endtime = clock::now() + std::chrono::milliseconds(time_limit);

    SchedMode mode = active_mode();

    // FEATURE 3: build the per-cell free-density table once (only when the
    // kernel feature is enabled; no-op / no memory otherwise).
    if (kernel_cost_on())
        ensure_density(env);

    // Step 1: forked default greedy -> the seed (and the whole answer for
    // MODE_DEFAULT). This mutates the persistent free sets exactly as the
    // start-kit scheduler does. SCHED_FAST_SEED swaps in the cheap-distance /
    // spatial-grid seed that assigns ~all targeted agents without timing out;
    // OFF keeps the exact-BFS baseline (byte-identical to sched_v2).
    if (fast_seed_on(env))
        greedy_seed_fast(proposed_schedule, env, endtime);
    else
        greedy_seed(time_limit, proposed_schedule, env, endtime);

    if (mode == MODE_DEFAULT) {
        // Metering (if on) still applies on top of the plain greedy schedule.
        // lock_r is 0 in default mode (imminent-pickup locking is c1plus-only),
        // so only mid-delivery robots are protected from parking.
        if (metering_on(env)) {
            apply_metering(env, proposed_schedule, /*lock_r=*/0);
            reconcile_free_sets(env, proposed_schedule);
        }
        return;
    }

    // C1PLUS knobs (0 for every other mode => exact c1/c2 behaviour). Resolved
    // up front so the metering finalizer below always has the correct lock_r.
    int             lock_r     = lock_radius();
    const long long incumbency = incumbency_bonus();

    // FIX 1 (Pareto-safety): disable locking on small/tight maps where
    // committing an agent onto its pickup blocks narrow passages -> deadlock
    // (maze-32-32-2 = 1024 cells regressed -5.24%). lock_r -> 0 => exact c1.
    if (lock_r > 0 &&
        (long long)env->cols * env->rows < lock_min_cells())
        lock_r = 0;

    // Metering finalizer: at EVERY early exit that keeps the current
    // (greedy/auction) result, park the excess and reconcile the free sets.
    // With many agents the auction / build_graph frequently times out, so
    // metering MUST run on these paths too -- not only on the success path.
    // METER_OFF => no-op => byte-identical to sched_v2 (the original early
    // returns did not reconcile, and they still won't when metering is off).
    auto meter_and_reconcile = [&]() {
        if (metering_on(env)) {
            apply_metering(env, proposed_schedule, lock_r);
            reconcile_free_sets(env, proposed_schedule);
        }
    };

    // Step 2: re-optimize the unopened-task / unlocked-agent pool, seeded
    // from the greedy result. Never regress: accept only strict improvement.
    if (clock::now() > endtime) {
        meter_and_reconcile();
        return;  // no budget left -> keep seed
    }

    std::vector<int> seed = proposed_schedule;  // immutable reference seed

    ReoptGraph g;
    if (!build_graph(env, seed, endtime, g, lock_r)) {
        meter_and_reconcile();
        return;  // empty pool or timed out -> keep seed
    }

    bool ok = false;
    std::vector<int> local;
    if (mode == MODE_C2)
        local = solve_regret(g, env, endtime, ok);
    else  // MODE_C1 / MODE_C1PLUS (auction; incumbency==0 for plain c1)
        local = solve_auction(g, env, endtime, ok, incumbency);

    if (!ok) {
        meter_and_reconcile();
        return;  // solver bailed (timeout / iter cap) -> keep seed
    }

    // Build the seed's local assignment to score it on identical footing.
    std::vector<int> seed_local(g.agents.size(), -1);
    for (size_t ai = 0; ai < g.agents.size(); ++ai) {
        int st = g.seed_task[ai];
        if (st == -1) continue;
        auto it = g.task_index.find(st);
        if (it != g.task_index.end()) seed_local[ai] = it->second;
    }

    long long s_seed = score(g, seed_local, env);
    long long s_new  = score(g, local, env);

    // Strict-improvement gate with hysteresis:
    //   accept iff coverage strictly increases, OR coverage ties and the
    //   makespan saving exceeds HYST. Equivalent to s_new > s_seed + HYST
    //   given COVER_W >> any plausible makespan.
    if (s_new > s_seed + HYST)
        apply(g, local, proposed_schedule);
    // else: leave proposed_schedule == seed (== default). Can't regress.

    // Agent metering (env-gated): cap active workers at K, park the excess by
    // leaving them unassigned. Off => no change => byte-identical to sched_v2.
    // Done AFTER the strict-improvement gate so we trim the FINAL accepted
    // schedule, and BEFORE reconcile so the persistent free sets pick up the
    // parked robots (and their freed tasks) for the next step's re-auction.
    if (metering_on(env))
        apply_metering(env, proposed_schedule, lock_r);

    // Reconcile the persistent free sets with the finalized assignment.
    // The re-optimizer can assign tasks the greedy left free (which greedy
    // would otherwise never remove from free_tasks) and can free agents that
    // are no longer "new free". Without this, free_tasks/free_agents drift out
    // of the "free == currently unassigned" invariant, accumulating ids that
    // later get completed/removed -> stale. Rebuilding the invariant here (C1/C2
    // only; the default path returned above and is untouched) keeps the next
    // step's greedy seed correct and prevents any stale-id growth.
    reconcile_free_sets(env, proposed_schedule);
}

}  // namespace MyScheduler
