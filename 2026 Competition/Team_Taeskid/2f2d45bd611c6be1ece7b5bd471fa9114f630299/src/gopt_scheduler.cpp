#include <cstdio>
#include "gopt_scheduler.hpp"

#include "heuristics.h"   // DefaultPlanner::get_h (shortest-path heuristic, reused)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <queue>
#include <random>
#include <tuple>
#include <unordered_set>
#include <vector>

#ifdef LORR_USE_TORCH
#include <torch/script.h>
#endif

namespace GOpt {

using Clock = std::chrono::steady_clock;

// ---- persistent free sets across calls (like the default scheduler) ----
static std::unordered_set<int> g_free_agents;
static std::unordered_set<int> g_free_tasks;

// ---- config from env ----
static int    cfgK()        { const char* s = std::getenv("LORR_GOPTK");    return s ? std::atoi(s) : 8; }
static double cfgConglam()  { const char* s = std::getenv("LORR_CONGLAM");  return s ? std::atof(s) : 0.5; }

// ---- RL per-zone attraction weights (mode gopt_rlw). File LORR_ZONE_W = Z*Z float32.
// The trainer (ES/PPO) writes this vector; the scheduler subtracts learn_gain*w[zone]
// from assignment cost, steering free robots toward high-weight zones. Loaded once. ----
static bool g_w_loaded = false;
static int g_w_zones = 0;
static std::vector<float> g_zone_w;
static void load_zone_w(SharedEnvironment* env) {
    g_w_loaded = true;
    const char* p = std::getenv("LORR_ZONE_W");
    std::string path = p ? std::string(p) : (env->file_storage_path.empty() ? std::string()
                                             : env->file_storage_path + "/zone_w.bin");
    if (path.empty()) return;
    std::ifstream f(path, std::ios::binary);
    if (!f) return;
    f.seekg(0, std::ios::end); std::streamoff n = f.tellg(); f.seekg(0);
    size_t cnt = (size_t)n / sizeof(float);
    g_zone_w.resize(cnt); f.read(reinterpret_cast<char*>(g_zone_w.data()), cnt * sizeof(float));
    int z = 1; while (z * z < (int)cnt) z++;
    if (z * z == (int)cnt) g_w_zones = z;
}
static int    cfgZones()    { const char* s = std::getenv("LORR_ZONES");    return s ? std::atoi(s) : 8; }
// Default (no LORR_SCHED set, i.e. the competition submission) is gopt_guided: the
// regret-guided LNS, which is the proven best on every competition instance (all are
// low/moderate occupancy). gopt_auto/gopt_leash (occupancy-triggered greedy) only help
// in the high-density regime the competition does not test, and add threshold risk on
// tight maps -- they remain available as opt-in LORR_SCHED modes but are NOT the default.
static std::string cfgMode(){ const char* s = std::getenv("LORR_SCHED");    return s ? std::string(s) : std::string("gopt_guided"); }

// ---- Learned destroy policy (mode gopt_guided_rl). A small SHARED per-zone MLP scores
// each zone from its local state features (agent occupancy, free-robot frac, free-task
// frac, mean assignment regret) -> a priority that MODULATES the guided-LNS destroy
// selection. The same ~49 weights apply to every zone, so the policy is state-conditioned,
// tiny enough for evolution-strategies training, and independent of map size / zone count.
// Trained on THROUGHPUT reward (train_rl_destroy.py). net==0 reduces exactly to the
// hand-tuned guided heuristic, so gopt_guided is the honest no-learning baseline. ----
static const int GNET_IN = 5, GNET_H = 8;   // fixed arch: 5 -> 8 (tanh) -> 1
                                            // features: [agent_occ, free_robot, free_task,
                                            // supply-demand imbalance, demand-TREND(EMA)]
static bool g_gnet_loaded = false;
static std::vector<float> g_gnet;            // [W1(H*IN), b1(H), W2(H), b2(1)]
static void load_guided_net() {
    g_gnet_loaded = true;
    const char* p = std::getenv("LORR_GUIDED_NET");
    if (!p) return;
    std::ifstream f(p, std::ios::binary);
    if (!f) return;
    f.seekg(0, std::ios::end); std::streamoff n = f.tellg(); f.seekg(0);
    size_t cnt = (size_t)n / sizeof(float);
    g_gnet.resize(cnt); f.read(reinterpret_cast<char*>(g_gnet.data()), cnt * sizeof(float));
}
static float gnet_forward(const float* x) {
    const size_t need = (size_t)GNET_H * GNET_IN + GNET_H + GNET_H + 1;
    if (g_gnet.size() < need) return 0.f;
    const float* W1 = g_gnet.data();
    const float* b1 = W1 + GNET_H * GNET_IN;
    const float* W2 = b1 + GNET_H;
    const float  b2 = *(W2 + GNET_H);
    float out = b2;
    for (int j = 0; j < GNET_H; j++) {
        float a = b1[j];
        for (int k = 0; k < GNET_IN; k++) a += W1[j * GNET_IN + k] * x[k];
        a = std::tanh(a);
        out += W2[j] * a;
    }
    return out;   // unbounded; used as exp(out) multiplier on regret in the destroy step
}

// ---- learned future-demand model (linear). File format (train_zone.py):
//      int32 Z, then W (D x 2D row-major float32), then b (D float32), D = Z*Z.
//      Predicts next-horizon per-zone task fraction from current (agent_frac,task_frac).
//      At inference we compute predicted demand per zone and SUBTRACT a scaled version
//      from the assignment cost, steering free agents toward zones where work is about
//      to appear (GRAND-style learned rebalancing). ----
static bool   g_learn_loaded = false;
static int    g_learn_zones = 0;          // Z
static std::vector<float> g_W;            // D x 2D
static std::vector<float> g_b;            // D

static void load_learn(SharedEnvironment* env) {
    g_learn_loaded = true;
    const char* p = std::getenv("LORR_ZONE_MODEL");
    std::string path = p ? std::string(p) : (env->file_storage_path.empty() ? std::string()
                                             : env->file_storage_path + "/zone_lin.bin");
    if (path.empty()) return;
    std::ifstream f(path, std::ios::binary);
    if (!f) return;
    int32_t Z = 0;
    f.read(reinterpret_cast<char*>(&Z), sizeof(int32_t));
    if (!f || Z <= 0 || Z > 64) return;
    int D = Z * Z;
    g_W.resize((size_t)D * 2 * D);
    g_b.resize(D);
    f.read(reinterpret_cast<char*>(g_W.data()), g_W.size() * sizeof(float));
    f.read(reinterpret_cast<char*>(g_b.data()), g_b.size() * sizeof(float));
    if (f.gcount() == (std::streamsize)(g_b.size() * sizeof(float)) || f) g_learn_zones = Z;
}

// predicted per-zone future task fraction from current densities (returns size D).
static std::vector<float> predict_demand(const std::vector<int>& adens,
                                         const std::vector<int>& tdens, int Z) {
    int D = Z * Z;
    std::vector<float> pred(D, 0.f);
    if (g_learn_zones != Z || (int)g_b.size() != D) return pred;
    int asum = 0, tsum = 0;
    for (int v : adens) asum += v;
    for (int v : tdens) tsum += v;
    std::vector<float> x(2 * D);
    for (int i = 0; i < D; i++) x[i]     = asum ? (float)adens[i] / asum : 0.f;
    for (int i = 0; i < D; i++) x[D + i] = tsum ? (float)tdens[i] / tsum : 0.f;
    for (int o = 0; o < D; o++) {
        float s = g_b[o];
        const float* w = &g_W[(size_t)o * 2 * D];
        for (int k = 0; k < 2 * D; k++) s += w[k] * x[k];
        pred[o] = s;
    }
    return pred;
}

static inline int zone_of(int loc, int cols, int rows, int Z) {
    int r = loc / cols, c = loc % cols;
    int zr = std::min(Z - 1, r * Z / std::max(1, rows));
    int zc = std::min(Z - 1, c * Z / std::max(1, cols));
    return zr * Z + zc;
}

// ---- optional training-data logging (env LORR_ZONE_LOG = path) ----
// Each call appends: timestep, per-zone agent_density (Z*Z), per-zone free-task
// density (Z*Z). A post-processor pairs these with the per-zone task-completion
// counts that follow, to train a model predicting each zone's near-future value.
static std::ofstream* g_log = nullptr;
static bool g_log_init = false;

static void maybe_log(SharedEnvironment* env, int Z) {
    if (!g_log_init) {
        g_log_init = true;
        const char* p = std::getenv("LORR_ZONE_LOG");
        if (p) g_log = new std::ofstream(p, std::ios::app);
    }
    if (!g_log || !g_log->good()) return;
    std::vector<int> adens(Z * Z, 0), tdens(Z * Z, 0);
    for (int i = 0; i < env->num_of_agents; i++)
        adens[zone_of(env->curr_states[i].location, env->cols, env->rows, Z)]++;
    for (auto& kv : env->task_pool) {
        const Task& t = kv.second;
        if (t.idx_next_loc < (int)t.locations.size())
            tdens[zone_of(t.locations[t.idx_next_loc], env->cols, env->rows, Z)]++;
    }
    (*g_log) << env->curr_timestep;
    for (int v : adens) (*g_log) << ',' << v;
    for (int v : tdens) (*g_log) << ',' << v;
    (*g_log) << '\n';
    g_log->flush();
}

// ---- libtorch MLP future-demand model (mode gopt_mlp). TorchScript: (1,2D)->(1,D),
//      already normalized to a per-zone future task fraction. Loaded once; CPU. ----
#ifdef LORR_USE_TORCH
static bool g_ts_loaded = false;
static bool g_ts_ok = false;
static torch::jit::script::Module g_ts;

static void load_ts(SharedEnvironment* env) {
    g_ts_loaded = true;
    const char* p = std::getenv("LORR_ZONE_TS");
    std::string path = p ? std::string(p) : (env->file_storage_path.empty() ? std::string()
                                             : env->file_storage_path + "/zone_mlp.ts");
    if (path.empty()) return;
    try {
        g_ts = torch::jit::load(path);
        g_ts.eval();
        g_ts_ok = true;
    } catch (const std::exception& e) {
        g_ts_ok = false;
    }
}

static std::vector<float> predict_ts(const std::vector<int>& adens,
                                     const std::vector<int>& tdens, int Z) {
    int D = Z * Z;
    std::vector<float> pred(D, 0.f);
    if (!g_ts_ok) return pred;
    int asum = 0, tsum = 0;
    for (int v : adens) asum += v;
    for (int v : tdens) tsum += v;
    std::vector<float> x(2 * D);
    for (int i = 0; i < D; i++) x[i]     = asum ? (float)adens[i] / asum : 0.f;
    for (int i = 0; i < D; i++) x[D + i] = tsum ? (float)tdens[i] / tsum : 0.f;
    torch::NoGradGuard ng;
    auto inp = torch::from_blob(x.data(), {1, 2 * D}, torch::kFloat32).clone();
    auto out = g_ts.forward({inp}).toTensor().contiguous();
    const float* o = out.data_ptr<float>();
    for (int i = 0; i < D; i++) pred[i] = o[i];
    return pred;
}
#endif

// ---- rectangular Hungarian (Jonker-Volgenant style, O(N^3)). Minimizes total cost.
// a: rows x cols (row-major), pads to square with 0-cost dummies internally.
// Returns assign_row[i] = col j (or -1). Costs are int64 to avoid overflow. ----
static void hungarian(const std::vector<std::vector<int64_t>>& a,
                      int n, int m, std::vector<int>& assign_row) {
    const int N = std::max(n, m);
    const int64_t INF = std::numeric_limits<int64_t>::max() / 4;
    std::vector<int64_t> u(N + 1, 0), v(N + 1, 0);
    std::vector<int> p(N + 1, 0), way(N + 1, 0);
    for (int i = 1; i <= N; i++) {
        p[0] = i;
        int j0 = 0;
        std::vector<int64_t> minv(N + 1, INF);
        std::vector<char> used(N + 1, false);
        do {
            used[j0] = true;
            int i0 = p[j0], j1 = -1;
            int64_t delta = INF;
            for (int j = 1; j <= N; j++) if (!used[j]) {
                int64_t aij = (i0 - 1 < n && j - 1 < m) ? a[i0 - 1][j - 1] : 0;
                int64_t cur = aij - u[i0] - v[j];
                if (cur < minv[j]) { minv[j] = cur; way[j] = j0; }
                if (minv[j] < delta) { delta = minv[j]; j1 = j; }
            }
            for (int j = 0; j <= N; j++) {
                if (used[j]) { u[p[j]] += delta; v[j] -= delta; }
                else minv[j] -= delta;
            }
            j0 = j1;
        } while (p[j0] != 0);
        do { int j1 = way[j0]; p[j0] = p[j1]; j0 = j1; } while (j0);
    }
    assign_row.assign(n, -1);
    for (int j = 1; j <= N; j++) {
        int i = p[j];
        if (i >= 1 && i <= n && j >= 1 && j <= m) assign_row[i - 1] = j - 1;
    }
}

// ---- ALT (A*-with-landmarks) distance oracle for the SCHEDULER. SCHEDULING-TRACK LEGAL:
// the planner is untouched; this only changes the distances WE use to score assignments.
// Motivation: on large maps (rows*cols > 90000: orz900d, iron scene_mp) DefaultPlanner::get_h
// returns MANHATTAN distance, which ignores walls and is badly wrong on obstacle-heavy maps,
// so our sota_dist mis-ranks tasks on exactly the two domains we lose on. ALT precomputes true
// obstacle-aware grid distances from K landmarks (BFS, once), then h(a,b)=max_L|d[L][a]-d[L][b]|
// -- a tight admissible lower bound, O(K)/query, far closer to the real shortest path than
// Manhattan. Memory: K*cells*4B (orz ~31MB, iron ~110MB at K=8) -- user authorised "huge memory".
// Small maps keep the EXACT get_h (cached BFS) -- ALT is only a lower bound, no reason to use it
// where an exact table already exists. LORR_ALT_K overrides K; LORR_ALT_K=0 disables (-> Manhattan).
static std::vector<std::vector<int>> g_alt;      // [K][cells], -1 = unreachable
static std::vector<int>              g_landmarks;
static bool                          g_alt_built = false;
static bool                          g_alt_active = false;   // gate: ALT used only where Manhattan is bad
static int  alt_k() { const char* s = std::getenv("LORR_ALT_K"); return s ? std::atoi(s) : 8; }
static inline bool sched_large(SharedEnvironment* env) {
    return (long long)env->rows * env->cols > 90000;     // matches DefaultPlanner::is_large_map
}

static void alt_bfs(SharedEnvironment* env, int src, std::vector<int>& d) {
    const int N = (int)env->map.size(), C = env->cols, R = env->rows;
    d.assign(N, -1);
    if (src < 0 || src >= N || env->map[src] != 0) return;
    std::vector<int> q; q.reserve(N); q.push_back(src); d[src] = 0;
    size_t head = 0;
    while (head < q.size()) {
        int loc = q[head++], nd = d[loc] + 1, r = loc / C, c = loc % C;
        int nb[4] = { r > 0 ? loc - C : -1, r < R - 1 ? loc + C : -1,
                      c > 0 ? loc - 1 : -1, c < C - 1 ? loc + 1 : -1 };
        for (int x : nb) if (x >= 0 && env->map[x] == 0 && d[x] < 0) { d[x] = nd; q.push_back(x); }
    }
}

static inline int alt_lb(int a, int b);   // fwd decl (defined below)

// Build K landmarks by farthest-point sampling (spread landmarks for tight bounds).
static void build_alt(SharedEnvironment* env) {
    g_alt_built = true;
    const int N = (int)env->map.size(), K = std::max(1, alt_k());
    int first = -1; for (int i = 0; i < N; i++) if (env->map[i] == 0) { first = i; break; }
    if (first < 0) return;
    const int INF = std::numeric_limits<int>::max();
    std::vector<int> mind(N, INF);
    int cur = first;
    for (int k = 0; k < K; k++) {
        std::vector<int> d; alt_bfs(env, cur, d);
        g_landmarks.push_back(cur);
        g_alt.push_back(std::move(d));
        const std::vector<int>& dl = g_alt.back();
        int best = -1, bestd = -1;
        for (int i = 0; i < N; i++) {
            if (env->map[i] != 0) continue;
            if (dl[i] >= 0 && dl[i] < mind[i]) mind[i] = dl[i];
            if (mind[i] != INF && mind[i] > bestd) { bestd = mind[i]; best = i; }
        }
        if (best < 0 || bestd <= 0) break;        // no farther cell -> enough landmarks
        cur = best;
    }
    // PRINCIPLED GATE (no map-name hacks): keep ALT only where Manhattan is a structurally bad
    // estimator. Sample free-cell pairs and measure mean(ALT_lb / Manhattan). On obstacle-heavy maps
    // (orz: true/Manhattan ~2.5) ALT recovers most of the detour so the ratio is >> 1 and accurate
    // distance measurably helps assignment; on near-open maps (iron scene_mp: true/Manhattan ~1.07)
    // the ratio ~1, ALT adds nothing and only risks perturbing assignments, so we disable it and fall
    // back to the shipped Manhattan. Threshold LORR_ALT_GATE (default 1.25). Pure map-structure signal.
    std::vector<int> freec; freec.reserve(N);
    for (int i = 0; i < N; i++) if (env->map[i] == 0) freec.push_back(i);
    const double thr = std::getenv("LORR_ALT_GATE") ? std::atof(std::getenv("LORR_ALT_GATE")) : 1.25;
    if (g_alt.empty() || freec.size() < 4) { g_alt_active = false; return; }
    std::mt19937 rng(98765u);                               // local, deterministic (sampling only)
    std::uniform_int_distribution<int> rf(0, (int)freec.size() - 1);
    double rsum = 0.0; int rcnt = 0;
    for (int s = 0; s < 3000; s++) {
        int a = freec[rf(rng)], b = freec[rf(rng)];
        int man = std::abs(a / env->cols - b / env->cols) + std::abs(a % env->cols - b % env->cols);
        if (man <= 0) continue;
        int lb = alt_lb(a, b);
        if (lb <= 0) continue;
        rsum += (double)lb / (double)man; rcnt++;
    }
    double ratio = rcnt ? rsum / rcnt : 1.0;
    g_alt_active = (ratio >= thr);
    if (std::getenv("LORR_ALT_DBG"))
        std::fprintf(stderr, "[ALT] landmarks=%zu cells=%d ALT/Manhattan=%.2f thr=%.2f -> %s\n",
                     g_landmarks.size(), N, ratio, thr, g_alt_active ? "ACTIVE" : "disabled(Manhattan)");
}

static inline int alt_lb(int a, int b) {
    int h = 0;
    for (const std::vector<int>& d : g_alt) {
        int da = d[a], db = d[b];
        if (da >= 0 && db >= 0) { int x = da > db ? da - db : db - da; if (x > h) h = x; }
    }
    return h;
}

// Distance used by the scheduler's cost. Exact get_h on small maps; on large maps upgrade the
// shipped Manhattan to max(Manhattan, ALT) -- both admissible, ALT far tighter on obstacle maps.
static inline int sched_h(SharedEnvironment* env, int a, int b) {
    if (sched_large(env) && alt_k() > 0) {
        if (!g_alt_built) build_alt(env);
        if (g_alt_active) {
            int man = std::abs(a / env->cols - b / env->cols) + std::abs(a % env->cols - b % env->cols);
            return std::max(man, alt_lb(a, b));
        }
    }
    return DefaultPlanner::get_h(env, a, b);
}

static int task_cost(SharedEnvironment* env, int agent_loc, const Task& t) {
    // shortest-path to first remaining errand + intra-task errand distances
    int idx = t.idx_next_loc;
    if (idx >= (int)t.locations.size()) return 0;
    int c = agent_loc;
    int64_t d = 0;
    for (int k = idx; k < (int)t.locations.size(); k++) {
        d += sched_h(env, c, t.locations[k]);
        c = t.locations[k];
    }
    return (int)std::min<int64_t>(d, 1000000000);
}

// ---- Verstand-style SOTA scheduler: pickup-weighted cost, greedy lazy assignment,
// then simulated-annealing LNS reassignment. Faithful port of LoRR-2024 team Verstand
// (Solution/Scheduler/scheduler_solver.cpp): get_dist = 5*dist(agent->pickup)+intra;
// lazy_solve = ascending-cost greedy over each agent's sorted candidates; lns_solve =
// random (robot,task) swaps accepted by the Metropolis rule, temp from 1.0 *= 0.999. ----
static std::mt19937 g_rng(12345);

// gopt_mix: fraction of free agents the guided LNS is allowed to assign; the rest are
// held out (deterministically, by agent id) and fall through to the greedy completeness
// pass. 1.0 (default) = current behaviour (LNS sees everyone). Set per call in schedule().
static double g_lns_mix = 1.0;

static double map_avg_degree(SharedEnvironment* env);   // defined near greedy_fill (below)

// Pickup-distance weight in the assignment cost (Verstand uses 5). Map-adaptive,
// computed once: tight/low-branching maps (maze ~2.93) over-congest when the cost
// over-prioritises a short first leg, so a lower weight (3) that gives the delivery
// legs more say measurably wins there (+5% on maze); open maps keep 5 (best on
// game/iron). LORR_PKW overrides for ablation. Threshold 3.2 catches only the maze
// domain (room 3.73, random 3.55, city 3.80, game 3.83, iron 3.97 stay at 5;
// warehouse 2.47 is routed to the shipped greedy and never reaches this cost).
static int pickup_weight(SharedEnvironment* env) {
    static int pkw = -1;
    if (pkw < 0) {
        if (const char* e = std::getenv("LORR_PKW")) pkw = std::max(1, std::atoi(e));
        else pkw = (map_avg_degree(env) < 3.2) ? 3 : 5;
    }
    return pkw;
}

static int sota_dist(SharedEnvironment* env, int agent_loc, int t) {
    const Task& tk = env->task_pool[t];
    int idx = tk.idx_next_loc;
    if (idx >= (int)tk.locations.size()) return 1000000;
    int pickup = sched_h(env, agent_loc, tk.locations[idx]);
    int intra = 0, c = tk.locations[idx];
    for (int k = idx + 1; k < (int)tk.locations.size(); k++) {
        intra += sched_h(env, c, tk.locations[k]); c = tk.locations[k];
    }
    return pickup_weight(env) * pickup + intra;
}

// Build each robot's K-nearest task candidate list. `dp` is pre-sized to robots.size();
// on timeout we stop and leave the remaining entries EMPTY (empty-candidate robots are
// naturally skipped by the lazy-greedy init and the destroy tournament, so no resizing of
// the parallel robots/rloc arrays is needed). When `bucketed`, tasks are bucketed by pickup
// zone and each robot only scores tasks in its own zone + expanding neighbor rings until it
// has enough candidates -- cutting the build from O(NR*nt) to ~O(NR*local) so the LNS scales
// to thousands of agents (the dense build alone exhausts the budget at ~2500 agents). Both
// schedule_sota and schedule_guided call this with the SAME flag, so comparisons stay fair.
// `shp` (optional, per-LOCAL-task additive offset) shifts the assignment objective for the
// cost-shaping policy (gopt_shape_rl): cost(robot,task) = sota_dist + shp[task]. Passing it
// here means it shapes BOTH the candidate ranking and (via the same offset in rc()) the LNS
// optimum, moving the converged assignment away from pure distance toward throughput.
static void build_dp(SharedEnvironment* env, const std::vector<int>& robots,
                     const std::vector<int>& rloc, const std::vector<int>& tasks,
                     int K, int Z, bool bucketed,
                     const std::chrono::steady_clock::time_point& end_time,
                     std::vector<std::vector<std::pair<int,int>>>& dp,
                     const std::vector<int>* shp = nullptr) {
    const int nr = (int)robots.size(), nt = (int)tasks.size();
    if (!bucketed) {
        for (int i = 0; i < nr; i++) {
            if (Clock::now() > end_time) break;
            std::vector<std::pair<int,int>> sc; sc.reserve(nt);
            for (int j = 0; j < nt; j++)
                sc.push_back({sota_dist(env, rloc[i], tasks[j]) + (shp ? (*shp)[j] : 0), j});
            int keep = std::min<int>(K, sc.size());
            std::partial_sort(sc.begin(), sc.begin() + keep, sc.end());
            sc.resize(keep);
            dp[i] = std::move(sc);
        }
        return;
    }
    // bucket task indices by pickup zone
    std::vector<std::vector<int>> bucket(Z * Z);
    for (int j = 0; j < nt; j++) {
        const Task& tk = env->task_pool[tasks[j]];
        int idx = tk.idx_next_loc;
        int loc = (idx < (int)tk.locations.size()) ? tk.locations[idx] : -1;
        int z = (loc >= 0) ? zone_of(loc, env->cols, env->rows, Z) : 0;
        bucket[z].push_back(j);
    }
    for (int i = 0; i < nr; i++) {
        if (Clock::now() > end_time) break;
        int rz = zone_of(rloc[i], env->cols, env->rows, Z), zr = rz / Z, zc = rz % Z;
        std::vector<std::pair<int,int>> sc;
        for (int rad = 0; rad < Z; rad++) {                 // expand neighbor rings
            for (int dr = -rad; dr <= rad; dr++)
                for (int dc = -rad; dc <= rad; dc++) {
                    if (std::max(std::abs(dr), std::abs(dc)) != rad) continue;   // ring shell only
                    int nr2 = zr + dr, nc2 = zc + dc;
                    if (nr2 < 0 || nr2 >= Z || nc2 < 0 || nc2 >= Z) continue;
                    for (int j : bucket[nr2 * Z + nc2])
                        sc.push_back({sota_dist(env, rloc[i], tasks[j]) + (shp ? (*shp)[j] : 0), j});
                }
            if ((int)sc.size() >= K * 3 && rad >= 1) break;  // enough local candidates
        }
        int keep = std::min<int>(K, sc.size());
        std::partial_sort(sc.begin(), sc.begin() + keep, sc.end());
        sc.resize(keep);
        dp[i] = std::move(sc);
    }
}
static bool cfgBucketed(int nt) {
    const char* s = std::getenv("LORR_BUCKET_NT");
    int thr = s ? std::atoi(s) : 1200;     // bucket only when free-task set is large
    return nt > thr;
}

static void schedule_sota(SharedEnvironment* env, std::vector<int>& proposed_schedule,
                          const std::chrono::steady_clock::time_point& end_time) {
    g_free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    g_free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());
    if (g_free_agents.empty() || g_free_tasks.empty()) return;

    std::vector<int> robots(g_free_agents.begin(), g_free_agents.end());
    std::sort(robots.begin(), robots.end());
    std::vector<int> tasks(g_free_tasks.begin(), g_free_tasks.end());
    const int nr = (int)robots.size(), nt = (int)tasks.size();
    std::vector<int> rloc(nr);
    for (int i = 0; i < nr; i++) rloc[i] = env->curr_states[robots[i]].location;

    // per-robot sorted candidate list (dp): K nearest tasks by cost (bounds SA cost too)
    const int K = std::max(4, (int)(std::getenv("LORR_GOPTK") ? std::atoi(std::getenv("LORR_GOPTK")) : 12));
    std::vector<std::vector<std::pair<int,int>>> dp(nr);   // (cost, task_index)
    build_dp(env, robots, rloc, tasks, K, cfgZones(), cfgBucketed(nt), end_time, dp);
    const int NR = nr;                         // empty-candidate robots are skipped downstream
    if (NR == 0) return;

    std::vector<int> desire(NR, -1);          // robot index -> task index (or -1)
    std::vector<int> task_owner(tasks.size(), -1);
    long long cur_score = 0;

    // lazy greedy: ascending-cost over a min-heap of each robot's next candidate
    using HT = std::tuple<int,int,int>;       // (cost, robot_i, dp_index)
    std::priority_queue<HT, std::vector<HT>, std::greater<HT>> heap;
    for (int i = 0; i < NR; i++) if (!dp[i].empty()) heap.push({dp[i][0].first, i, 0});
    while (!heap.empty() && Clock::now() < end_time) {
        auto [c, i, idx] = heap.top(); heap.pop();
        if (desire[i] != -1) continue;
        int tj = dp[i][idx].second;
        if (task_owner[tj] != -1) {
            if (idx + 1 < (int)dp[i].size()) heap.push({dp[i][idx+1].first, i, idx+1});
            continue;
        }
        desire[i] = tj; task_owner[tj] = i; cur_score += c;
    }

    // simulated-annealing LNS: random robot/task swaps, Metropolis acceptance
    double temp = 1.0;
    std::uniform_int_distribution<int> rR(0, NR - 1), rT(0, (int)tasks.size() - 1);
    std::uniform_real_distribution<double> rU(0.0, 1.0);
    while (Clock::now() < end_time) {
        int i = rR(g_rng), tj = rT(g_rng);
        if (desire[i] == tj) { temp *= 0.999; continue; }
        int old_t = desire[i], other = task_owner[tj];
        long long old_score = cur_score;
        // cost of (robot i, task tj) — fall back to direct compute if not in dp
        auto rc = [&](int ri, int t)->long long{
            if (t < 0) return 1000000;
            return sota_dist(env, rloc[ri], tasks[t]);
        };
        // apply swap
        if (other != -1) {
            if (old_t != -1) cur_score -= rc(i, old_t);
            cur_score -= rc(other, tj);
            desire[i] = tj; task_owner[tj] = i; cur_score += rc(i, tj);
            if (old_t != -1) { desire[other] = old_t; task_owner[old_t] = other; cur_score += rc(other, old_t); }
            else { desire[other] = -1; }
        } else {
            if (old_t != -1) { cur_score -= rc(i, old_t); task_owner[old_t] = -1; }
            desire[i] = tj; task_owner[tj] = i; cur_score += rc(i, tj);
        }
        bool accept = (cur_score <= old_score) ||
                      (rU(g_rng) < std::exp(((double)(old_score - cur_score) / std::max(1.0,(double)old_score)) / temp));
        if (!accept) {
            // revert
            if (other != -1) {
                if (old_t != -1) { task_owner[old_t] = -1; }
                desire[i] = old_t; if (old_t != -1) task_owner[old_t] = i;
                desire[other] = tj; task_owner[tj] = other;
            } else {
                desire[i] = old_t; task_owner[tj] = -1;
                if (old_t != -1) task_owner[old_t] = i;
            }
            cur_score = old_score;
        }
        temp *= 0.999;
    }

    for (int i = 0; i < NR; i++) {
        if (desire[i] < 0) continue;
        int agent = robots[i], task = tasks[desire[i]];
        proposed_schedule[agent] = task;
        g_free_agents.erase(agent);
        g_free_tasks.erase(task);
    }
}

// ---- CATS adaptive congestion penalty (mode gopt_cats; Verstand LoRR-2024 2nd-place idea,
// data/research_notes_scheduling.md). Assignment cost gains a per-task term gamma*CATS(task),
// where CATS = number of agents currently in the fixed k x k grid square containing the task's
// next pickup (O(1) per query via a per-square count built once per call). gamma is NOT a fixed
// hyper-parameter (our earlier fixed congestion penalty FAILED, lorr-orz-gap): it SELF-CALIBRATES
// to the running mean of (actual - ideal) completion delay over finished tasks. Ideal = task_cost
// (pure travel distance, a timestep lower bound); actual = timesteps from assignment to completion.
// When congestion adds no delay gamma stays ~0 (pure distance, safe); when congestion slows
// turnover gamma grows, steering free agents away from crowded pickup zones. gamma added as a
// per-task offset -> shapes BOTH the candidate ranking (build_dp shp) AND the LNS objective (rc). ----
static std::vector<int>    g_assign_t;     // per-agent timestep assigned (-1 = not tracked)
static std::vector<int>    g_assign_est;   // per-agent ideal (distance) estimate at assignment
static double              g_delay_mean = 0.0;   // cumulative mean of (actual - ideal) delay
static long long          g_delay_cnt  = 0;
static int cats_k() { const char* s = std::getenv("LORR_CATS_K"); return s ? std::max(1, std::atoi(s)) : 8; }
static double cats_w(){ const char* s = std::getenv("LORR_CATS_W"); return s ? std::atof(s) : 1.0; }

// Update the self-calibrating delay statistic from agents that became free this step.
static void cats_update_delay(SharedEnvironment* env) {
    if ((int)g_assign_t.size() != env->num_of_agents) {
        g_assign_t.assign(env->num_of_agents, -1);
        g_assign_est.assign(env->num_of_agents, 0);
        return;                                  // nothing assigned yet to measure
    }
    for (int a : env->new_freeagents) {
        if (a < 0 || a >= (int)g_assign_t.size() || g_assign_t[a] < 0) continue;
        double delay = (double)(env->system_timestep - g_assign_t[a]) - (double)g_assign_est[a];
        if (delay < 0) delay = 0;
        g_delay_cnt++;
        g_delay_mean += (delay - g_delay_mean) / (double)g_delay_cnt;
        g_assign_t[a] = -1;
    }
    if (std::getenv("LORR_CATS_DBG")) {
        static long long c = 0;
        if (c++ % 500 == 0)
            std::fprintf(stderr, "[DELAY] dispatch=%lld sys_t=%d nfree_a=%zu nfree_t=%zu gfa=%zu gft=%zu delay_mean=%.1f cnt=%lld\n",
                         c, env->system_timestep, env->new_freeagents.size(), env->new_tasks.size(),
                         g_free_agents.size(), g_free_tasks.size(), g_delay_mean, g_delay_cnt);
    }
}

// ---- Guided-LNS scheduler: identical engine to schedule_sota (pickup-weighted cost,
// lazy-greedy init, Metropolis acceptance) but the *destroy/repair* operator is GUIDED
// instead of uniform-random. Verstand picks (robot,task) uniformly at random each step,
// wasting most of the tight time budget on irrelevant pairs. We instead:
//   (1) DESTROY: tournament worst-removal — sample TOUR robots, take the one with highest
//       "regret" = cost(current assignment) - cost(its cheapest candidate). A robot stuck
//       on a far task while a near one exists is the most profitable to re-optimize.
//   (2) REPAIR: draw the target task from THAT robot's own local candidate list (nearby
//       tasks), not the global pool — so every proposed swap is plausible.
// Same collision safety (assignment only; PIBT unchanged) and same time budget. This is
// the no-learning baseline of the Guided-LNS idea; a learned destroy policy replaces the
// tournament with a scoring net in mode gopt_guided_rl (TODO). ----
static void schedule_guided(SharedEnvironment* env, std::vector<int>& proposed_schedule,
                            const std::chrono::steady_clock::time_point& end_time,
                            bool use_net, double mixp = 0.0, bool cats = false) {
    g_free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    g_free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());
    if (g_free_agents.empty() || g_free_tasks.empty()) return;

    std::vector<int> robots(g_free_agents.begin(), g_free_agents.end());
    std::sort(robots.begin(), robots.end());
    // gopt_mix: keep only a g_lns_mix fraction of agents for the LNS (deterministic per
    // agent id so an agent stays on the same side across steps -> no method thrash). The
    // held-out agents are left in g_free_agents untouched and the greedy completeness pass
    // (greedy_fill, after this returns) assigns them. mix=1.0 keeps everyone (default).
    if (g_lns_mix < 1.0) {
        const unsigned thresh = (unsigned)(g_lns_mix * 1000.0);
        std::vector<int> kept; kept.reserve(robots.size());
        for (int a : robots)
            if (((unsigned)a * 2654435761u % 1000u) < thresh) kept.push_back(a);
        robots.swap(kept);
    }
    std::vector<int> tasks(g_free_tasks.begin(), g_free_tasks.end());
    const int nr = (int)robots.size(), nt = (int)tasks.size();
    std::vector<int> rloc(nr);
    for (int i = 0; i < nr; i++) rloc[i] = env->curr_states[robots[i]].location;

    // LORR_HYST: switching-penalty hysteresis for global re-optimization (LORR_FULL_REASSIGN).
    // Discount each agent's CURRENT task by HYST distance units so a committed agent only
    // switches when another task is >HYST closer — prevents the reassign-everyone thrash.
    static const long long HYST = std::getenv("LORR_HYST") ? std::atoll(std::getenv("LORR_HYST")) : 0;
    std::vector<int> cur_local(nr, -1);
    if (HYST > 0) {
        std::unordered_map<int,int> tid2loc;
        for (int j = 0; j < nt; j++) tid2loc[tasks[j]] = j;
        for (int i = 0; i < nr; i++) {
            int ct = (robots[i] < (int)env->curr_task_schedule.size()) ? env->curr_task_schedule[robots[i]] : -1;
            auto it = (ct >= 0) ? tid2loc.find(ct) : tid2loc.end();
            if (it != tid2loc.end()) cur_local[i] = it->second;
        }
    }

    // CATS per-task congestion offset (empty unless mode gopt_cats). cong[j] = gamma * (#agents in
    // the k x k grid square of task j's next pickup). gamma = self-calibrated delay (cats_w override).
    std::vector<int> cong;            // aligned with `tasks`; empty => default distance-only behaviour
    if (cats) {
        const int k = cats_k();
        const int gc = (env->cols + k - 1) / k;
        const int gr = (env->rows + k - 1) / k;
        std::vector<int> sq(gc * gr, 0);
        for (int i = 0; i < env->num_of_agents; i++) {
            int loc = env->curr_states[i].location;
            sq[((loc / env->cols) / k) * gc + ((loc % env->cols) / k)]++;
        }
        const double gamma = cats_w() * std::max(0.0, g_delay_mean);
        static long long g_cats_calls = 0;
        if (std::getenv("LORR_CATS_DBG") && (g_cats_calls++ % 500 == 0)) {
            int mx = 0; for (int v : sq) mx = std::max(mx, v);
            std::fprintf(stderr, "[CATS] call=%lld sys_t=%d curr_t=%d delay_mean=%.1f cnt=%lld gamma=%.2f max_sq=%d nfree_a=%zu\n",
                         g_cats_calls, env->system_timestep, env->curr_timestep, g_delay_mean,
                         g_delay_cnt, gamma, mx, env->new_freeagents.size());
        }
        cong.assign(nt, 0);
        for (int j = 0; j < nt; j++) {
            const Task& tk = env->task_pool[tasks[j]];
            int idx = tk.idx_next_loc;
            if (idx >= (int)tk.locations.size()) continue;
            int loc = tk.locations[idx];
            int agents_here = sq[((loc / env->cols) / k) * gc + ((loc % env->cols) / k)];
            cong[j] = (int)(gamma * (double)agents_here);
        }
    }

    const int K = std::max(4, (int)(std::getenv("LORR_GOPTK") ? std::atoi(std::getenv("LORR_GOPTK")) : 12));
    std::vector<std::vector<std::pair<int,int>>> dp(nr);   // (cost, task_index), ascending
    build_dp(env, robots, rloc, tasks, K, cfgZones(), cfgBucketed(nt), end_time, dp,
             cong.empty() ? nullptr : &cong);
    const int NR = nr;                         // empty-candidate robots are skipped downstream
    if (NR == 0) return;

    std::vector<int> desire(NR, -1);
    std::vector<int> task_owner(tasks.size(), -1);
    long long cur_score = 0;

    // lazy greedy init (identical to sota): ascending-cost over per-robot candidate heaps
    using HT = std::tuple<int,int,int>;
    std::priority_queue<HT, std::vector<HT>, std::greater<HT>> heap;
    for (int i = 0; i < NR; i++) if (!dp[i].empty()) heap.push({dp[i][0].first, i, 0});
    while (!heap.empty() && Clock::now() < end_time) {
        auto [c, i, idx] = heap.top(); heap.pop();
        if (desire[i] != -1) continue;
        int tj = dp[i][idx].second;
        if (task_owner[tj] != -1) {
            if (idx + 1 < (int)dp[i].size()) heap.push({dp[i][idx+1].first, i, idx+1});
            continue;
        }
        desire[i] = tj; task_owner[tj] = i; cur_score += c;
    }

    auto rc = [&](int ri, int t)->long long{
        if (t < 0) return 1000000;
        long long c = sota_dist(env, rloc[ri], tasks[t]) + (cong.empty() ? 0 : cong[t]);
        if (HYST > 0 && t == cur_local[ri]) c -= HYST;   // keep current task unless clearly beaten
        return c;
    };

    // LEARNED per-zone priority (mode gopt_guided_rl): one shared MLP scores each zone from
    // its local state features. The score multiplies (via exp) each robot's regret in the
    // destroy tournament, so the policy learns WHICH zones' assignments to preferentially
    // re-optimize. net==0 -> exp(0)=1 -> identical to the hand-tuned guided heuristic.
    const int Z = cfgZones();
    std::vector<float> zprio;            // per-zone exp(net) multiplier (empty if !use_net)
    std::vector<int> robot_zone;         // zone index of each robot (for fast lookup)
    if (use_net && !g_gnet.empty()) {
        const int ZZ = Z * Z;
        std::vector<int> aocc(ZZ, 0), frob(ZZ, 0), ftask(ZZ, 0), regcnt(ZZ, 0);
        std::vector<double> regsum(ZZ, 0.0);
        for (int i = 0; i < env->num_of_agents; i++)
            aocc[zone_of(env->curr_states[i].location, env->cols, env->rows, Z)]++;
        robot_zone.resize(NR);
        for (int i = 0; i < NR; i++) {
            int z = zone_of(rloc[i], env->cols, env->rows, Z);
            robot_zone[i] = z; frob[z]++;
            long long best = dp[i].empty() ? 0 : dp[i][0].first;
            long long reg = (desire[i] >= 0 ? rc(i, desire[i]) : 2000000) - best;
            regsum[z] += (double)reg; regcnt[z]++;
        }
        for (int j = 0; j < (int)tasks.size(); j++) {
            const Task& tk = env->task_pool[tasks[j]];
            if (tk.idx_next_loc < (int)tk.locations.size())
                ftask[zone_of(tk.locations[tk.idx_next_loc], env->cols, env->rows, Z)]++;
        }
        const float na = std::max(1, env->num_of_agents), nrf = std::max(1, NR),
                    ntf = std::max(1, (int)tasks.size());
        zprio.assign(ZZ, 1.0f);
        for (int z = 0; z < ZZ; z++) {
            float x[GNET_IN] = { aocc[z] / na, frob[z] / nrf, ftask[z] / ntf,
                                 regcnt[z] ? (float)(regsum[z] / regcnt[z] / 1000.0) : 0.f };
            float s = gnet_forward(x);
            if (s > 4.f) s = 4.f; else if (s < -4.f) s = -4.f;   // clamp -> multiplier in [0.018, 54.6]
            zprio[z] = std::exp(s);
        }
    }
    const bool net_on = use_net && !zprio.empty();

    // GUIDED LNS: tournament worst-removal + local repair, Metropolis acceptance
    const int TOUR = std::max(2, (int)(std::getenv("LORR_TOUR") ? std::atoi(std::getenv("LORR_TOUR")) : 8));
    double temp = 1.0;
    std::uniform_int_distribution<int> rR(0, NR - 1);
    std::uniform_int_distribution<int> rTg(0, (int)tasks.size() - 1);   // global task draw (hybrid)
    std::uniform_real_distribution<double> rU(0.0, 1.0);
    while (Clock::now() < end_time) {
        // HYBRID (mixp): with prob mixp take a Verstand-style fully-random move (random
        // robot + random global task) for broad exploration; otherwise the guided
        // tournament destroy + local repair. Guided focuses the few moves a tight
        // budget allows on the worst regrets; the random fraction keeps the wider
        // exploration that pays off once the budget is ample. mixp=0 => pure guided.
        int i; int tj;
        if (mixp > 0.0 && rU(g_rng) < mixp) {
            i = rR(g_rng);
            if (dp[i].empty()) { temp *= 0.999; continue; }
            tj = rTg(g_rng);
        } else {
            // (1) destroy: pick highest (regret x learned-zone-priority) from a random tournament
            i = -1; double worst = -1e18;
            for (int s = 0; s < TOUR; s++) {
                int r = rR(g_rng);
                long long best_cand = dp[r].empty() ? 0 : dp[r][0].first;
                long long reg = (desire[r] >= 0 ? rc(r, desire[r]) : 2000000) - best_cand;
                double val = net_on ? (double)reg * zprio[robot_zone[r]] : (double)reg;
                if (val > worst) { worst = val; i = r; }
            }
            if (i < 0 || dp[i].empty()) { temp *= 0.999; continue; }
            // (2) repair: target a task from robot i's own local candidate list (nearby tasks)
            std::uniform_int_distribution<int> rC(0, (int)dp[i].size() - 1);
            tj = dp[i][rC(g_rng)].second;
        }
        if (desire[i] == tj) { temp *= 0.999; continue; }

        int old_t = desire[i], other = task_owner[tj];
        long long old_score = cur_score;
        if (other != -1) {
            if (old_t != -1) cur_score -= rc(i, old_t);
            cur_score -= rc(other, tj);
            desire[i] = tj; task_owner[tj] = i; cur_score += rc(i, tj);
            if (old_t != -1) { desire[other] = old_t; task_owner[old_t] = other; cur_score += rc(other, old_t); }
            else { desire[other] = -1; }
        } else {
            if (old_t != -1) { cur_score -= rc(i, old_t); task_owner[old_t] = -1; }
            desire[i] = tj; task_owner[tj] = i; cur_score += rc(i, tj);
        }
        bool accept = (cur_score <= old_score) ||
                      (rU(g_rng) < std::exp(((double)(old_score - cur_score) / std::max(1.0,(double)old_score)) / temp));
        if (!accept) {
            if (other != -1) {
                if (old_t != -1) { task_owner[old_t] = -1; }
                desire[i] = old_t; if (old_t != -1) task_owner[old_t] = i;
                desire[other] = tj; task_owner[tj] = other;
            } else {
                desire[i] = old_t; task_owner[tj] = -1;
                if (old_t != -1) task_owner[old_t] = i;
            }
            cur_score = old_score;
        }
        temp *= 0.999;
    }

    const bool track = cats && (int)g_assign_t.size() == env->num_of_agents;
    for (int i = 0; i < NR; i++) {
        if (desire[i] < 0) continue;
        int agent = robots[i], task = tasks[desire[i]];
        proposed_schedule[agent] = task;
        g_free_agents.erase(agent);
        g_free_tasks.erase(task);
        if (track) {                                 // record (assign-time, ideal distance) for gamma calibration
            g_assign_t[agent]   = env->system_timestep;
            g_assign_est[agent] = task_cost(env, rloc[i], env->task_pool[task]);
        }
    }
}

// ---- Cost-SHAPING scheduler (mode gopt_shape_rl). The destroy-policy attempt only reorders
// which assignments to re-optimize, so it still converges to the distance optimum (ceiling).
// Here the learned per-zone score is ADDED to the assignment cost itself:
//   cost(robot, task) = sota_dist(robot, task) + lambda * shape[zone(task pickup)]
// shifting the LNS optimum away from pure distance toward throughput (e.g. discounting tasks
// in soon-to-be-congested zones, or pulling robots into under-served zones). The per-zone
// shape comes from assignment-free state features (occupancy, free-robot/free-task density,
// supply-demand imbalance), so it is state-conditioned. Same GNET infra + guided destroy. ----
// EMA of per-zone task-pickup density across scheduling calls (for demand-TREND anticipation).
static std::vector<float> g_zone_ema;
// src: 0 = learned cost-shaping net (gopt_shape_rl); 1 = demand-trend anticipation (gopt_antic);
//      2 = GRAND-style guidance + optimal-transport rebalancing (gopt_grand).
static void schedule_shape(SharedEnvironment* env, std::vector<int>& proposed_schedule,
                           const std::chrono::steady_clock::time_point& end_time,
                           int src) {
    g_free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    g_free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());
    if (g_free_agents.empty() || g_free_tasks.empty()) return;

    std::vector<int> robots(g_free_agents.begin(), g_free_agents.end());
    std::sort(robots.begin(), robots.end());
    std::vector<int> tasks(g_free_tasks.begin(), g_free_tasks.end());
    const int nr = (int)robots.size(), nt = (int)tasks.size();
    std::vector<int> rloc(nr);
    for (int i = 0; i < nr; i++) rloc[i] = env->curr_states[robots[i]].location;
    const int Z = cfgZones(), ZZ = Z * Z;

    // per-zone shaping score from ASSIGNMENT-FREE features (so it can be computed before dp)
    const double LAM = std::getenv("LORR_SHAPE_LAM") ? std::atof(std::getenv("LORR_SHAPE_LAM")) : 30.0;
    std::vector<int> zsh(ZZ, 0);
    if (src == 2) {
        // GRAND-style guidance + rebalancing (faithful skeleton, heuristic guidance).
        // V_agg = zones. Compute current free-agent distribution delta_f and a desired
        // distribution delta_d (guidance); rebalancing/assignment then biases each task's cost
        // by the per-zone DEFICIT (delta_d - delta_f): zones wanting more agents than they have
        // become cheaper, pulling free robots toward them (optimal-transport effect in the
        // task-saturated regime). Guidance LORR_GUIDE: "demand" (delta_d ~ free-tasks), "cong"
        // (free-tasks discounted by agent occupancy -> avoid congested zones, GRAND's RL intent),
        // or "uniform". Full GNN+SAC learned guidance is NOT reproduced (see GRAND_METHOD.md).
        const char* gd = std::getenv("LORR_GUIDE"); std::string guide = gd ? gd : "cong";
        const double GLAM = std::getenv("LORR_GRAND_LAM") ? std::atof(std::getenv("LORR_GRAND_LAM")) : 4000.0;
        std::vector<int> aocc(ZZ, 0), frob(ZZ, 0), ftask(ZZ, 0);
        for (int i = 0; i < env->num_of_agents; i++)
            aocc[zone_of(env->curr_states[i].location, env->cols, env->rows, Z)]++;
        for (int i = 0; i < nr; i++) frob[zone_of(rloc[i], env->cols, env->rows, Z)]++;
        for (int j = 0; j < nt; j++) {
            const Task& tk = env->task_pool[tasks[j]];
            if (tk.idx_next_loc < (int)tk.locations.size())
                ftask[zone_of(tk.locations[tk.idx_next_loc], env->cols, env->rows, Z)]++;
        }
        // LEARNED guidance (GRAND's RL-guidance surrogate): if a net is loaded, the desired
        // distribution delta_d comes from a per-zone scoring net (ES-trained on throughput) over
        // the same features as cost-shaping, instead of the hand-designed guidance. This is a
        // tractable stand-in for GRAND's GNN+SAC guidance (no cross-zone message passing).
        const bool learn_guide = !g_gnet.empty();
        const double ALPHA = std::getenv("LORR_EMA_A") ? std::atof(std::getenv("LORR_EMA_A")) : 0.1;
        if (learn_guide && (int)g_zone_ema.size() != ZZ) g_zone_ema.assign(ZZ, 0.f);
        const float na = std::max(1, env->num_of_agents), nrf2 = std::max(1, nr), ntf = std::max(1, nt);
        std::vector<double> dd(ZZ, 0.0); double ssum = 0.0;
        for (int z = 0; z < ZZ; z++) {
            double w = 0.0;
            if (learn_guide) {
                float fr = frob[z] / nrf2, ft = ftask[z] / ntf;
                float trend = ft - g_zone_ema[z];
                float x[GNET_IN] = { aocc[z] / na, fr, ft, ft - fr, trend };
                float s = gnet_forward(x);
                if (s > 4.f) s = 4.f; else if (s < -4.f) s = -4.f;
                w = std::exp((double)s);                       // softmax-style nonneg guidance weight
                g_zone_ema[z] = (float)((1.0 - ALPHA) * g_zone_ema[z] + ALPHA * ft);
                if (ftask[z] == 0) w = 0.0;                    // no demand -> no guidance mass
            } else if (guide == "uniform")  w = (ftask[z] > 0 ? 1.0 : 0.0);
            else if (guide == "demand")     w = (double)ftask[z];
            else                            w = (double)ftask[z] / (1.0 + (double)aocc[z]); // cong-aware
            dd[z] = w; ssum += w;
        }
        if (ssum <= 0) ssum = 1.0;
        double nrf = std::max(1, nr);
        for (int z = 0; z < ZZ; z++) {
            double delta_d = dd[z] / ssum;            // desired free-agent fraction
            double delta_f = frob[z] / nrf;           // current free-agent fraction
            zsh[z] = (int)(-GLAM * (delta_d - delta_f));   // deficit>0 -> cheaper -> attract robots
        }
    } else if (src == 1) {
        // ANTICIPATION (mode gopt_antic): pull robots toward zones where demand is GROWING.
        // trend[z] = current task-density - EMA(density). Tasks in growing zones get a NEGATIVE
        // cost offset (cheaper) so robots migrate toward the incoming hotspot before it peaks.
        // Only exploitable when demand is temporally predictable (e.g., a moving hotspot).
        const double ALPHA = std::getenv("LORR_EMA_A") ? std::atof(std::getenv("LORR_EMA_A")) : 0.1;
        const double TLAM = std::getenv("LORR_TREND_LAM") ? std::atof(std::getenv("LORR_TREND_LAM")) : 4000.0;
        std::vector<float> dens(ZZ, 0.f);
        for (int j = 0; j < nt; j++) {
            const Task& tk = env->task_pool[tasks[j]];
            if (tk.idx_next_loc < (int)tk.locations.size())
                dens[zone_of(tk.locations[tk.idx_next_loc], env->cols, env->rows, Z)] += 1.f;
        }
        float tot = std::max(1, nt);
        for (int z = 0; z < ZZ; z++) dens[z] /= tot;          // normalized current density
        if ((int)g_zone_ema.size() != ZZ) g_zone_ema.assign(ZZ, 0.f);
        for (int z = 0; z < ZZ; z++) {
            float trend = dens[z] - g_zone_ema[z];            // >0: demand rising in z
            zsh[z] = (int)(-TLAM * trend);                    // rising zone -> cheaper -> attract robots
            g_zone_ema[z] = (float)((1.0 - ALPHA) * g_zone_ema[z] + ALPHA * dens[z]);
        }
    } else if (!g_gnet.empty()) {
        std::vector<int> aocc(ZZ, 0), frob(ZZ, 0), ftask(ZZ, 0);
        for (int i = 0; i < env->num_of_agents; i++)
            aocc[zone_of(env->curr_states[i].location, env->cols, env->rows, Z)]++;
        for (int i = 0; i < nr; i++) frob[zone_of(rloc[i], env->cols, env->rows, Z)]++;
        for (int j = 0; j < nt; j++) {
            const Task& tk = env->task_pool[tasks[j]];
            if (tk.idx_next_loc < (int)tk.locations.size())
                ftask[zone_of(tk.locations[tk.idx_next_loc], env->cols, env->rows, Z)]++;
        }
        const float na = std::max(1, env->num_of_agents), nrf = std::max(1, nr), ntf = std::max(1, nt);
        const double ALPHA = std::getenv("LORR_EMA_A") ? std::atof(std::getenv("LORR_EMA_A")) : 0.1;
        if ((int)g_zone_ema.size() != ZZ) g_zone_ema.assign(ZZ, 0.f);
        for (int z = 0; z < ZZ; z++) {
            float fr = frob[z] / nrf, ft = ftask[z] / ntf;
            float trend = ft - g_zone_ema[z];                      // learned anticipation feature
            float x[GNET_IN] = { aocc[z] / na, fr, ft, ft - fr, trend };
            float s = gnet_forward(x);
            if (s > 3.f) s = 3.f; else if (s < -3.f) s = -3.f;
            zsh[z] = (int)(LAM * s);
            g_zone_ema[z] = (float)((1.0 - ALPHA) * g_zone_ema[z] + ALPHA * ft);
        }
    }
    // additive per-LOCAL-task offset = shape of the task's pickup zone
    std::vector<int> shp(nt, 0);
    for (int j = 0; j < nt; j++) {
        const Task& tk = env->task_pool[tasks[j]];
        int idx = tk.idx_next_loc;
        if (idx < (int)tk.locations.size())
            shp[j] = zsh[zone_of(tk.locations[idx], env->cols, env->rows, Z)];
    }

    const int K = std::max(4, (int)(std::getenv("LORR_GOPTK") ? std::atoi(std::getenv("LORR_GOPTK")) : 12));
    std::vector<std::vector<std::pair<int,int>>> dp(nr);
    build_dp(env, robots, rloc, tasks, K, Z, cfgBucketed(nt), end_time, dp, &shp);
    const int NR = nr;
    if (NR == 0) return;

    std::vector<int> desire(NR, -1), task_owner(nt, -1);
    long long cur_score = 0;
    using HT = std::tuple<int,int,int>;
    std::priority_queue<HT, std::vector<HT>, std::greater<HT>> heap;
    for (int i = 0; i < NR; i++) if (!dp[i].empty()) heap.push({dp[i][0].first, i, 0});
    while (!heap.empty() && Clock::now() < end_time) {
        auto [c, i, idx] = heap.top(); heap.pop();
        if (desire[i] != -1) continue;
        int tj = dp[i][idx].second;
        if (task_owner[tj] != -1) {
            if (idx + 1 < (int)dp[i].size()) heap.push({dp[i][idx+1].first, i, idx+1});
            continue;
        }
        desire[i] = tj; task_owner[tj] = i; cur_score += c;
    }
    // shaped cost (distance + zone shape) -- same offset used in dp ranking and the LNS
    auto rc = [&](int ri, int t)->long long{
        if (t < 0) return 1000000;
        return sota_dist(env, rloc[ri], tasks[t]) + shp[t];
    };

    const int TOUR = std::max(2, (int)(std::getenv("LORR_TOUR") ? std::atoi(std::getenv("LORR_TOUR")) : 8));
    double temp = 1.0;
    std::uniform_int_distribution<int> rR(0, NR - 1);
    std::uniform_real_distribution<double> rU(0.0, 1.0);
    while (Clock::now() < end_time) {
        int i = -1; long long worst = -4000000000LL;
        for (int s = 0; s < TOUR; s++) {
            int r = rR(g_rng);
            long long best_cand = dp[r].empty() ? 0 : dp[r][0].first;
            long long reg = (desire[r] >= 0 ? rc(r, desire[r]) : 2000000) - best_cand;
            if (reg > worst) { worst = reg; i = r; }
        }
        if (i < 0 || dp[i].empty()) { temp *= 0.999; continue; }
        std::uniform_int_distribution<int> rC(0, (int)dp[i].size() - 1);
        int tj = dp[i][rC(g_rng)].second;
        if (desire[i] == tj) { temp *= 0.999; continue; }
        int old_t = desire[i], other = task_owner[tj];
        long long old_score = cur_score;
        if (other != -1) {
            if (old_t != -1) cur_score -= rc(i, old_t);
            cur_score -= rc(other, tj);
            desire[i] = tj; task_owner[tj] = i; cur_score += rc(i, tj);
            if (old_t != -1) { desire[other] = old_t; task_owner[old_t] = other; cur_score += rc(other, old_t); }
            else { desire[other] = -1; }
        } else {
            if (old_t != -1) { cur_score -= rc(i, old_t); task_owner[old_t] = -1; }
            desire[i] = tj; task_owner[tj] = i; cur_score += rc(i, tj);
        }
        bool accept = (cur_score <= old_score) ||
                      (rU(g_rng) < std::exp(((double)(old_score - cur_score) / std::max(1.0,(double)old_score)) / temp));
        if (!accept) {
            if (other != -1) {
                if (old_t != -1) { task_owner[old_t] = -1; }
                desire[i] = old_t; if (old_t != -1) task_owner[old_t] = i;
                desire[other] = tj; task_owner[tj] = other;
            } else {
                desire[i] = old_t; task_owner[tj] = -1;
                if (old_t != -1) task_owner[old_t] = i;
            }
            cur_score = old_score;
        }
        temp *= 0.999;
    }
    for (int i = 0; i < NR; i++) {
        if (desire[i] < 0) continue;
        proposed_schedule[robots[i]] = tasks[desire[i]];
        g_free_agents.erase(robots[i]); g_free_tasks.erase(tasks[desire[i]]);
    }
}

// COMPLETENESS / SAFETY FALLBACK. On very large instances the candidate build
// (build_dp) can consume the whole budget before any assignment is made, leaving
// every free agent without a task -> 0 throughput that step, and since the free
// sets persist, the next step is just as overloaded: the schedule collapses to 0
// (reproduced: gopt on warehouse-2500 with a tight time budget finishes 0 tasks).
// This pass mirrors the shipped greedy scheduler: assign every still-free agent
// its nearest still-free task, bounded by time. It runs AFTER the LNS with the
// remaining budget, so where the LNS already assigned everyone (city, room) it is
// a no-op, and where the LNS ran out of time it still guarantees progress every
// step -- the schedule is never empty.
// Average free-cell neighbour degree of the map (computed once, cached). Open maps
// score ~3.5-4.0; warehouse-style long-corridor maps score ~2.5. This is a cheap,
// instance-independent proxy for how congestion-prone the map is: on low-degree
// corridor maps the global min-sum matching routes agents across shared corridors and
// throttles turnover, so the per-agent nearest assignment (greedy) wins; on open maps
// the matching pays off. Measured: warehouse=2.47 (greedy >> gopt), every other domain
// >= 2.93 (gopt >= greedy). See corridor routing in schedule().
static double map_avg_degree(SharedEnvironment* env) {
    static double cached = -1.0;
    if (cached >= 0.0) return cached;
    long long free_cells = 0, edges = 0;
    const int R = env->rows, C = env->cols;
    for (int loc = 0; loc < (int)env->map.size(); loc++) {
        if (env->map[loc] != 0) continue;
        free_cells++;
        int r = loc / C, c = loc % C;
        if (r > 0      && env->map[loc - C] == 0) edges++;
        if (r < R - 1  && env->map[loc + C] == 0) edges++;
        if (c > 0      && env->map[loc - 1] == 0) edges++;
        if (c < C - 1  && env->map[loc + 1] == 0) edges++;
    }
    cached = free_cells ? (double)edges / (double)free_cells : 4.0;
    return cached;
}

// Number of free (traversable) cells on the map, cached. Used by gopt_auto to compute
// occupancy = num_agents / free_cells, the variable that decides greedy-vs-LNS.
static long long map_free_cells(SharedEnvironment* env) {
    static long long cached = -1;
    if (cached >= 0) return cached;
    long long f = 0;
    for (int loc = 0; loc < (int)env->map.size(); loc++) if (env->map[loc] == 0) f++;
    cached = f;
    return cached;
}

static void greedy_fill(SharedEnvironment* env, std::vector<int>& proposed_schedule,
                        const std::chrono::steady_clock::time_point& end_time) {
    if (g_free_agents.empty() || g_free_tasks.empty()) return;
    // LORR_LEASH (short-leash greedy): cap on the per-agent assignment cost (sota_dist
    // units = pickup_weight*pickup + intra). When >0, an agent whose nearest free task
    // exceeds the cap is left IDLE this step instead of being sent on a long, congestion-
    // inducing haul. Fewer agents moving at once -> less gridlock at extreme density.
    // 0 (default) disables the leash and restores the original unbounded greedy.
    static const long long leash = [](){ const char* e = std::getenv("LORR_LEASH");
                                          return e ? (long long)std::atoll(e) : 0LL; }();
    std::vector<int> ft(g_free_tasks.begin(), g_free_tasks.end());
    std::vector<int> fa(g_free_agents.begin(), g_free_agents.end());
    std::sort(fa.begin(), fa.end());
    int remaining_tasks = (int)ft.size();
    for (int a : fa) {
        if (remaining_tasks <= 0) break;
        if (Clock::now() > end_time) break;
        int loc = env->curr_states[a].location;
        long long best = LLONG_MAX; int best_k = -1, cnt = 0;
        for (int k = 0; k < (int)ft.size(); k++) {
            if (ft[k] < 0) continue;                       // already taken
            if ((cnt++ & 31) == 0 && Clock::now() > end_time) break;
            long long d = sota_dist(env, loc, ft[k]);
            if (d < best) { best = d; best_k = k; }
        }
        if (best_k >= 0 && leash > 0 && best > leash) continue;  // too far -> stay idle this step
        if (best_k < 0) {                                  // out of time mid-scan: take any free task
            for (int k = 0; k < (int)ft.size(); k++) if (ft[k] >= 0) { best_k = k; break; }
            if (best_k < 0) break;
        }
        int task = ft[best_k];
        proposed_schedule[a] = task;
        g_free_agents.erase(a);
        g_free_tasks.erase(task);
        ft[best_k] = -1;
        remaining_tasks--;
    }
}

void schedule(SharedEnvironment* env, std::vector<int>& proposed_schedule, int time_limit_ms) {
    // LORR_SCHED_TDBG: per-call wall-time of the gopt scheduler (for ms benchmarking).
    struct STimer { std::chrono::steady_clock::time_point s; const char* tf;
        STimer(): s(Clock::now()), tf(std::getenv("LORR_SCHED_TDBG")) {}
        ~STimer() { if (!tf) return;
            double ms = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-s).count()/1000.0;
            if (FILE* f = std::fopen(tf, "a")) { std::fprintf(f, "%.4f\n", ms); std::fclose(f); } }
    } _st;
    // Optional budget cap (ms) for the destroy-operator ablation: LORR_SCHED_MS lets us
    // shrink the scheduler's compute budget to expose how each LNS destroy strategy uses
    // limited time. Random-destroy degrades fast under a tight cap; guided should hold up.
    int budget_ms = std::max(0, time_limit_ms);
    if (const char* c = std::getenv("LORR_SCHED_MS")) {
        int cap = std::atoi(c);
        if (cap > 0 && cap < budget_ms) budget_ms = cap;
    }
    const auto end_time = Clock::now() + std::chrono::milliseconds(budget_ms);
    std::string mode = cfgMode();
    // gopt_auto: occupancy-triggered switch. High occupancy (congested) -> greedy-only
    // (gopt_leash) wins because short paths keep the jam moving; low occupancy -> the
    // global min-sum LNS (gopt_guided) wins because assignment quality dominates. The
    // crossover on orz900d sits ~5-8% occupancy; default threshold 0.07 (LORR_OCC_THRESH
    // overrides). Resolves to a concrete mode so the existing dispatch handles the rest.
    if (mode == "gopt_auto") {
        const double occ = (double)env->num_of_agents / (double)std::max(1LL, map_free_cells(env));
        const double thr = std::getenv("LORR_OCC_THRESH") ? std::atof(std::getenv("LORR_OCC_THRESH")) : 0.07;
        mode = (occ >= thr) ? std::string("gopt_leash") : std::string("gopt_guided");
        if (std::getenv("LORR_AUTO_DBG")) {
            static bool once = false;
            if (!once) { once = true;
                std::fprintf(stderr, "[AUTO] occ=%.4f thr=%.4f -> %s\n", occ, thr, mode.c_str()); }
        }
    }
    // probe (LORR_BAL_LOG): log free-robot vs free-task balance at each call. If free robots
    // rarely exceed free tasks, there are no idle robots to proactively rebalance.
    if (const char* bp = std::getenv("LORR_BAL_LOG")) {
        static std::ofstream* bl = new std::ofstream(bp);
        (*bl) << env->new_freeagents.size() << "," << env->new_tasks.size() << ","
              << g_free_agents.size() << "," << g_free_tasks.size() << "\n";
        bl->flush();
    }
    // Reserve part of the budget for a guaranteed greedy completeness pass so the
    // schedule never collapses to 0 on very large instances (see greedy_fill). The
    // LNS runs to gopt_end (~60%); greedy_fill uses the rest down to fill_end.
    const auto fill_end = end_time;
    const auto gopt_end = Clock::now() + std::chrono::milliseconds((budget_ms * 3) / 5);
    auto core = [&](const std::chrono::steady_clock::time_point& end_time) {
    if (mode == "gopt_sota")      { schedule_sota(env, proposed_schedule, end_time); return; }
    if (mode == "gopt_guided")    { schedule_guided(env, proposed_schedule, end_time, false); return; }
    if (mode == "gopt_mix")       {   // LNS for a LORR_MIX fraction of agents, greedy for the rest
        g_lns_mix = std::getenv("LORR_MIX") ? std::atof(std::getenv("LORR_MIX")) : 0.5;
        schedule_guided(env, proposed_schedule, end_time, false); return;
    }
    if (mode == "gopt_cats")      {   // adaptive congestion penalty (self-calibrating gamma; Verstand-style)
        cats_update_delay(env);
        schedule_guided(env, proposed_schedule, end_time, false, 0.0, true); return;
    }
    if (mode == "gopt_hybrid")    {   // guided tournament + a random-move fraction (LORR_MIXP, default 0.5)
        double mixp = std::getenv("LORR_MIXP") ? std::atof(std::getenv("LORR_MIXP")) : 0.5;
        schedule_guided(env, proposed_schedule, end_time, false, mixp); return;
    }
    if (mode == "gopt_guided_rl") {
        if (!g_gnet_loaded) load_guided_net();
        schedule_guided(env, proposed_schedule, end_time, true); return;
    }
    if (mode == "gopt_antic") {   // demand-trend anticipation (no net): for predictable/moving demand
        schedule_shape(env, proposed_schedule, end_time, 1); return;
    }
    if (mode == "gopt_grand") {   // GRAND-style guidance + OT rebalancing (heuristic or learned guidance)
        if (!g_gnet_loaded) load_guided_net();   // LORR_GUIDED_NET -> learned guidance, else heuristic
        schedule_shape(env, proposed_schedule, end_time, 2); return;
    }
    if (mode == "gopt_shape_rl") {
        if (!g_gnet_loaded) load_guided_net();
        schedule_shape(env, proposed_schedule, end_time, 0); return;
    }
    const int K = std::max(1, cfgK());
    const int Z = cfgZones();
    const bool cong = (mode == "gopt_cong");
    const bool learn = (mode == "gopt_learn");
    const bool mlp = (mode == "gopt_mlp");      // libtorch TorchScript MLP demand
    const bool rlw = (mode == "gopt_rlw");      // RL-trained per-zone attraction weights
    if (learn && !g_learn_loaded) load_learn(env);
    if (rlw && !g_w_loaded) load_zone_w(env);
#ifdef LORR_USE_TORCH
    if (mlp && !g_ts_loaded) load_ts(env);
#endif
    maybe_log(env, Z);

    g_free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    g_free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());
    if (g_free_agents.empty() || g_free_tasks.empty()) return;

    const bool use_demand = learn || mlp || rlw;
    // current per-zone agent occupancy (for congestion penalty and learned demand)
    std::vector<int> zocc;
    std::vector<float> demand;        // learned predicted future task fraction per zone
    if (cong || use_demand) {
        zocc.assign(Z * Z, 0);
        for (int i = 0; i < env->num_of_agents; i++)
            zocc[zone_of(env->curr_states[i].location, env->cols, env->rows, Z)]++;
    }
    if (use_demand) {
        std::vector<int> tdens(Z * Z, 0);
        for (auto& kv : env->task_pool) {
            const Task& t = kv.second;
            if (t.idx_next_loc < (int)t.locations.size())
                tdens[zone_of(t.locations[t.idx_next_loc], env->cols, env->rows, Z)]++;
        }
        if (learn && g_learn_zones == Z) demand = predict_demand(zocc, tdens, Z);
        else if (rlw && g_w_zones == Z) demand = g_zone_w;   // static RL weights as demand
#ifdef LORR_USE_TORCH
        else if (mlp) demand = predict_ts(zocc, tdens, Z);
#endif
    }
    // scale: demand fractions are tiny (~1/D); convert to a cost-comparable magnitude.
    const double learn_gain = cfgConglam() * 200.0;

    std::vector<int> agents(g_free_agents.begin(), g_free_agents.end());
    std::sort(agents.begin(), agents.end());
    std::vector<int> all_tasks(g_free_tasks.begin(), g_free_tasks.end());

    // each agent proposes its K nearest tasks -> sparse candidate union
    struct Cand { int task; int cost; };
    std::vector<std::vector<Cand>> cand(agents.size());
    std::unordered_set<int> task_union;
    size_t na = 0;
    for (size_t ai = 0; ai < agents.size(); ai++) {
        if (Clock::now() > end_time) break;
        na = ai + 1;
        int a_loc = env->curr_states[agents[ai]].location;
        std::vector<Cand> scored;
        scored.reserve(all_tasks.size());
        for (int t : all_tasks) {
            const Task& tk = env->task_pool[t];
            int c = task_cost(env, a_loc, tk);
            if (cong) {
                int dz = zone_of(tk.locations.back(), env->cols, env->rows, Z);
                c += (int)(cfgConglam() * zocc[dz]);
            }
            if (use_demand && !demand.empty()) {
                int dz = zone_of(tk.locations.back(), env->cols, env->rows, Z);
                c -= (int)(learn_gain * demand[dz]);  // future-high-demand zone -> cheaper
            }
            scored.push_back({t, c});
        }
        std::partial_sort(scored.begin(),
                          scored.begin() + std::min<size_t>(K, scored.size()),
                          scored.end(),
                          [](const Cand& x, const Cand& y){ return x.cost < y.cost; });
        int keep = (int)std::min<size_t>(K, scored.size());
        cand[ai].assign(scored.begin(), scored.begin() + keep);
        for (int k = 0; k < keep; k++) task_union.insert(scored[k].task);
    }
    if (na == 0 || task_union.empty()) return;
    agents.resize(na);
    cand.resize(na);

    std::vector<int> tasks(task_union.begin(), task_union.end());
    std::vector<int> tindex(*std::max_element(tasks.begin(), tasks.end()) + 1, -1);
    for (size_t j = 0; j < tasks.size(); j++) tindex[tasks[j]] = (int)j;

    const int64_t BIG = (int64_t)1e15;
    std::vector<std::vector<int64_t>> cost(agents.size(),
        std::vector<int64_t>(tasks.size(), BIG));
    for (size_t ai = 0; ai < agents.size(); ai++)
        for (const Cand& cc : cand[ai])
            cost[ai][tindex[cc.task]] = cc.cost;

    std::vector<int> assign_row;
    hungarian(cost, (int)agents.size(), (int)tasks.size(), assign_row);

    for (size_t ai = 0; ai < agents.size(); ai++) {
        int j = assign_row[ai];
        if (j < 0) continue;
        if (cost[ai][j] >= BIG) continue;        // filler match, not a real candidate
        int agent = agents[ai], task = tasks[j];
        proposed_schedule[agent] = task;
        g_free_agents.erase(agent);
        g_free_tasks.erase(task);
    }
    };  // end core lambda

    // LORR_GREEDY_ONLY (ablation): give the LNS zero budget so only the greedy
    // completeness pass runs. Corridor-map routing to the shipped greedy scheduler is
    // handled one level up in TaskScheduler::plan (see is_corridor_map), which uses the
    // plain-distance DefaultPlanner greedy that measurably wins on warehouse.
    // gopt_leash: pure short-leash greedy (no LNS). The core lambda still runs with a
    // zero budget so it only populates g_free_agents/g_free_tasks; greedy_fill then does
    // all the assignment under the LORR_LEASH cap.
    const auto core_end = (std::getenv("LORR_GREEDY_ONLY") || mode == "gopt_leash")
                              ? Clock::now() : gopt_end;

    // LORR_FULL_REASSIGN (offline teacher): reconsider ALL agents and ALL unfinished
    // tasks every cycle (global re-optimization), not just the newly-free increment.
    // Combined with LORR_NO_DEADLINE + a large budget this is the expensive top-tier
    // teacher whose decisions become imitation-learning ground truth.
    if (std::getenv("LORR_FULL_REASSIGN")) {
        g_free_agents.clear(); g_free_tasks.clear();
        for (int a = 0; a < env->num_of_agents; a++) g_free_agents.insert(a);
        for (const auto& kv : env->task_pool)
            if (kv.second.t_completed < 0) g_free_tasks.insert(kv.first);
    }

    // Run the LNS/optimiser; any failure (timeout, exception on a huge instance)
    // is recovered by the greedy completeness pass below.
    try { core(core_end); } catch (...) { /* fall through to greedy fill */ }
    greedy_fill(env, proposed_schedule, fill_end);
}

// Corridor maps (warehouse=2.47) sit in a wide gap below every other domain (>= 2.93),
// so a 2.7 cutoff fires ONLY on corridor maps and leaves the gopt wins untouched.
// LORR_NO_CORRIDOR forces the gopt path on for ablation.
bool is_corridor_map(SharedEnvironment* env) {
    if (std::getenv("LORR_NO_CORRIDOR")) return false;
    return map_avg_degree(env) < 2.7;
}

}  // namespace GOpt
