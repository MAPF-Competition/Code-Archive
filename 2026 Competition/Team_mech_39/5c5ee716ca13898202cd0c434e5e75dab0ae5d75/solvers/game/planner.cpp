#include "game/planner.hpp"
#include "Tasks.h"
#include <array>
#include <vector>
#include <algorithm>
#include <random>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <chrono>
#include <thread>
#include <atomic>
#include <unordered_map>

namespace game {

typedef std::chrono::steady_clock Clock;
static double env_d(const char* k, double def) { const char* v = getenv(k); return v ? atof(v) : def; }

static double cpu_scale() {
    static double cached = -1.0;
    if (cached < 0.0) {
        const char* ev = getenv("LORR_CPU_SCALE");
        double v = 1.0;
        if (ev) { v = atof(ev); if (!(v > 0.0 && v <= 10.0)) v = 1.0; }
        cached = v;
    }
    return cached;
}

namespace oracle {

const int INF = 1 << 29;
static const uint16_t INF16 = 65535;

static SharedEnvironment* g_env = nullptr;
static int ROWS = 0, COLS = 0, NLOC = 0;
static int MOVE[4] = {0,0,0,0};

static int F = 0;
static int g_ncomp = 0;
static std::vector<int> g_freeIdx;
static std::vector<int> g_freeCells;
static std::vector<int> g_comp;
static std::vector<long long> g_compSize;
static std::vector<int> g_compRep;
static std::vector<int> g_fwdFi;

static int Sstates = 0;
static int g_K = 0;
static int g_stride = 0;
static std::vector<uint16_t> g_df;
static std::vector<int> g_landmarkCells;
static bool g_built = false;

static inline int fwd_cell(int cell, int o) {
    int c = cell % COLS;
    if (o == 0) { if (c + 1 >= COLS) return -1; }
    else if (o == 2) { if (c - 1 < 0) return -1; }
    int t = cell + MOVE[o];
    if (t < 0 || t >= NLOC) return -1;
    return (g_env->map[t] == 0) ? t : -1;
}

bool ready() { return g_built; }
int  num_landmarks() { return g_K; }
int  num_states() { return Sstates; }
int  free_cells() { return F; }
int  component(int cell) { return (cell >= 0 && cell < NLOC) ? g_comp[cell] : -1; }
int  free_index(int cell) { return (cell >= 0 && cell < NLOC) ? g_freeIdx[cell] : -1; }
int  state_of(int cell, int ori) {
    int fi = free_index(cell);
    if (fi < 0 || ori < 0 || ori > 3) return -1;
    return fi * 4 + ori;
}
const uint16_t* landmark_row(int state) {
    if (g_K <= 0 || state < 0 || state >= Sstates) return nullptr;
    return g_df.data() + (size_t)state * (size_t)g_stride;
}

static void build_free_map(SharedEnvironment* env) {
    g_env = env; ROWS = env->rows; COLS = env->cols; NLOC = ROWS * COLS;
    MOVE[0] = 1; MOVE[1] = COLS; MOVE[2] = -1; MOVE[3] = -COLS;
    g_freeIdx.assign(NLOC, -1);
    g_freeCells.clear();
    g_freeCells.reserve(NLOC / 8);
    for (int c = 0; c < NLOC; ++c)
        if (env->map[c] == 0) { g_freeIdx[c] = (int)g_freeCells.size(); g_freeCells.push_back(c); }
    F = (int)g_freeCells.size();
    Sstates = 4 * F;
}

static void build_fwd_fi() {
    g_fwdFi.assign((size_t)Sstates, -1);
    for (int fi = 0; fi < F; ++fi) {
        int cell = g_freeCells[fi];
        for (int o = 0; o < 4; ++o) {
            int t = fwd_cell(cell, o);
            g_fwdFi[(size_t)fi * 4 + o] = (t >= 0) ? g_freeIdx[t] : -1;
        }
    }
}

static void build_components() {
    g_comp.assign(NLOC, -1);
    std::vector<int> stack;
    stack.reserve(1 << 16);
    int nc = 0;
    for (int s = 0; s < NLOC; ++s) {
        if (g_env->map[s] != 0 || g_comp[s] != -1) continue;
        g_comp[s] = nc;
        stack.clear(); stack.push_back(s);
        while (!stack.empty()) {
            int u = stack.back(); stack.pop_back();
            for (int o = 0; o < 4; ++o) {
                int v = fwd_cell(u, o);
                if (v >= 0 && g_comp[v] == -1) { g_comp[v] = nc; stack.push_back(v); }
            }
        }
        ++nc;
    }
    g_ncomp = nc;
    g_compSize.assign((size_t)nc, 0);
    g_compRep.assign((size_t)nc, -1);
    for (int c = 0; c < NLOC; ++c) {
        int cm = g_comp[c];
        if (cm < 0) continue;
        ++g_compSize[cm];
        if (g_compRep[cm] < 0) g_compRep[cm] = c;
    }
}

static void cell_bfs_update_min(int src, std::vector<int>& mind, std::vector<int>& dist, std::vector<int>& q) {
    std::fill(dist.begin(), dist.end(), -1);
    q.clear(); size_t head = 0;
    dist[src] = 0; q.push_back(src);
    while (head < q.size()) {
        int u = q[head++]; int du = dist[u];
        if (du < mind[u]) mind[u] = du;
        for (int o = 0; o < 4; ++o) {
            int v = fwd_cell(u, o);
            if (v >= 0 && dist[v] < 0) { dist[v] = du + 1; q.push_back(v); }
        }
    }
}

static void select_landmarks(int Kreq, Clock::time_point deadline) {
    g_landmarkCells.clear();
    if (F == 0 || Kreq <= 0) return;
    std::vector<int> mind(NLOC, INF);
    std::vector<int> dist(NLOC), q; q.reserve(1 << 16);

    long long MINCOMP = (long long)env_d("GAME_LM_MINCOMP", 1000);
    std::vector<int> order((size_t)g_ncomp);
    for (int i = 0; i < g_ncomp; ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](int a, int b) { return g_compSize[a] > g_compSize[b]; });
    for (int idx = 0; idx < (int)order.size() && (int)g_landmarkCells.size() < Kreq; ++idx) {
        int ci = order[idx];
        if (idx > 0 && g_compSize[ci] < MINCOMP) break;
        int rep = g_compRep[ci];
        if (rep >= 0) { g_landmarkCells.push_back(rep); cell_bfs_update_min(rep, mind, dist, q); }
    }

    while ((int)g_landmarkCells.size() < Kreq) {
        if (Clock::now() >= deadline) break;
        int best = -1, bd = 0;
        for (int fi = 0; fi < F; ++fi) {
            int c = g_freeCells[fi];
            int m = mind[c];
            if (m < INF && m > bd) { bd = m; best = c; }
        }
        if (best < 0) break;
        g_landmarkCells.push_back(best);
        cell_bfs_update_min(best, mind, dist, q);
    }
}

static void oriented_bfs(int Lcell, std::vector<uint16_t>& dist, std::vector<int>& q) {
    std::fill(dist.begin(), dist.end(), INF16);
    int Lfi = g_freeIdx[Lcell];
    if (Lfi < 0) return;
    q.clear(); size_t head = 0;
    int src = Lfi * 4 + 0;
    dist[src] = 0; q.push_back(src);
    while (head < q.size()) {
        int cur = q[head++];
        int fi = cur >> 2, o = cur & 3;
        int nd = (int)dist[cur] + 1;
        if (nd > 65534) nd = 65534;
        uint16_t nd16 = (uint16_t)nd;
        int t = g_fwdFi[(size_t)fi * 4 + o];
        if (t >= 0) { int ns = t * 4 + o; if (dist[ns] == INF16) { dist[ns] = nd16; q.push_back(ns); } }
        int cr = fi * 4 + ((o + 1) & 3);
        if (dist[cr] == INF16) { dist[cr] = nd16; q.push_back(cr); }
        int ccr = fi * 4 + ((o + 3) & 3);
        if (dist[ccr] == INF16) { dist[ccr] = nd16; q.push_back(ccr); }
    }
}

void build_once(int time_limit_ms, SharedEnvironment* env) {
    if (g_built) return;
    Clock::time_point t0 = Clock::now();
    double bud = env_d("GAME_ALT_BUD", 0.8);
    long budget_ms = (long)(std::max(1, time_limit_ms) * bud);
    Clock::time_point deadline = t0 + std::chrono::milliseconds(budget_ms);

    build_free_map(env);
    build_components();
    build_fwd_fi();

    int Kreq = (int)env_d("GAME_LANDMARKS", 48);
    if (Kreq < 0) Kreq = 0;
    select_landmarks(Kreq, deadline);
    int Klm = (int)g_landmarkCells.size();

    g_stride = Klm;
    g_K = 0;
    if (Klm > 0 && Sstates > 0) {
        g_df.assign((size_t)Sstates * (size_t)Klm, INF16);

        std::atomic<int> next{0};
        std::atomic<int> built{0};
        int hw = (int)std::thread::hardware_concurrency(); if (hw <= 0) hw = 4;
        { const char* e = getenv("GAME_THREADS"); if (e) { int v = atoi(e); if (v > 0) hw = v; } }
        int nt = std::min(hw, Klm);
        auto worker = [&]() {
            std::vector<uint16_t> dist((size_t)Sstates, INF16);
            std::vector<int> q; q.reserve(1 << 16);
            while (true) {
                if (Clock::now() >= deadline) break;
                int k = next.fetch_add(1, std::memory_order_relaxed);
                if (k >= Klm) break;
                oriented_bfs(g_landmarkCells[k], dist, q);
                for (int s = 0; s < Sstates; ++s)
                    g_df[(size_t)s * (size_t)g_stride + (size_t)k] = dist[s];
                built.fetch_add(1, std::memory_order_relaxed);
            }
        };
        std::vector<std::thread> th; th.reserve(nt);
        for (int t = 0; t < nt; ++t) th.emplace_back(worker);
        for (auto& x : th) x.join();
        g_K = built.load();
    }
    g_built = true;
}

int dist_oriented(int u_state, int v_state) {
    if (g_K <= 0) return 0;
    const uint16_t* ur = landmark_row(u_state);
    const uint16_t* vr = landmark_row(v_state);
    if (!ur || !vr) return 0;
    return alt_lb_row(ur, vr, g_K);
}

int dist_to_cell(int u_state, int v_cell) {
    if (u_state < 0 || u_state >= Sstates) return INF;
    int vfi = free_index(v_cell);
    if (vfi < 0) return INF;
    int u_cell = g_freeCells[u_state >> 2];
    if (g_comp[u_cell] != g_comp[v_cell]) return INF;
    if (g_K <= 0) return 0;
    const uint16_t* ur = landmark_row(u_state);
    if (!ur) return 0;
    int best = INF;
    for (int vo = 0; vo < 4; ++vo) {
        const uint16_t* vr = landmark_row(vfi * 4 + vo);
        int d = alt_lb_row(ur, vr, g_K);
        if (d < best) best = d;
    }
    return best;
}

struct TailEntry { long long tail; bool ok; };
static std::unordered_map<int, TailEntry> g_tail;

static long long task_tail(int task_id, const std::vector<int>& locs, int idx) {
    auto it = g_tail.find(task_id);
    if (it != g_tail.end()) return it->second.ok ? it->second.tail : INF;
    long long tot = 0; bool ok = true;
    for (int k = idx; k + 1 < (int)locs.size(); ++k) {
        int leg = INF;
        for (int so = 0; so < 4; ++so) {
            int s = state_of(locs[k], so);
            if (s < 0) continue;
            int d = dist_to_cell(s, locs[k + 1]);
            if (d < leg) leg = d;
        }
        if (leg >= INF) { ok = false; break; }
        tot += leg;
    }
    g_tail[task_id] = { tot, ok };
    return ok ? tot : INF;
}

long long chain_eta(int agent_cell, int agent_ori, int task_id, SharedEnvironment* env) {
    auto pit = env->task_pool.find(task_id);
    if (pit == env->task_pool.end()) return INF;
    const std::vector<int>& locs = pit->second.locations;
    int idx = pit->second.idx_next_loc;
    if (idx < 0 || idx >= (int)locs.size()) return INF;
    int s0 = state_of(agent_cell, (agent_ori >= 0 && agent_ori <= 3) ? agent_ori : 0);
    if (s0 < 0) return INF;
    int first = dist_to_cell(s0, locs[idx]);
    if (first >= INF) return INF;
    long long tail = task_tail(task_id, locs, idx);
    if (tail >= INF) return INF;
    return (long long)first + tail;
}

}

static const double DINF = 1e18;
static const int    BIGH = 1 << 29;

static SharedEnvironment* g_env = nullptr;
static int ROWS = 0, COLS = 0, NLOC = 0;
static int MOVE[4] = {0,0,0,0};
static std::vector<std::array<int,4>> g_fwd;

static std::vector<signed char> g_pref_dir;
static std::vector<uint8_t> g_open_lane_mask;

static inline bool freecell(int loc) { return loc >= 0 && loc < NLOC && g_env && g_env->map[loc] == 0; }

static void build_graph(SharedEnvironment* env) {
    g_env = env; ROWS = env->rows; COLS = env->cols; NLOC = ROWS * COLS;
    MOVE[0] = 1; MOVE[1] = COLS; MOVE[2] = -1; MOVE[3] = -COLS;
    g_fwd.assign(NLOC, std::array<int,4>{-1,-1,-1,-1});
    for (int loc = 0; loc < NLOC; ++loc) {
        if (env->map[loc] != 0) continue;
        int r = loc / COLS, c = loc % COLS;
        if (c + 1 < COLS && env->map[loc+1]    == 0) g_fwd[loc][0] = loc+1;
        if (r + 1 < ROWS && env->map[loc+COLS] == 0) g_fwd[loc][1] = loc+COLS;
        if (c - 1 >= 0   && env->map[loc-1]    == 0) g_fwd[loc][2] = loc-1;
        if (r - 1 >= 0   && env->map[loc-COLS] == 0) g_fwd[loc][3] = loc-COLS;
    }

    g_pref_dir.assign(NLOC, (signed char)-1);
    g_open_lane_mask.assign(NLOC, (uint8_t)0);
    for (int loc = 0; loc < NLOC; ++loc) {
        if (env->map[loc] != 0) continue;
        bool E = g_fwd[loc][0] != -1, S = g_fwd[loc][1] != -1, W = g_fwd[loc][2] != -1, N = g_fwd[loc][3] != -1;
        int deg = (int)E + (int)S + (int)W + (int)N;
        if (deg != 2) continue;
        int r = loc / COLS, c = loc % COLS;
        if (E && W && !S && !N)      g_pref_dir[loc] = (signed char)((r & 1) ? 2 : 0);
        else if (S && N && !E && !W) g_pref_dir[loc] = (signed char)((c & 1) ? 3 : 1);
    }
    for (int loc = 0; loc < NLOC; ++loc) {
        if (env->map[loc] != 0) continue;
        int r = loc / COLS, c = loc % COLS;
        if (r <= 0 || r + 1 >= ROWS || c <= 0 || c + 1 >= COLS) continue;
        bool open3 = true;
        for (int dr = -1; dr <= 1 && open3; ++dr)
            for (int dc = -1; dc <= 1; ++dc)
                if (env->map[(r + dr) * COLS + c + dc] != 0) {
                    open3 = false;
                    break;
                }
        if (!open3) continue;
        int hd = (r & 1) ? 2 : 0;
        int vd = (c & 1) ? 3 : 1;
        g_open_lane_mask[loc] = (uint8_t)((1u << hd) | (1u << vd));
    }
}

static inline int dir_to(int from, int to) {
    int diff = to - from;
    if (diff == 1)     return 0;
    if (diff == COLS)  return 1;
    if (diff == -1)    return 2;
    if (diff == -COLS) return 3;
    return -1;
}
static inline int turn_cost(int o1, int o2) { int d = (o1 - o2) & 3; return (d == 0) ? 0 : (d == 2 ? 2 : 1); }

static int ONEWAY_PEN = 0;
static int OPENLANE_PEN = 0;
static inline int oneway_pen_base(int cell, int dir) {
    if (cell < 0 || cell >= NLOC || dir < 0) return 0;
    if (OPENLANE_PEN > 0 && cell < (int)g_open_lane_mask.size()) {
        uint8_t mask = g_open_lane_mask[cell];
        if (mask != 0) {
            return (mask & (uint8_t)(1u << dir)) ? 0 : OPENLANE_PEN;
        }
    }
    if (ONEWAY_PEN <= 0) return 0;
    int p = g_pref_dir[cell];
    if (p < 0) return 0;
    if (dir == p) return 0;
    if (dir == ((p + 2) & 3)) return ONEWAY_PEN;
    return 0;
}

static std::mt19937 g_rng(12345);
static std::vector<int>  g_goal;
static std::vector<char> g_idle;
static std::vector<char> g_parked;
static std::vector<double> g_owscale;
static std::vector<std::array<const uint16_t*,4>> g_goalrow;
static std::vector<int>  g_stuck;
static std::vector<int>  g_prevgoal;
static std::vector<double> g_basep;
static int g_K = 0;
static double WTURN = 1.0;
static bool g_use_avoidw = true;

struct DCR { int loc; int state; };
static const int DONE = 0, NOT_DONE = 1;
static std::vector<State> prev_states, next_states;
static std::vector<int>   decision, prev_decision;
static std::vector<DCR>   decided;
static std::vector<int>   ids;
static std::vector<bool>  occupied;
static std::vector<bool>  checked;
static int num_steps_g = 1, horizon_g = 1;

static std::vector<std::vector<int>> g_path;
static std::vector<int>  g_path_goal;
static std::vector<int>  g_ppos;
static std::vector<int>  g_noprog;
static std::vector<int>  g_rpidx;
static unsigned g_rr = 0;
static long     g_last_replans = 0;
static const double PATH_OFFSET = 1e6;

struct ANode { int f, g, s; };
struct AStarScratch {
    std::vector<int>      g;
    std::vector<int>      par;
    std::vector<uint32_t> gen;
    uint32_t              curgen = 0;
    std::vector<ANode>    heap;
    std::vector<int>      rev;
    void init(size_t S) { g.assign(S, 0); par.assign(S, -1); gen.assign(S, 0u); curgen = 0; heap.clear(); rev.clear(); }
};
static std::vector<AStarScratch> g_scratch;

static inline double alt_h(int ai, int loc, int ori, int nb) {
    if (g_idle[ai] || g_parked[ai]) return (nb == loc) ? 0.0 : 1.0;
    const std::array<const uint16_t*,4>& grows = g_goalrow[ai];
    int sfi, so; double turn = 0.0, pen = 0.0;
    if (nb == loc) { sfi = oracle::free_index(loc); so = ori; }
    else {
        int dir = dir_to(loc, nb);
        if (dir < 0) return DINF;
        sfi = oracle::free_index(nb); so = dir;
        turn = (double)turn_cost(ori, dir);
        pen  = (double)oneway_pen_base(loc, dir) * g_owscale[ai];
    }
    if (sfi < 0) return DINF;
    const uint16_t* srow = oracle::landmark_row(sfi * 4 + so);
    if (!srow) return (nb == loc) ? 0.0 : 1.0;
    int h = BIGH;
    for (int vo = 0; vo < 4; ++vo) {
        const uint16_t* g = grows[vo];
        if (!g) continue;
        int d = oracle::alt_lb_row(srow, g, g_K);
        if (d < h) h = d;
    }
    if (h >= BIGH) return DINF;
    return turn * WTURN + (double)h + pen;
}

static inline double gp_h(int ai, int loc, int ori, int nb) {
    if (g_idle[ai] || g_parked[ai]) return (nb == loc) ? 0.0 : 1.0;
    const std::vector<int>& P = g_path[ai];
    if (!P.empty()) {
        int j = g_rpidx[ai];
        if (j >= 0 && j + 1 < (int)P.size() && P[j] == loc) {
            int nxt = P[j + 1];
            if (nb == nxt) {
                int dir = dir_to(loc, nxt);
                if (dir >= 0) return (double)turn_cost(ori, dir) * WTURN;
            }
            return PATH_OFFSET + alt_h(ai, loc, ori, nb);
        }
    }
    return alt_h(ai, loc, ori, nb);
}

struct Cand { int loc; double h; int hind; int tie; };

static bool causalPIBT(int curr, int higher) {
    int loc = prev_states[curr].location;
    int ori = prev_states[curr].orientation;
    int orien_fwd = g_fwd[loc][ori];
    if (higher == -1) occupied[loc] = true;

    struct Nbr { const std::array<const uint16_t*,4>* grows; int base; };
    std::array<Nbr, 4> nbrs; int nnb = 0;
    if (g_use_avoidw) {
        int fi_loc = oracle::free_index(loc);
        const uint16_t* cur_row = (fi_loc >= 0) ? oracle::landmark_row(fi_loc * 4 + ori) : nullptr;
        if (cur_row) {
            for (int o = 0; o < 4; ++o) {
                int nc = g_fwd[loc][o];
                if (nc < 0) continue;
                int j = prev_decision[nc];
                if (j < 0 || g_idle[j]) continue;
                const std::array<const uint16_t*,4>& gj = g_goalrow[j];
                int base = BIGH;
                for (int go = 0; go < 4; ++go) { const uint16_t* g = gj[go]; if (!g) continue;
                    int d = oracle::alt_lb_row(cur_row, g, g_K); if (d < base) base = d; }
                if (base >= BIGH) continue;
                nbrs[nnb++] = {&gj, base};
            }
        }
    }

    auto avoidw = [&](int cell, int vo) -> int {
        if (nnb == 0) return 0;
        int fi = oracle::free_index(cell);
        if (fi < 0) return 0;
        const uint16_t* srow = oracle::landmark_row(fi * 4 + vo);
        if (!srow) return 0;
        int cnt = 0;
        for (int n = 0; n < nnb; ++n) {
            const std::array<const uint16_t*,4>& gr = *nbrs[n].grows;
            int dv = BIGH;
            for (int go = 0; go < 4; ++go) { const uint16_t* g = gr[go]; if (!g) continue;
                int d = oracle::alt_lb_row(srow, g, g_K); if (d < dv) dv = d; }
            if (dv < nbrs[n].base) ++cnt;
        }
        return cnt;
    };

    std::vector<Cand> succ; succ.reserve(5);

    for (int o = 0; o < 4; ++o) { int nb = g_fwd[loc][o]; if (nb != -1) succ.push_back({nb, gp_h(curr, loc, ori, nb), avoidw(nb, o), (int)g_rng()}); }
    succ.push_back({loc, gp_h(curr, loc, ori, loc), avoidw(loc, ori), (int)g_rng()});

    std::sort(succ.begin(), succ.end(), [&](const Cand& a, const Cand& b) {
        if (a.h != b.h) return a.h < b.h;
        if (a.hind != b.hind) return a.hind < b.hind;
        bool af = (a.loc == orien_fwd), bf = (b.loc == orien_fwd);
        if (af != bf) return af;
        return a.tie < b.tie;
    });

    for (const Cand& nx : succ) {
        if (occupied[nx.loc] && !(higher == -1 && loc == nx.loc)) continue;
        if (decision[nx.loc] != -1) continue;
        if (higher != -1 && prev_decision[nx.loc] == higher) continue;
        next_states[curr] = State(nx.loc, -1, -1);
        decision[nx.loc] = curr;
        if (prev_decision[nx.loc] != -1 && next_states[prev_decision[nx.loc]].location == -1) {
            int lower = prev_decision[nx.loc];
            if (!causalPIBT(lower, curr)) continue;
        }
        return true;
    }
    next_states[curr] = State(loc, -1, -1);
    decision[loc] = curr;
    return false;
}

static Action to_action(const State& prev, int next_loc) {
    if (prev.location == next_loc) return Action::W;
    int dir = dir_to(prev.location, next_loc);
    if (dir == prev.orientation)           return Action::FW;
    if (dir == (prev.orientation + 1) % 4) return Action::CR;
    if (dir == (prev.orientation + 3) % 4) return Action::CCR;
    return Action::CR;
}

static bool move_check(int id, std::vector<Action>& acts) {
    if (checked[id] && acts[id] == Action::FW) return true;
    checked[id] = true;
    if (acts[id] != Action::FW) return false;
    int na = prev_decision[decided[id].loc];
    if (na == -1) return true;
    if (move_check(na, acts)) return true;
    acts[id] = Action::W;
    return false;
}

static State rollout(const State& s, Action a) {
    State n = s; n.timestep = s.timestep + 1;
    if (a == Action::CR)  { n.orientation = (s.orientation + 1) & 3; return n; }
    if (a == Action::CCR) { n.orientation = (s.orientation + 3) & 3; return n; }
    if (a == Action::FW)  { int f = g_fwd[s.location][s.orientation]; if (f != -1) n.location = f; }
    return n;
}

static inline double pot_to_go(int ai, int loc, int ori) {
    if (g_idle[ai]) return 0.0;
    int fi = oracle::free_index(loc);
    if (fi < 0) return DINF;
    const uint16_t* srow = oracle::landmark_row(fi * 4 + ori);
    if (!srow) return 0.0;
    const std::array<const uint16_t*,4>& grows = g_goalrow[ai];
    int h = BIGH;
    for (int vo = 0; vo < 4; ++vo) { const uint16_t* g = grows[vo]; if (!g) continue; int d = oracle::alt_lb_row(srow, g, g_K); if (d < h) h = d; }
    return (h >= BIGH) ? DINF : (double)h;
}

static bool astar_path(int start_cell, int start_ori, int goal_cell,
                       const std::array<const uint16_t*,4>& grows, int K,
                       long cap, double oneway_scale, std::vector<int>& outpath, AStarScratch& sc) {
    outpath.clear();
    if (start_cell == goal_cell) { outpath.push_back(start_cell); return true; }
    if (start_ori < 0 || start_ori > 3) start_ori = 0;
    if (++sc.curgen == 0) { std::fill(sc.gen.begin(), sc.gen.end(), 0u); sc.curgen = 1; }

    auto Hcell = [&](int cell, int ori) -> int {
        int fi = oracle::free_index(cell);
        if (fi < 0) return BIGH;
        const uint16_t* srow = oracle::landmark_row(fi * 4 + ori);
        if (!srow) return 0;
        int h = BIGH;
        for (int vo = 0; vo < 4; ++vo) { const uint16_t* g = grows[vo]; if (!g) continue;
            int d = oracle::alt_lb_row(srow, g, K); if (d < h) h = d; }
        return (h >= BIGH) ? 0 : h;
    };
    auto cmp = [](const ANode& a, const ANode& b) { return a.f > b.f; };

    int s0 = start_cell * 4 + start_ori;
    sc.g[s0] = 0; sc.par[s0] = -1; sc.gen[s0] = sc.curgen;
    int h0 = Hcell(start_cell, start_ori);
    sc.heap.clear();
    sc.heap.push_back({h0, 0, s0}); std::push_heap(sc.heap.begin(), sc.heap.end(), cmp);

    int best_s = s0, best_h = h0, goal_state = -1;
    long pops = 0;
    while (!sc.heap.empty()) {
        std::pop_heap(sc.heap.begin(), sc.heap.end(), cmp);
        ANode cur = sc.heap.back(); sc.heap.pop_back();
        int s = cur.s;
        if (sc.gen[s] != sc.curgen || cur.g != sc.g[s]) continue;
        int cell = s >> 2, ori = s & 3;
        int hh = cur.f - cur.g;
        if (hh < best_h) { best_h = hh; best_s = s; }
        if (cell == goal_cell) { goal_state = s; break; }
        if (++pops > cap) break;
        int ng = cur.g + 1;
        int nf = g_fwd[cell][ori];
        if (nf != -1) {
            int pen = oneway_pen_base(cell, ori);
            int ngf = ng + (pen > 0 ? (int)(pen * oneway_scale + 0.5) : 0);
            int ns = nf * 4 + ori;
            if (sc.gen[ns] != sc.curgen || ngf < sc.g[ns]) { sc.g[ns] = ngf; sc.par[ns] = s; sc.gen[ns] = sc.curgen;
                sc.heap.push_back({ngf + Hcell(nf, ori), ngf, ns}); std::push_heap(sc.heap.begin(), sc.heap.end(), cmp); } }
        for (int t = 0; t < 2; ++t) {
            int no = (t == 0) ? ((ori + 1) & 3) : ((ori + 3) & 3);
            int ns = cell * 4 + no;
            if (sc.gen[ns] != sc.curgen || ng < sc.g[ns]) { sc.g[ns] = ng; sc.par[ns] = s; sc.gen[ns] = sc.curgen;
                sc.heap.push_back({ng + Hcell(cell, no), ng, ns}); std::push_heap(sc.heap.begin(), sc.heap.end(), cmp); } }
    }

    int term = (goal_state != -1) ? goal_state : best_s;
    if (term == s0) return false;
    sc.rev.clear();
    for (int s = term, guard = 0; s != -1 && guard <= (int)sc.gen.size(); s = sc.par[s], ++guard) sc.rev.push_back(s);
    int prevc = -1;
    for (int i = (int)sc.rev.size() - 1; i >= 0; --i) { int c = sc.rev[i] >> 2; if (c != prevc) { outpath.push_back(c); prevc = c; } }
    return !outpath.empty();
}

static double window_progress(SharedEnvironment* env, int N, const std::vector<std::vector<Action>>& out) {
    double total = 0.0;
    for (int i = 0; i < N; ++i) {
        if (g_idle[i]) continue;
        State s = env->start_states[i];
        double sh = pot_to_go(i, s.location, s.orientation);
        if (sh >= DINF * 0.5) continue;
        for (Action a : out[i]) s = rollout(s, a);
        double eh = pot_to_go(i, s.location, s.orientation);
        if (eh >= DINF * 0.5) continue;
        total += sh - eh;
    }
    return total;
}

static void run_rollout(SharedEnvironment* env, int N, std::vector<double>& prio,
                        std::vector<std::vector<Action>>& out, std::chrono::steady_clock::time_point deadline) {
    std::vector<State> saved = env->start_states;
    int saved_t = env->curr_timestep;
    decided.assign(N, {-1, DONE});
    out.assign(N, {});
    for (int i = 0; i < N; ++i) g_rpidx[i] = g_ppos[i];
    for (int step = 0; step < horizon_g; ++step) {
        if (step >= num_steps_g && std::chrono::steady_clock::now() >= deadline) break;
        std::fill(decision.begin(), decision.end(), -1);
        std::fill(prev_decision.begin(), prev_decision.end(), -1);
        std::fill(occupied.begin(), occupied.end(), false);
        for (int i = 0; i < N; ++i) {
            prev_states[i] = env->start_states[i];
            {
                const std::vector<int>& P = g_path[i];
                if (!P.empty()) {
                    int cl = prev_states[i].location, j = g_rpidx[i], L = (int)P.size();
                    if (j < 0) j = 0; else if (j >= L) j = L - 1;
                    if (P[j] != cl) {
                        if (j + 1 < L && P[j + 1] == cl) ++j;
                        else if (j > 0 && P[j - 1] == cl) --j;
                    }
                    g_rpidx[i] = j;
                }
            }
            prev_decision[prev_states[i].location] = i;
            next_states[i] = State();
            if (decided[i].loc == -1) decided[i].loc = prev_states[i].location;
            if (prev_states[i].location == decided[i].loc) decided[i].state = DONE;
            if (decided[i].state == NOT_DONE) { decision[decided[i].loc] = i; next_states[i] = State(decided[i].loc, -1, -1); }
            if (!g_idle[i] && !g_parked[i]) prio[i] += 1.0;
        }
        std::sort(ids.begin(), ids.end(), [&](int a, int b) { return prio[a] > prio[b]; });
        for (int i : ids)
            if (decided[i].state != NOT_DONE && next_states[i].location == -1) causalPIBT(i, -1);
        std::vector<Action> step_act(N, Action::W);
        for (int id : ids) {
            if (next_states[id].location != -1) decision[next_states[id].location] = -1;
            if (next_states[id].location >= 0) decided[id] = {next_states[id].location, NOT_DONE};
            step_act[id] = to_action(prev_states[id], decided[id].loc);
            checked[id] = false;
        }
        for (int id = 0; id < N; ++id)
            if (!checked[id] && step_act[id] == Action::FW) move_check(id, step_act);
        if (step < num_steps_g)
            for (int i = 0; i < N; ++i) out[i].push_back(step_act[i]);
        std::vector<State> rolled(N);
        for (int i = 0; i < N; ++i) rolled[i] = rollout(env->start_states[i], step_act[i]);
        env->start_states = rolled; env->curr_timestep += 1;
    }
    env->start_states = saved; env->curr_timestep = saved_t;
}

void plan_initialize(int time_limit_ms, SharedEnvironment* env) {
    build_graph(env);
    oracle::build_once(time_limit_ms, env);
    g_K = oracle::num_landmarks();
    int N = env->num_of_agents;
    g_goal.assign(N, 0);
    g_idle.assign(N, 1);
    g_parked.assign(N, 0);
    g_owscale.assign(N, 1.0);
    g_goalrow.assign(N, std::array<const uint16_t*,4>{nullptr,nullptr,nullptr,nullptr});
    g_stuck.assign(N, 0);
    g_prevgoal.assign(N, -1);
    g_basep.assign(N, 0.0);
    g_path.assign(N, {});
    g_path_goal.assign(N, -1);
    g_ppos.assign(N, 0);
    g_noprog.assign(N, 0);
    g_rpidx.assign(N, 0);
    g_rr = 0;
    g_last_replans = 0;
    int nthr = (int)std::thread::hardware_concurrency(); if (nthr <= 0) nthr = 4;
    { const char* e = getenv("GAME_THREADS"); if (e) { int v = atoi(e); if (v > 0) nthr = v; } }
    g_scratch.clear(); g_scratch.resize((size_t)nthr);
    for (auto& sc : g_scratch) sc.init((size_t)4 * (size_t)NLOC);
    decision.assign(NLOC, -1);
    prev_decision.assign(NLOC, -1);
    occupied.assign(NLOC, false);
    prev_states.assign(N, State());
    next_states.assign(N, State());
    decided.assign(N, {-1, DONE});
    checked.assign(N, false);
    ids.resize(N);
    for (int i = 0; i < N; ++i) { ids[i] = i; g_basep[i] = (double)(g_rng() & 0xffff) / 65536.0; }
}

void plan(int time_limit, std::vector<std::vector<Action>>& actions, SharedEnvironment* env, int num_steps) {
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0) return;
    int N = env->num_of_agents;
    actions.assign(N, {});
    if (num_steps <= 0) return;
    if ((int)g_fwd.size() != NLOC || (int)g_goal.size() != N) plan_initialize(time_limit, env);
    g_K = oracle::num_landmarks();

    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    int lim = std::max(1, (int)(time_limit * cpu_scale()));

    WTURN = env_d("GAME_WTURN", 1.0);

    g_use_avoidw = (getenv("GAME_NO_AVOIDW") == nullptr);
    double DEGW  = env_d("GAME_DEGW", 1.0);
    double PROG  = env_d("GAME_PROG", 2.0);
    double IDLEP = env_d("GAME_IDLE", -1.0);
    double tbud  = env_d("GAME_TBUD", 0.85);
    ONEWAY_PEN   = (int)env_d("GAME_ONEWAY", 4.0); if (ONEWAY_PEN < 0) ONEWAY_PEN = 0;
    int OPENLANE_MIN = (int)env_d("GAME_OPEN_LANE_MIN_AGENTS", 1000.0);
    if (OPENLANE_MIN < 1) OPENLANE_MIN = 1;
    OPENLANE_PEN = (N >= OPENLANE_MIN) ? (int)env_d("GAME_OPEN_LANE", 2.0) : 0;
    if (OPENLANE_PEN < 0) OPENLANE_PEN = 0;
    double OWRELAX = env_d("GAME_ONEWAY_RELAX", 16.0);
    num_steps_g = num_steps;
    int hextra = (int)env_d("GAME_HEXTRA", 4);
    horizon_g = num_steps + (hextra > 0 ? hextra : 0);
    { const char* hv = getenv("GAME_HORIZON"); if (hv) { int h = atoi(hv); if (h > 0) horizon_g = h; } }
    if (horizon_g < num_steps) horizon_g = num_steps;
    int K = (int)env_d("GAME_K", 1); if (K < 1) K = 1;
    double KJIT = env_d("GAME_KJIT", 1.0);

    std::chrono::steady_clock::time_point deadline = t0 + std::chrono::milliseconds((long)(lim * tbud));

    if ((int)g_goalrow.size() != N) g_goalrow.assign(N, std::array<const uint16_t*,4>{nullptr,nullptr,nullptr,nullptr});
    if ((int)g_path.size() != N) {
        g_path.assign(N, {}); g_path_goal.assign(N, -1);
        g_ppos.assign(N, 0); g_noprog.assign(N, 0); g_rpidx.assign(N, 0);
    }
    if ((int)g_parked.size() != N) g_parked.assign(N, 0);
    if ((int)g_owscale.size() != N) g_owscale.assign(N, 1.0);

    for (int i = 0; i < N; ++i) {
        int loc = env->start_states[i].location;
        std::array<const uint16_t*,4>& grows = g_goalrow[i];
        grows.fill(nullptr);
        if (env->goal_locations[i].empty()) { g_idle[i] = 1; g_goal[i] = loc; continue; }
        int g = env->goal_locations[i].front().first;
        if (!freecell(g) || oracle::component(g) < 0 ||
            oracle::component(loc) != oracle::component(g)) {
            g_idle[i] = 1; g_goal[i] = loc; continue;
        }
        g_idle[i] = 0; g_goal[i] = g;
        int gfi = oracle::free_index(g);
        if (gfi < 0) { g_idle[i] = 1; g_goal[i] = loc; continue; }
        for (int vo = 0; vo < 4; ++vo) grows[vo] = oracle::landmark_row(gfi * 4 + vo);
    }

    double ATBUD = env_d("GAME_ASTAR_TBUD", 0.45);
    long   ACAP  = (long)env_d("GAME_ASTAR_CAP", 200000); if (ACAP <= 0) ACAP = (1L << 62);
    int    STALE = (int)env_d("GAME_STALE", 8); if (STALE < 1) STALE = 1;
    long   APER  = (long)env_d("GAME_ASTAR_PER", 1000000000L); if (APER < 0) APER = 0;
    std::chrono::steady_clock::time_point a_deadline = t0 + std::chrono::milliseconds((long)(lim * ATBUD));

    std::vector<int> need; need.reserve(N);
    for (int i = 0; i < N; ++i) {
        int loc = env->start_states[i].location;
        if (g_idle[i] || g_goal[i] == loc) {
            g_path[i].clear(); g_path_goal[i] = -1; g_ppos[i] = 0; g_noprog[i] = 0; continue;
        }
        std::vector<int>& P = g_path[i];
        bool located = false;
        if (!P.empty() && g_path_goal[i] == g_goal[i]) {
            int j = g_ppos[i], L = (int)P.size(), found = -1, fwdW = num_steps_g + 4;
            for (int d = 0; d <= fwdW && j + d < L; ++d) if (P[j + d] == loc) { found = j + d; break; }
            if (found < 0) for (int d = 1; d <= 2 && j - d >= 0; ++d) if (P[j - d] == loc) { found = j - d; break; }
            if (found >= 0) {
                if (found > g_ppos[i]) g_noprog[i] = 0; else g_noprog[i] += 1;
                g_ppos[i] = found; located = true;
            }
        }
        bool complete = (!P.empty() && P.back() == g_goal[i]);
        bool at_end   = located && g_ppos[i] + 1 >= (int)P.size();
        if (!located || g_noprog[i] >= STALE || (at_end && !complete)) need.push_back(i);
    }

    for (int i = 0; i < N; ++i)
        g_owscale[i] = (OWRELAX > 0.0) ? std::max(0.0, 1.0 - (double)g_noprog[i] / OWRELAX) : 1.0;

    g_last_replans = 0;
    if (!need.empty()) {
        int M = (int)need.size();
        unsigned start = g_rr % (unsigned)M;
        int nthr = (int)g_scratch.size(); if (nthr < 1) nthr = 1; if (nthr > M) nthr = M;
        std::atomic<int>  cursor{0};
        std::atomic<long> doneA{0};
        auto worker = [&](int tid) {
            AStarScratch& sc = g_scratch[tid];
            std::vector<int> tmp;
            while (true) {
                if (doneA.load(std::memory_order_relaxed) >= APER) break;
                int t = cursor.fetch_add(1, std::memory_order_relaxed);
                if (t >= M) break;
                if (std::chrono::steady_clock::now() >= a_deadline) break;
                int i = need[(start + (unsigned)t) % (unsigned)M];
                int loc = env->start_states[i].location;
                int ori = env->start_states[i].orientation; if (ori < 0) ori = 0;
                if (astar_path(loc, ori, g_goal[i], g_goalrow[i], g_K, ACAP, g_owscale[i], tmp, sc) && !tmp.empty()) {
                    g_path[i].swap(tmp);
                    g_path_goal[i] = g_goal[i]; g_ppos[i] = 0; g_noprog[i] = 0;
                } else {
                    g_path[i].clear(); g_path_goal[i] = -1; g_ppos[i] = 0; g_noprog[i] = 0;
                }
                doneA.fetch_add(1, std::memory_order_relaxed);
            }
        };
        if (nthr <= 1) worker(0);
        else {
            std::vector<std::thread> th; th.reserve((size_t)nthr);
            for (int t = 0; t < nthr; ++t) th.emplace_back(worker, t);
            for (auto& x : th) x.join();
        }
        long done = doneA.load();
        g_rr += (unsigned)done;
        g_last_replans = done;
    }

    std::vector<double> base(N);
    bool have_sched = ((int)env->curr_task_schedule.size() == N);
    for (int i = 0; i < N; ++i) {
        int loc = env->start_states[i].location;
        if (g_idle[i]) { g_stuck[i] = 0; base[i] = IDLEP + g_basep[i]; g_prevgoal[i] = g_goal[i]; continue; }
        if (g_goal[i] != g_prevgoal[i]) g_stuck[i] = 0;
        else                            g_stuck[i] += 1;
        int deg = 0; for (int o = 0; o < 4; ++o) if (g_fwd[loc][o] != -1) ++deg;
        double degb = (deg < 3) ? (3 - deg) : 0.0;
        int prog = 0;
        if (have_sched) { int s = env->curr_task_schedule[i];
            if (s >= 0) { auto it = env->task_pool.find(s); if (it != env->task_pool.end()) prog = it->second.idx_next_loc; } }
        base[i] = (double)g_stuck[i] + DEGW * degb + PROG * (double)std::min(prog, 4) + g_basep[i];
        g_prevgoal[i] = g_goal[i];
    }

    if (OPENLANE_PEN > 0) {
        double HEADON_BONUS = env_d("GAME_HEADON_LANE_PRIO", 2.0);
        if (HEADON_BONUS > 0.0) {
            std::vector<int> agent_at((size_t)NLOC, -1);
            for (int i = 0; i < N; ++i) {
                int loc = env->start_states[i].location;
                if (loc >= 0 && loc < NLOC) agent_at[loc] = i;
            }
            for (int i = 0; i < N; ++i) {
                int li = env->start_states[i].location;
                int oi = env->start_states[i].orientation;
                if (li < 0 || li >= NLOC || oi < 0 || oi > 3) continue;
                int lj = g_fwd[li][oi];
                if (lj < 0) continue;
                int j = agent_at[lj];
                if (j <= i || env->start_states[j].orientation != ((oi + 2) & 3)) continue;
                uint8_t mi = g_open_lane_mask[li], mj = g_open_lane_mask[lj];
                if (mi == 0 || mj == 0) continue;
                bool ci = (mi & (uint8_t)(1u << oi)) != 0;
                bool cj = (mj & (uint8_t)(1u << ((oi + 2) & 3))) != 0;
                if (ci != cj) base[ci ? i : j] += HEADON_BONUS;
            }
        }
    }

    std::fill(g_parked.begin(), g_parked.end(), (char)0);
    int THROTTLE = (int)env_d("GAME_THROTTLE", 8);
    if (THROTTLE > 0) {
        int TG = (int)env_d("GAME_THROTTLE_GRID", 32); if (TG < 1) TG = 1;
        int TMIN = (int)env_d("GAME_THROTTLE_MIN", 2); if (TMIN < 1) TMIN = 1;
        int GR = (ROWS + TG - 1) / TG, GC = (COLS + TG - 1) / TG;
        std::vector<std::vector<int>> jam((size_t)GR * (size_t)GC);
        for (int i = 0; i < N; ++i) {
            if (g_idle[i] || g_noprog[i] < TMIN) continue;
            int loc = env->start_states[i].location;
            int gi = (loc / COLS) / TG, gj = (loc % COLS) / TG;
            if (gi < 0 || gi >= GR || gj < 0 || gj >= GC) continue;
            jam[(size_t)gi * GC + gj].push_back(i);
        }
        for (auto& b : jam) {
            if ((int)b.size() <= THROTTLE) continue;
            std::sort(b.begin(), b.end(), [&](int a, int c) { return base[a] > base[c]; });
            for (int k = THROTTLE; k < (int)b.size(); ++k) { int a = b[k]; g_parked[a] = 1; base[a] = IDLEP + g_basep[a]; }
        }
    }

    std::vector<std::vector<Action>> cand;
    double best_score = -DINF;
    std::chrono::steady_clock::duration max_rdur = std::chrono::steady_clock::duration::zero();
    for (int k = 0; k < K; ++k) {
        if (k > 0 && std::chrono::steady_clock::now() + max_rdur > deadline) break;
        std::vector<double> prio = base;
        if (k > 0) {
            std::mt19937 jr(7919u * (unsigned)(k + 1));
            std::uniform_real_distribution<double> jd(0.0, KJIT);
            for (int i = 0; i < N; ++i) prio[i] += jd(jr);
        }
        std::chrono::steady_clock::time_point rs = std::chrono::steady_clock::now();
        run_rollout(env, N, prio, cand, deadline);
        std::chrono::steady_clock::duration rdur = std::chrono::steady_clock::now() - rs;
        if (rdur > max_rdur) max_rdur = rdur;
        double score = window_progress(env, N, cand);
        if (k == 0 || score > best_score) { best_score = score; actions.swap(cand); }
    }
    if (actions.empty()) actions.assign(N, std::vector<Action>(1, Action::W));

}

}
