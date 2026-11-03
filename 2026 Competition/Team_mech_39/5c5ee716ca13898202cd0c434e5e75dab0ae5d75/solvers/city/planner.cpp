#include "city/planner.hpp"
#include "Tasks.h"
#include "States.h"
#include "planner.h"

#include <vector>
#include <array>
#include <cstdint>
#include <queue>
#include <map>
#include <functional>
#include <algorithm>
#include <numeric>
#include <thread>
#include <atomic>
#include <random>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdio>

namespace city_map {
namespace {

constexpr uint32_t DEPTH = 5;
constexpr uint32_t PENALTY_WEIGHT = 200;
constexpr uint32_t OK_WEIGHT = 20;
constexpr uint32_t INVALID_DIST = 0;
constexpr uint32_t NOBODY = 0xFFFFFFFFu;
constexpr uint32_t MULTI  = 0xFFFFFFFEu;
constexpr uint16_t UNREACH = 0xFFFF;

using Op    = std::array<Action, DEPTH>;
using EPath = std::array<uint32_t, DEPTH>;
using Clock = std::chrono::steady_clock;

inline double env_double(const char* k, double d) { const char* v = std::getenv(k); return v ? std::atof(v) : d; }
inline int    env_int(const char* k, int d)       { const char* v = std::getenv(k); return v ? std::atoi(v) : d; }
inline bool   env_flag(const char* k, bool d)      { const char* v = std::getenv(k); return v ? (std::atoi(v) != 0) : d; }

int G_THREADS = 32;
bool G_PLAN_DEFAULT = false;

int ROWS = 0, COLS = 0;
uint32_t MAPSZ = 0;
std::vector<char> FREE;
uint32_t FREE_COUNT = 0;

std::vector<float> HEAT;
double G_CONG_W = 0.0;
double G_ROTPEN = 0.0;
double G_ROTFLIP = 0.0;

bool   G_LG = false;
int    G_LG_WINDOW = 20;
double G_LG_ALPHA = 5.0;
int    G_LG_ITERS = 7;
double G_LG_W = 1.0;
int    G_LG_KPAD = 0;
double G_LG_PHI = 0.0;
double G_LG_PSOFT = 0.0;
std::vector<uint32_t> G_GUIDE_CELL;

inline bool is_free(uint32_t pos) { return pos < FREE.size() && FREE[pos]; }

inline uint32_t forward_cell(uint32_t pos, uint32_t dir) {
    uint32_t x = (pos - 1) / COLS, y = (pos - 1) % COLS;
    if (dir == 0) { if (y + 1 >= (uint32_t)COLS) return 0; y++; }
    else if (dir == 1) { if (x + 1 >= (uint32_t)ROWS) return 0; x++; }
    else if (dir == 2) { if (y == 0) return 0; y--; }
    else { if (x == 0) return 0; x--; }
    return x * COLS + y + 1;
}

std::vector<std::array<std::array<uint32_t, 4>, 4>> GG;

void gg_default() {
    GG.assign(MAPSZ, std::array<std::array<uint32_t, 4>, 4>{});
    for (uint32_t p = 0; p < MAPSZ; p++)
        for (int d = 0; d < 4; d++)
            for (int a = 0; a < 4; a++) GG[p][d][a] = 1;
}

void gg_one_way_grid() {
    for (int x = 0; x < ROWS; x++)
        for (int y = 0; y < COLS; y++) {
            uint32_t pos = (uint32_t)x * COLS + y + 1;
            if (x & 1) { GG[pos][0][0] = PENALTY_WEIGHT; GG[pos][2][0] = OK_WEIGHT; }
            else       { GG[pos][2][0] = PENALTY_WEIGHT; GG[pos][0][0] = OK_WEIGHT; }
        }
    for (int y = 0; y < COLS; y++)
        for (int x = 0; x < ROWS; x++) {
            uint32_t pos = (uint32_t)x * COLS + y + 1;
            if (y & 1) { GG[pos][1][0] = PENALTY_WEIGHT; GG[pos][3][0] = OK_WEIGHT; }
            else       { GG[pos][3][0] = PENALTY_WEIGHT; GG[pos][1][0] = OK_WEIGHT; }
        }
}

void gg_map_profile() {
    uint32_t mask = 0b10100101;
    for (int y = 0; y < COLS; y++) {
        int bit = y % 8;
        for (int x = 0; x < ROWS; x++) {
            uint32_t pos = (uint32_t)x * COLS + y + 1;
            if ((mask >> bit) & 1) { GG[pos][1][0] = PENALTY_WEIGHT; GG[pos][3][0] = OK_WEIGHT; }
            else                   { GG[pos][3][0] = PENALTY_WEIGHT; GG[pos][1][0] = OK_WEIGHT; }
        }
    }
    auto band = [&](int lo, int hi) {
        if (lo < 0) lo = 0;
        if (hi > ROWS - 1) hi = ROWS - 1;
        for (int x = lo; x <= hi; x++)
            for (int y = 0; y < COLS; y++) {
                uint32_t pos = (uint32_t)x * COLS + y + 1;
                for (int d = 0; d < 4; d++) GG[pos][d][0] += 1;
            }
    };

    band((int)(ROWS * 0.0214 + 0.5), (int)(ROWS * 0.0714 + 0.5));
    band((int)(ROWS * 0.8929 + 0.5), (int)(ROWS * 0.9786 + 0.5));
}

std::vector<std::array<uint32_t, 4>> POS2NODE;
std::vector<uint32_t> NODE_POS;
std::vector<uint8_t>  NODE_DIR;
std::vector<std::array<uint32_t, 4>> TONODE, TOEDGE, WEIGHT;
std::vector<uint32_t> POS2ZIP, ZIP2POS;
uint32_t NODES = 0, ZIPES = 0, EDGES = 0;

inline uint32_t node_of(uint32_t pos, uint32_t dir) { return POS2NODE[pos][dir]; }
inline uint32_t to_node(uint32_t node, uint32_t action) { return TONODE[node][action]; }

void build_graph() {
    POS2NODE.assign(MAPSZ, {0, 0, 0, 0});
    NODE_POS.assign(1, 0); NODE_DIR.assign(1, 0);
    POS2ZIP.assign(MAPSZ, 0); ZIP2POS.assign(1, 0);
    for (uint32_t pos = 1; pos < MAPSZ; pos++) {
        if (!is_free(pos)) continue;
        POS2ZIP[pos] = (uint32_t)ZIP2POS.size();
        ZIP2POS.push_back(pos);
        for (uint32_t dir = 0; dir < 4; dir++) {
            POS2NODE[pos][dir] = (uint32_t)NODE_POS.size();
            NODE_POS.push_back(pos);
            NODE_DIR.push_back((uint8_t)dir);
        }
    }
    NODES = (uint32_t)NODE_POS.size();
    ZIPES = (uint32_t)ZIP2POS.size();
    TONODE.assign(NODES, {0, 0, 0, 0});
    TOEDGE.assign(NODES, {0, 0, 0, 0});
    WEIGHT.assign(NODES, {0, 0, 0, 0});
    std::map<std::pair<uint32_t, uint32_t>, uint32_t> edges;
    for (uint32_t node = 1; node < NODES; node++) {
        uint32_t pos = NODE_POS[node], dir = NODE_DIR[node];
        for (uint32_t action = 0; action < 4; action++) {
            uint32_t topos, todir;
            if (action == 0) { topos = forward_cell(pos, dir); todir = dir; if (!topos || !is_free(topos)) continue; }
            else if (action == 1) { topos = pos; todir = (dir + 1) & 3; }
            else if (action == 2) { topos = pos; todir = (dir + 3) & 3; }
            else { topos = pos; todir = dir; }
            TONODE[node][action] = node_of(topos, todir);
            WEIGHT[node][action] = GG[pos][dir][action];
            if (topos == pos) continue;
            uint32_t a = pos, b = topos;
            if (a > b) std::swap(a, b);
            auto it = edges.find({a, b});
            uint32_t eid;
            if (it == edges.end()) { eid = (uint32_t)edges.size() + 1; edges[{a, b}] = eid; }
            else eid = it->second;
            TOEDGE[node][action] = eid;
        }
    }
    EDGES = (uint32_t)edges.size() + 1;
}

std::vector<std::vector<uint16_t>> HM;

void hm_build_one(uint32_t source) {
    std::vector<uint16_t>& dists = HM[source];
    dists.assign(NODES, UNREACH);
    std::vector<char> visited(NODES, 0);
    std::priority_queue<std::pair<uint32_t, uint32_t>,
                        std::vector<std::pair<uint32_t, uint32_t>>, std::greater<>> heap;
    for (uint32_t dir = 0; dir < 4; dir++) heap.push({0u, node_of(source, dir)});
    while (!heap.empty()) {
        auto [d, node] = heap.top();
        heap.pop();
        if (visited[node]) continue;
        visited[node] = 1;
        dists[node] = (uint16_t)d;

        for (uint32_t action = 0; action < 3; action++) {
            uint32_t to = 0;
            if (action == 0) {
                to = to_node(node, 1);
                to = to_node(to, 1);
                to = to_node(to, 0);
                if (to) { to = to_node(to, 1); to = to_node(to, 1); }
            } else if (action == 1) {
                to = to_node(node, 2);
            } else {
                to = to_node(node, 1);
            }
            if (to && !visited[to]) {
                uint32_t nd = d + WEIGHT[to][action];
                if (dists[to] > nd) { dists[to] = (uint16_t)nd; heap.push({nd, to}); }
            }
        }
    }
}

void hm_build() {
    HM.assign(MAPSZ, {});
    std::atomic<uint32_t> cur{1};
    auto work = [&]() {
        uint32_t pos;
        while ((pos = cur.fetch_add(1)) < MAPSZ)
            if (is_free(pos)) hm_build_one(pos);
    };
    std::vector<std::thread> th;
    int nthr = std::max(1, G_THREADS);
    for (int k = 0; k < nthr; k++) th.emplace_back(work);
    for (auto& t : th) t.join();
}

inline uint32_t hm_get(uint32_t source_node, uint32_t target_cell) {
    if (!target_cell || target_cell >= HM.size()) return INVALID_DIST;
    const std::vector<uint16_t>& v = HM[target_cell];
    if (v.empty() || source_node >= v.size()) return UNREACH;
    return v[source_node];
}

std::vector<Op> OPS;
std::vector<uint32_t> OPDEPTH;
std::vector<int> OPROT, OPFLIP;

void build_operations() {

    static const char* TOKENS =
        "WWWWW RRWWF RRWFW RWWWF CWWWF RRFWW RRWFF RRFRF RRFCF RWWFW "
        "CWWFW RRFWF WWWWF RWFWW RWWFF CWFWW CWWFF RWFRF RWFCF CWFRF "
        "CWFCF RRFFW WWWFW RFRWF RFCWF RFWWW RWFWF CFRWF CFCWF CFWWW "
        "CWFWF RRFFF WWFWW WWWFF RFRFW RFCFW RFWWF RWFFW CFRFW CFCFW "
        "CFWWF CWFFW WWFRF WWFCF WFRWF WFCWF WFWWW WWFWF RFRFF RFCFF "
        "RFWFW RWFFF CFRFF CFCFF CFWFW CWFFF FRWWF FCWWF FWWWW WFRFW "
        "WFCFW WFWWF WWFFW RFFWW RFWFF CFFWW CFWFF FRWFW FCWFW RFFRF "
        "RFFCF CFFRF CFFCF FWWWF WFRFF WFCFF WFWFW WWFFF RFFWF CFFWF "
        "FRFWW FRWFF FCFWW FCWFF FRFRF FRFCF FCFRF FCFCF FWWFW WFFWW "
        "WFWFF RFFFW CFFFW WFFRF WFFCF FRFWF FCFWF FWFWW FWWFF WFFWF "
        "FWFRF FWFCF RFFFF CFFFF FRFFW FCFFW FFRWF FFCWF FFWWW FWFWF "
        "WFFFW FRFFF FCFFF FFRFW FFCFW FFWWF FWFFW WFFFF FFRFF FFCFF "
        "FFWFW FWFFF FFFWW FFWFF FFFRF FFFCF FFFWF FFFFW FFFFF";
    OPS.clear();
    const char* p = TOKENS;
    while (*p) {
        while (*p == ' ') p++;
        if (!*p) break;
        Op op;
        for (uint32_t d = 0; d < DEPTH; d++) {
            char c = *p ? *p : 'W';
            op[d] = (c == 'F') ? Action::FW : (c == 'R') ? Action::CR
                  : (c == 'C') ? Action::CCR : Action::W;
            if (*p) p++;
        }
    OPS.push_back(op);
    }
    OPDEPTH.assign(OPS.size(), 3);
    for (size_t i = 0; i < OPS.size(); i++) {
        uint32_t d = DEPTH;
        while (d > 0 && OPS[i][d - 1] == Action::W) d--;
        OPDEPTH[i] = (d <= 3) ? 3 : (d == 4) ? 4 : 5;
    }
    OPROT.assign(OPS.size(), 0); OPFLIP.assign(OPS.size(), 0);
    for (size_t i = 0; i < OPS.size(); i++) {
        int rot = 0, flip = 0; Action pr = Action::W;
        for (uint32_t d = 0; d < DEPTH; d++) {
            Action a = OPS[i][d];
            if (a == Action::CR || a == Action::CCR) {
                rot++;
                if ((pr == Action::CR && a == Action::CCR) || (pr == Action::CCR && a == Action::CR)) flip++;
                pr = a;
            } else if (a == Action::FW) pr = Action::W;
        }
        OPROT[i] = rot; OPFLIP[i] = flip;
    }
}

std::vector<std::vector<EPath>> OMAP_NODES, OMAP_EDGES, OMAP_POSES;

void omap_build_one(uint32_t node) {
    std::vector<EPath>& nd = OMAP_NODES[node];
    std::vector<EPath>& ed = OMAP_EDGES[node];
    std::vector<EPath>& po = OMAP_POSES[node];
    nd.resize(OPS.size()); ed.resize(OPS.size()); po.resize(OPS.size());
    for (uint32_t oi = 0; oi < OPS.size(); oi++) {
        EPath np{}, ep{}, pp{};
        bool ok = (node != 0);
        uint32_t cur = node;
        if (ok)
            for (uint32_t d = 0; d < DEPTH; d++) {
                uint32_t a = (uint32_t)OPS[oi][d];
                uint32_t tn = to_node(cur, a);
                if (!tn) { ok = false; break; }
                np[d] = tn; ep[d] = TOEDGE[cur][a]; pp[d] = POS2ZIP[NODE_POS[tn]];
                cur = tn;
            }
        if (!ok) { np = EPath{}; ep = EPath{}; pp = EPath{}; }
        nd[oi] = np; ed[oi] = ep; po[oi] = pp;
    }
}

void omap_build() {
    OMAP_NODES.assign(NODES, {});
    OMAP_EDGES.assign(NODES, {});
    OMAP_POSES.assign(NODES, {});
    std::atomic<uint32_t> cur{0};
    auto work = [&]() {
        uint32_t n;
        while ((n = cur.fetch_add(1)) < NODES) omap_build_one(n);
    };
    std::vector<std::thread> th;
    int nthr = std::max(1, G_THREADS);
    for (int k = 0; k < nthr; k++) th.emplace_back(work);
    for (auto& t : th) t.join();
}

inline bool op_valid(uint32_t node, uint32_t op) { return OMAP_POSES[node][op][0] > 0; }

struct Robot {
    uint32_t node = 0;
    uint32_t target = 0;
    uint32_t priority = NOBODY;
    bool     opened = false;
};
std::vector<Robot> ROBOTS;
inline bool robot_disabled(const Robot& rb) { return rb.priority == NOBODY; }

void robots_update(SharedEnvironment* env) {
    const int N = env->num_of_agents;
    if ((int)ROBOTS.size() != N) ROBOTS.assign(N, Robot{});
    for (int r = 0; r < N; r++) {
        const State& s = env->curr_states[r];
        uint32_t node = 0;
        if (s.location >= 0 && s.orientation >= 0 && s.orientation < 4 && is_free((uint32_t)s.location + 1))
            node = node_of((uint32_t)s.location + 1, (uint32_t)s.orientation);
        ROBOTS[r].node = node;
        ROBOTS[r].target = 0;
        ROBOTS[r].priority = NOBODY;
        ROBOTS[r].opened = false;
        auto it = env->task_pool.find(env->curr_task_schedule[r]);
        if (it == env->task_pool.end()) continue;
        const Task& task = it->second;
        if (task.idx_next_loc < 0 || task.idx_next_loc >= (int)task.locations.size()) continue;
        ROBOTS[r].opened = (task.idx_next_loc > 0);
        uint32_t pr_node = node, chain = 0;
        for (size_t i = task.idx_next_loc; i < task.locations.size(); i++) {
            uint32_t tcell = (uint32_t)task.locations[i] + 1;
            chain += hm_get(pr_node, tcell);
            pr_node = node_of(tcell, 0);
        }
        ROBOTS[r].target = (uint32_t)task.locations[task.idx_next_loc] + 1;
        ROBOTS[r].priority = chain;
    }

    double active_ratio = env_double("MAZE_ACTIVE_RATIO", 0.9);
    int max_active = (int)(active_ratio * (double)N);
    if (max_active > 0 && max_active < N) {
        std::vector<std::pair<uint32_t, int>> ids;
        ids.reserve(N);
        for (int r = 0; r < N; r++) ids.emplace_back(ROBOTS[r].priority, r);
        std::sort(ids.begin(), ids.end());
        int budget = max_active;
        for (auto& pr : ids) {
            int r = pr.second;
            if (!ROBOTS[r].target) continue;
            if (ROBOTS[r].opened) { if (budget > 0) budget--; continue; }
            if (budget > 0) budget--;
            else { ROBOTS[r].priority = NOBODY; ROBOTS[r].target = 0; }
        }
    }
}

void compute_lg(const std::vector<Robot>& robots) {
    const int N = (int)robots.size();
    G_GUIDE_CELL.assign(N, 0);
    if (!G_LG || N <= 0) return;
    const int W = std::max(1, G_LG_WINDOW);
    const int ITERS = std::max(1, G_LG_ITERS);
    const double ALPHA = G_LG_ALPHA;

    static std::vector<std::vector<int>> occ;
    static std::vector<std::vector<uint32_t>> used;
    if ((int)occ.size() != W + 1 || (occ.size() && occ[0].size() != (size_t)MAPSZ)) {
        occ.assign(W + 1, std::vector<int>(MAPSZ, 0));
        used.assign(W + 1, {});
    } else {
        for (int t = 1; t <= W; t++) { for (uint32_t c : used[t]) occ[t][c] = 0; used[t].clear(); }
    }

    auto valid = [&](int r) { return !(robot_disabled(robots[r]) || !robots[r].node || !robots[r].target); };

    std::vector<int> order(N);
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        bool va = valid(a), vb = valid(b);
        if (va != vb) return va;
        return robots[a].priority < robots[b].priority;
    });

    std::vector<std::vector<uint32_t>> gpath(N);
    for (int r = 0; r < N; r++) gpath[r].assign(W, 0);

    auto add_path = [&](int r, int sign) {
        for (int t = 1; t <= W; t++) {
            uint32_t cell = gpath[r][t - 1];
            if (!cell) continue;
            int tend = t + G_LG_KPAD; if (tend > W) tend = W;
            for (int tt = t; tt <= tend; tt++) {
                if (sign > 0 && occ[tt][cell] == 0) used[tt].push_back(cell);
                occ[tt][cell] += sign;
                if (occ[tt][cell] < 0) occ[tt][cell] = 0;
            }
        }
    };
    const int WP = W + 1;
    const size_t SZ = (size_t)NODES * (size_t)WP;
    static std::vector<uint32_t> stcl, stg2, stpar2;
    static std::vector<int64_t> stgd;
    static std::vector<uint32_t> seq;
    static uint32_t stgen = 0;
    if (stcl.size() != SZ) { stcl.assign(SZ, 0); stg2.assign(SZ, 0); stpar2.assign(SZ, 0); stgd.assign(SZ, 0); }
    if ((int)seq.size() < WP) seq.assign(WP, 0);
    auto plan_one = [&](int r) {
        uint32_t start = robots[r].node, target = robots[r].target;
        for (int t = 0; t < W; t++) gpath[r][t] = 0;
        if (!start || !target) return;
        stgen++;
        std::priority_queue<std::pair<int64_t, uint32_t>, std::vector<std::pair<int64_t, uint32_t>>, std::greater<std::pair<int64_t, uint32_t>>> pq;
        uint32_t sidx = start * (uint32_t)WP;
        stg2[sidx] = stgen; stgd[sidx] = 0; stpar2[sidx] = 0;
        int64_t h0 = (int64_t)hm_get(start, target); if (h0 == (int64_t)UNREACH) h0 = 1000000;
        pq.push({h0, sidx});
        uint32_t bestNode = start; int bestT = 0; int64_t bestF = h0;
        while (!pq.empty()) {
            uint32_t idx = pq.top().second; pq.pop();
            if (stcl[idx] == stgen) continue;
            stcl[idx] = stgen;
            uint32_t node = idx / (uint32_t)WP; int t = (int)(idx % (uint32_t)WP);
            int64_t g = stgd[idx];
            int64_t hh = (int64_t)hm_get(node, target); if (hh == (int64_t)UNREACH) hh = 1000000;
            int64_t ff = g + hh;
            if (ff < bestF || (ff == bestF && t > bestT)) { bestF = ff; bestNode = node; bestT = t; }
            if (NODE_POS[node] == target || t >= W) continue;
            int nt = t + 1; int occt = nt <= W ? nt : W;
            for (int a = 0; a < 5; a++) {
                uint32_t nn; int64_t wcost;
                if (a < 4) { nn = to_node(node, (uint32_t)a); wcost = (int64_t)WEIGHT[node][a]; }
                else { nn = node; wcost = 1; }
                if (!nn) continue;
                uint32_t cell = NODE_POS[nn];
                double soft_oc = (double)occ[occt][cell];
                int64_t step = wcost + (int64_t)std::llround(ALPHA * soft_oc + G_LG_PSOFT * G_LG_PHI * soft_oc * soft_oc);
                if (step < 1) step = 1;
                int64_t ng = g + step;
                uint32_t nidx = nn * (uint32_t)WP + (uint32_t)nt;
                if (stg2[nidx] != stgen || ng < stgd[nidx]) {
                    stg2[nidx] = stgen; stgd[nidx] = ng; stpar2[nidx] = node;
                    int64_t nh = (int64_t)hm_get(nn, target); if (nh == (int64_t)UNREACH) nh = 1000000;
                    pq.push({ng + nh, nidx});
                }
            }
        }
        uint32_t cur = bestNode; int t = bestT;
        while (t > 0) { seq[t] = cur; cur = stpar2[cur * (uint32_t)WP + (uint32_t)t]; t--; }
        seq[0] = start;
        for (int tt = 1; tt <= W; tt++) {
            uint32_t nd = (tt <= bestT) ? seq[tt] : bestNode;
            gpath[r][tt - 1] = NODE_POS[nd];
        }
    };

    for (int oi = 0; oi < N; oi++) { int r = order[oi]; if (valid(r)) { plan_one(r); add_path(r, +1); } }
    for (int iter = 1; iter < ITERS; iter++)
        for (int oi = 0; oi < N; oi++) { int r = order[oi]; if (valid(r)) { add_path(r, -1); plan_one(r); add_path(r, +1); } }
    for (int r = 0; r < N; r++) if (valid(r)) G_GUIDE_CELL[r] = gpath[r][0];
}

struct Shared {
    const std::vector<Robot>& robots;
    Clock::time_point end_time;
    int N;
    std::vector<std::vector<int64_t>> metric;
    std::vector<std::array<std::vector<uint32_t>, DEPTH + 1>> by_depth;
    std::vector<uint32_t> order;
    std::vector<double> power;

    Shared(const std::vector<Robot>& rb, Clock::time_point end) : robots(rb), end_time(end), N((int)rb.size()) { build(); }

    int64_t metric_impl(uint32_t r, uint32_t op) const {
        const Op& o = OPS[op];
        const EPath& path = OMAP_NODES[robots[r].node][op];
        uint32_t target = robots[r].target;
        int64_t dist = hm_get(path[DEPTH - 1], target);
        if (o[DEPTH - 1] == Action::W) {
            uint32_t node = path[DEPTH - 2];
            dist = std::min(dist, (int64_t)hm_get(to_node(node, 1), target));
            dist = std::min(dist, (int64_t)hm_get(to_node(node, 2), target));
            if (o[DEPTH - 2] == Action::W) {
                uint32_t to = to_node(to_node(node, 1), 1);
                dist = std::min(dist, (int64_t)hm_get(to, target));
            }
        }
        for (uint32_t d = 0; d < DEPTH; d++)
            if (NODE_POS[path[d]] == target) dist = -(int64_t)d;

        if (G_LG && op != 0 && r < (uint32_t)G_GUIDE_CELL.size() && G_GUIDE_CELL[r]) {
            if (NODE_POS[path[0]] != G_GUIDE_CELL[r])
                dist += (int64_t)std::llround(G_LG_W * (std::abs((double)dist) + 1.0));
        }

        double cong = 0.0;
        if (G_CONG_W != 0.0) {
            for (uint32_t d = 0; d < DEPTH; d++) cong += (double)HEAT[NODE_POS[path[d]]];
            cong *= G_CONG_W;
        }
        double rp = (op < OPROT.size()) ? (G_ROTPEN * OPROT[op] + G_ROTFLIP * OPFLIP[op]) : 0.0;
        dist = (int64_t)std::llround(((double)dist + cong + rp) * 50.0) - (int64_t)op;
        if (robot_disabled(robots[r])) dist = (int64_t)op;
        return dist;
    }

    void build() {
        int nthr = std::max(1, G_THREADS);
        metric.assign(N, std::vector<int64_t>(OPS.size(), 0));
        {
            std::atomic<int> cur{0};
            auto work = [&]() {
                int r;
                while ((r = cur.fetch_add(1)) < N) {
                    uint32_t node = robots[r].node;
                    if (!node) continue;
                    for (uint32_t op = 0; op < OPS.size(); op++)
                        if (op_valid(node, op)) metric[r][op] = metric_impl(r, op);
                }
            };
            std::vector<std::thread> th;
            for (int k = 0; k < nthr; k++) th.emplace_back(work);
            for (auto& t : th) t.join();
        }

        power.assign(N, 0.0);
        for (int r = 0; r < N; r++) power[r] = robot_disabled(robots[r]) ? 0.0 : 1.0;
        order.resize(N);
        std::iota(order.begin(), order.end(), 0);
        std::stable_sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
            if (power[a] != power[b]) return power[a] > power[b];
            return a > b;
        });
        {
            by_depth.assign(N, {});
            std::atomic<int> cur{0};
            auto work = [&]() {
                int r;
                while ((r = cur.fetch_add(1)) < N) {
                    uint32_t node = robots[r].node;
                    if (!node) continue;
                    std::vector<std::pair<int64_t, uint32_t>> steps;
                    for (uint32_t op = 1; op < OPS.size(); op++)
                        if (op_valid(node, op)) steps.emplace_back(metric[r][op], op);
                    std::sort(steps.begin(), steps.end());
                    for (auto& pr : steps) {
                        uint32_t op = pr.second;
                        for (uint32_t d = std::max<uint32_t>(3, OPDEPTH[op]); d <= DEPTH; d++)
                            by_depth[r][d].push_back(op);
                    }
                }
            };
            std::vector<std::thread> th;
            for (int k = 0; k < nthr; k++) th.emplace_back(work);
            for (auto& t : th) t.join();
        }
    }
};

struct Solver {
    const Shared& sh;
    int N;
    std::vector<std::array<uint32_t, DEPTH>> used_pos;
    std::vector<std::array<uint32_t, DEPTH>> used_edge;
    std::vector<uint32_t> desires;
    std::vector<uint32_t> visited;
    uint32_t visited_counter = 1;
    double cur_score = 0, old_score = 0, temp = 1.0, best_score = -1e300;
    std::vector<uint32_t> best_desires;
    uint32_t current_depth = 3;
    std::mt19937_64 rng;
    uint32_t dbg_p1_placed = 0;
    uint64_t dbg_p2_steps = 0;

    explicit Solver(const Shared& s) : sh(s), N(s.N) {
        std::array<uint32_t, DEPTH> init;
        init.fill(NOBODY);
        used_pos.assign(ZIPES, init);
        used_edge.assign(EDGES, init);
        desires.assign(N, 0);
        best_desires.assign(N, 0);
        visited.assign(N, 0);
        for (int r = 0; r < N; r++) { desires[r] = 0; add_path(r); }
    }

    double rnd_d() { return (double)rng() / (double)UINT64_MAX; }
    uint32_t rnd_u(uint32_t lo, uint32_t hi) { std::uniform_int_distribution<uint32_t> d(lo, hi); return d(rng); }

    void update_score(uint32_t r, uint32_t op, int sign) {
        int64_t diff = sh.metric[r][0] - sh.metric[r][op];
        cur_score += sign * (double)diff * sh.power[r];
    }
    void add_path(uint32_t r) {
        uint32_t node = sh.robots[r].node, op = desires[r];
        const EPath& po = OMAP_POSES[node][op];
        for (uint32_t d = 0; d < DEPTH; d++) used_pos[po[d]][d] = r;
        const EPath& ed = OMAP_EDGES[node][op];
        for (uint32_t d = 0; d < DEPTH; d++) if (ed[d]) used_edge[ed[d]][d] = r;
        update_score(r, op, +1);
    }
    void remove_path(uint32_t r) {
        uint32_t node = sh.robots[r].node, op = desires[r];
        const EPath& po = OMAP_POSES[node][op];
        for (uint32_t d = 0; d < DEPTH; d++) used_pos[po[d]][d] = NOBODY;
        const EPath& ed = OMAP_EDGES[node][op];
        for (uint32_t d = 0; d < DEPTH; d++) if (ed[d]) used_edge[ed[d]][d] = NOBODY;
        update_score(r, op, -1);
    }
    uint32_t get_used(uint32_t r) const {
        uint32_t ans = NOBODY;
        uint32_t node = sh.robots[r].node, op = desires[r];
        const EPath& po = OMAP_POSES[node][op];
        for (uint32_t d = 0; d < DEPTH; d++) {
            uint32_t u = used_pos[po[d]][d];
            if (u != NOBODY) { if (ans == NOBODY) ans = u; else if (ans != u) return MULTI; }
        }
        const EPath& ed = OMAP_EDGES[node][op];
        for (uint32_t d = 0; d < DEPTH; d++) {
            uint32_t e = ed[d];
            if (e) {
                uint32_t u = used_edge[e][d];
                if (u != NOBODY) { if (ans == NOBODY) ans = u; else if (ans != u) return MULTI; }
            }
        }
        return ans;
    }
    bool consider() {
        if (old_score - 1e-6 <= cur_score) return true;
        if (temp <= 0.0 || std::abs(old_score) < 1e-12) return false;
        double x = -((old_score - cur_score) / old_score) / temp;
        return rnd_d() < std::exp(x);
    }

    uint32_t build_rec(uint32_t r, uint32_t depth, uint32_t& counter) {
        if (counter == NOBODY || (counter % 16 == 0 && Clock::now() >= sh.end_time)) { counter = NOBODY; return 2; }
        visited[r] = visited_counter;
        uint32_t old = desires[r];
        for (uint32_t op : sh.by_depth[r][current_depth]) {
            desires[r] = op;
            uint32_t to_r = get_used(r);
            if (to_r == NOBODY) {
                add_path(r);
                if (consider()) return 1;
                remove_path(r); desires[r] = old; return 2;
            } else if (to_r != MULTI) {
                if (counter > 3000 && depth >= 6) continue;
                if (desires[to_r] != 0 && rnd_d() < 0.8) continue;
                remove_path(to_r); add_path(r);
                uint32_t res = build_rec(to_r, depth + 1, ++counter);
                if (res == 1) return 1;
                if (res == 2) { remove_path(r); add_path(to_r); desires[r] = old; return 2; }
                remove_path(r); add_path(to_r);
            }
        }
        visited[r] = 0; desires[r] = old; return 0;
    }
    bool build(uint32_t r) {
        ++visited_counter; old_score = cur_score; remove_path(r);
        uint32_t counter = 0;
        uint32_t res = build_rec(r, 0, counter);
        if (res == 0 || res == 2) { add_path(r); return false; }
        return true;
    }

    uint32_t try_rec(uint32_t r, uint32_t& counter, uint32_t depth) {
        if (counter > 1000 || (counter % 16 == 0 && Clock::now() >= sh.end_time)) { counter = NOBODY; return 2; }
        visited[r] = visited_counter;
        uint32_t old = desires[r];
        for (uint32_t op : sh.by_depth[r][current_depth]) {
            desires[r] = op;
            uint32_t to_r = get_used(r);
            if (to_r == NOBODY) {
                add_path(r);
                if (consider()) return 1;
                remove_path(r); desires[r] = old; return 2;
            } else if (to_r != MULTI && visited[to_r] != visited_counter) {
                if (rnd_d() < 0.2) continue;
                remove_path(to_r); add_path(r);
                uint32_t res = try_rec(to_r, ++counter, depth + 1);
                if (res == 1) return 1;
                if (res == 2) { remove_path(r); add_path(to_r); desires[r] = old; return 2; }
                remove_path(r); add_path(to_r);
            }
        }
        visited[r] = 0; desires[r] = old; return 0;
    }
    bool try_build(uint32_t r) {
        ++visited_counter; old_score = cur_score; remove_path(r);
        uint32_t counter = 0;
        uint32_t res = try_rec(r, counter, 0);
        if (res == 0 || res == 2) { add_path(r); return false; }
        return true;
    }

    void solve(uint64_t seed) {
        rng.seed(seed);
        current_depth = 3;
        temp = 0;
        for (uint32_t r : sh.order) {
            if (Clock::now() >= sh.end_time) break;
            if (desires[r] != 0) continue;
            build(r);
        }
        for (int r = 0; r < N; r++) if (!robot_disabled(sh.robots[r]) && desires[r] != 0) dbg_p1_placed++;
        best_desires = desires; best_score = cur_score;
        temp = 0.001;
        uint32_t step = 0;
        for (; Clock::now() < sh.end_time; step++) {
            if (step && step % 128 == 0) current_depth = rnd_u(3, 5);
            uint32_t r = rnd_u(0, (uint32_t)N - 1);
            try_build(r);
            temp *= 0.999;
        }
        dbg_p2_steps = step;
        if (best_score + 1e-6 < cur_score) { best_desires = desires; best_score = cur_score; }
    }
};

void append_block(const std::vector<uint32_t>& des, const Shared& sh,
                  std::vector<std::vector<Action>>& out) {
    int N = sh.N;
    for (int r = 0; r < N; r++) {
        uint32_t op = des[r];
        const Op& o = OPS[op];
        std::array<Action, DEPTH> blk;
        for (uint32_t d = 0; d < DEPTH; d++) blk[d] = o[d];
        if (op == 0) {
            uint32_t node = sh.robots[r].node, target = sh.robots[r].target;
            uint32_t dCR = hm_get(to_node(node, 1), target);
            uint32_t dCCR = hm_get(to_node(node, 2), target);
            uint32_t dW = hm_get(node, target);
            uint32_t mn = std::min({dCR, dCCR, dW});
            blk[0] = (mn == dCR) ? Action::CR : (mn == dCCR) ? Action::CCR : Action::W;
            for (uint32_t d = 1; d < DEPTH; d++) blk[d] = Action::W;
        }
        for (uint32_t d = 0; d < DEPTH; d++) out[r].push_back(blk[d]);
    }
}

std::vector<uint32_t> portfolio(const Shared& sh, double& out_score,
                                uint32_t& out_p1, uint64_t& out_p2) {
    int nthr = std::max(1, G_THREADS);
    std::vector<double> scores(nthr, -1e300);
    std::vector<std::vector<uint32_t>> desires_pack(nthr);
    std::vector<uint32_t> p1(nthr, 0);
    std::vector<uint64_t> p2(nthr, 0);
    static std::mt19937_64 seedgen(0x9E3779B97F4A7C15ull);
    std::vector<uint64_t> seeds(nthr);
    for (int k = 0; k < nthr; k++) seeds[k] = seedgen();
    auto work = [&](int k) {
        Solver s(sh);
        s.solve(seeds[k]);
        scores[k] = s.best_score;
        desires_pack[k] = s.best_desires;
        p1[k] = s.dbg_p1_placed;
        p2[k] = s.dbg_p2_steps;
    };
    std::vector<std::thread> th;
    for (int k = 0; k < nthr; k++) th.emplace_back(work, k);
    for (auto& t : th) t.join();
    int best = 0;
    for (int k = 1; k < nthr; k++) if (scores[k] > scores[best]) best = k;
    out_score = scores[best];
    out_p1 = p1[best];
    out_p2 = 0;
    for (int k = 0; k < nthr; k++) out_p2 = std::max(out_p2, p2[k]);
    return desires_pack[best];
}

inline uint32_t advance_node(uint32_t node, const std::vector<Action>& acts, size_t off) {
    for (uint32_t d = 0; d < DEPTH; d++) {
        uint32_t nn = to_node(node, (uint32_t)acts[off + d]);
        if (!nn) return node;
        node = nn;
    }
    return node;
}

void run_plan(int time_limit, std::vector<std::vector<Action>>& actions, SharedEnvironment* env, int num_steps) {
    Clock::time_point plan_t0 = Clock::now();
    int N = env->num_of_agents;
    if (N <= 0) { actions.assign(std::max(0, N), std::vector<Action>(DEPTH, Action::W)); return; }
    robots_update(env);

    G_CONG_W = env_double("MAZE_CONG_W", 0.7);
    G_ROTPEN = env_double("CITY_ROTPEN", 0.0);
    G_ROTFLIP = env_double("CITY_ROTFLIP", 0.0);
    if (G_CONG_W != 0.0) {
        const float decf = (float)env_double("MAZE_CONG_DECAY", 0.7);
        if (HEAT.size() != (size_t)MAPSZ) HEAT.assign(MAPSZ, 0.0f);
        for (uint32_t p = 1; p < MAPSZ; p++) HEAT[p] *= decf;
        for (int r = 0; r < N; r++) {
            int loc = env->curr_states[r].location;
            if (loc >= 0) { uint32_t pos = (uint32_t)loc + 1; if (pos < MAPSZ) HEAT[pos] += 1.0f; }
        }
    }

    G_LG = env_flag("MAZE_LG", false);
    G_LG_WINDOW = env_int("MAZE_LG_WINDOW", 20);
    G_LG_ALPHA = env_double("MAZE_LG_ALPHA", 5.0);
    G_LG_ITERS = env_int("MAZE_LG_ITERS", 7);
    G_LG_W = env_double("MAZE_LG_W", 1.0);
    G_LG_KPAD = env_int("MAZE_LG_KPAD", 0);
    { double pd_ = env_double("MAZE_LG_PDELAY", 0.0); G_LG_PHI = pd_*8.0/(1.0+pd_*8.0); }
    G_LG_PSOFT = env_double("MAZE_LG_PSOFT", 0.0);

    double scale = env_double("LORR_CPU_SCALE", 1.0);
    int margin = std::max(20, (int)(40.0 * scale));
    int budget = std::max(1, time_limit - margin);
    int max_budget = std::max(1, (int)(env_double("MAZE_MAX_BUDGET", 2000.0) * scale));
    if (budget > max_budget) budget = max_budget;
    Clock::time_point call_t0 = plan_t0;
    Clock::time_point end_time = call_t0 + std::chrono::milliseconds(budget);
    bool DBG = env_flag("MAZE_DEBUG", false);

    int target_len = std::max((int)DEPTH, num_steps);
    int nblocks = (target_len + (int)DEPTH - 1) / (int)DEPTH;
    int max_blocks = env_int("MAZE_MAX_BLOCKS", 6);
    if (nblocks > max_blocks) nblocks = max_blocks;
    if (nblocks < 1) nblocks = 1;
    if (!env_flag("MAZE_FILL", true)) nblocks = 1;

    actions.assign(N, std::vector<Action>());
    for (int r = 0; r < N; r++) actions[r].reserve((size_t)nblocks * DEPTH);

    std::vector<Robot> work_robots = ROBOTS;

    double b0_score = 0, b0_ctor = 0; uint32_t b0_p1 = 0; uint64_t b0_p2 = 0;
    double setup_ms_est = 0.0;

    for (int b = 0; b < nblocks; b++) {
        Clock::time_point now = Clock::now();
        long long remain_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - now).count();
        if (b > 0 && (double)remain_ms < setup_ms_est + 1.0) break;
        if (remain_ms < 1) remain_ms = 1;
        long long block_ms = remain_ms / (nblocks - b);
        if (block_ms < 1) block_ms = 1;
        Clock::time_point block_end = now + std::chrono::milliseconds(block_ms);

        Clock::time_point ct0 = Clock::now();
        compute_lg(work_robots);
        Shared shared(work_robots, block_end);
        double ctor_ms = std::chrono::duration<double, std::milli>(Clock::now() - ct0).count();
        if (ctor_ms > setup_ms_est) setup_ms_est = ctor_ms;

        double sc; uint32_t p1b; uint64_t p2b;
        std::vector<uint32_t> des = portfolio(shared, sc, p1b, p2b);
        append_block(des, shared, actions);

        if (b + 1 < nblocks) {
            size_t off = (size_t)b * DEPTH;
            for (int r = 0; r < N; r++)
                if (work_robots[r].node)
                    work_robots[r].node = advance_node(work_robots[r].node, actions[r], off);
        }
        if (b == 0) { b0_score = sc; b0_ctor = ctor_ms; b0_p1 = p1b; b0_p2 = p2b; }
    }

    for (int r = 0; r < N; r++)
        while ((int)actions[r].size() < (int)DEPTH) actions[r].push_back(Action::W);

    if (DBG) {
        double call_ms = std::chrono::duration<double, std::milli>(Clock::now() - call_t0).count();
        static std::vector<int> dbg_prev_loc;
        int moved = 0; long long gross = 0;
        if ((int)dbg_prev_loc.size() == N)
            for (int r = 0; r < N; r++) {
                int pl = dbg_prev_loc[r], cl = env->curr_states[r].location;
                if (pl >= 0 && cl != pl) {
                    moved++;
                    gross += std::abs(pl / COLS - cl / COLS) + std::abs(pl % COLS - cl % COLS);
                }
            }
        dbg_prev_loc.assign(N, -1);
        for (int r = 0; r < N; r++) dbg_prev_loc[r] = env->curr_states[r].location;
        int active = 0, disabled = 0, notask = 0, nonode = 0;
        long long fw_sum = 0;
        for (int r = 0; r < N; r++) {
            if (!ROBOTS[r].node) nonode++;
            if (robot_disabled(ROBOTS[r])) { disabled++; continue; }
            if (!ROBOTS[r].target) notask++;
            active++;
            for (Action a : actions[r]) if (a == Action::FW) fw_sum++;
        }
        long double hmsum = 0; int hmn = 0;
        for (int r = 0; r < N; r++) {
            if (robot_disabled(ROBOTS[r]) || !ROBOTS[r].node || !ROBOTS[r].target) continue;
            uint32_t dd = hm_get(ROBOTS[r].node, ROBOTS[r].target);
            if (dd != UNREACH) { hmsum += dd; hmn++; }
        }
        fprintf(stderr, "          meanHMtoGoal=%.0f (n=%d) grossCellsMovedPerActivePerWindow=%.2f\n",
            (double)(hmsum/std::max(1,hmn)), hmn, (double)gross/std::max(1,active));
        fprintf(stderr,
            "[MAZEDBG t=%d] call_ms=%.0f ctor0_ms=%.0f budget=%d N=%d active=%d disabled=%d notask=%d nonode=%d "
            "moved=%d nblocks=%d retLen=%d avgFWperWindow=%.2f num_steps=%d p1placed=%u/%d p2steps=%llu score0=%.0f\n",
            (int)env->curr_timestep, call_ms, b0_ctor, budget, N, active, disabled, notask, nonode,
            moved, nblocks, nblocks * (int)DEPTH, (double)fw_sum / std::max(1, active), num_steps,
            b0_p1, active, (unsigned long long)b0_p2, b0_score);
    }
}

std::vector<int> LAST_LOC;
std::vector<int> LAST_MOVE_TS;
double CONG_SIGNAL = 0.0;
int    DISPATCH_MODE = 0;

bool select_block_mode(SharedEnvironment* env) {
    int N = env->num_of_agents;
    int T = env->system_timestep;
    if ((int)LAST_LOC.size() != N) {
        LAST_LOC.assign(N, -1);
        LAST_MOVE_TS.assign(N, T);
        CONG_SIGNAL = 0.0;
        DISPATCH_MODE = 0;
    }
    int K = env_int("CITY_STUCK_TICKS", 5);
    int active = 0, stuck = 0;
    for (int r = 0; r < N; r++) {
        int loc = env->curr_states[r].location;
        if (loc != LAST_LOC[r]) { LAST_LOC[r] = loc; LAST_MOVE_TS[r] = T; }
        bool has_goal = (r < (int)env->goal_locations.size() && !env->goal_locations[r].empty());
        if (!has_goal) continue;
        active++;
        if (T - LAST_MOVE_TS[r] >= K) stuck++;
    }
    double frac = (active > 0) ? (double)stuck / (double)active : 0.0;
    double beta = env_double("CITY_CONG_EWMA", 0.5);
    CONG_SIGNAL = beta * CONG_SIGNAL + (1.0 - beta) * frac;

    double hi = env_double("CITY_CONG_HI", 0.75);
    double lo = env_double("CITY_CONG_LO", 0.4);
    if (DISPATCH_MODE == 0) { if (CONG_SIGNAL > hi) DISPATCH_MODE = 1; }
    else { if (CONG_SIGNAL < lo) DISPATCH_MODE = 0; }

    int force = env_int("CITY_FORCE", 0);
    bool use_block;
    if (!env_flag("CITY_HYBRID", true)) use_block = true;
    else if (force == 1) use_block = false;
    else if (force == 2) use_block = true;
    else use_block = (DISPATCH_MODE == 1);

    if (env_flag("CITY_DEBUG", false))
        fprintf(stderr, "[CITYHYB t=%d] N=%d active=%d stuck=%d frac=%.3f sig=%.3f mode=%s force=%d block=%d\n",
                T, N, active, stuck, frac, CONG_SIGNAL, DISPATCH_MODE ? "BLOCK" : "DEFAULT", force, (int)use_block);
    return use_block;
}

}

namespace core {

bool g_ready = false;

void build_once(int time_limit_ms, SharedEnvironment* env) {
    static bool done = false;
    if (done) return;
    done = true;
    ROWS = env->rows;
    COLS = env->cols;
    MAPSZ = (uint32_t)ROWS * COLS + 1;
    G_THREADS = env_int("MAZE_THREADS", 32);
    if (G_THREADS < 1) G_THREADS = 1;
    G_PLAN_DEFAULT = !env_flag("CITY_BLOCK", false);
    FREE.assign(MAPSZ, 0);
    FREE_COUNT = 0;
    for (size_t i = 0; i < env->map.size() && i + 1 < MAPSZ; i++)
        if (env->map[i] == 0) { FREE[i + 1] = 1; FREE_COUNT++; }
    bool DBG = env_flag("MAZE_DEBUG", false);
    Clock::time_point pt0 = Clock::now();
    auto ms = [&](){ return std::chrono::duration<double,std::milli>(Clock::now()-pt0).count(); };

    gg_default();
    if (env_flag("MAZE_GG", false)) gg_one_way_grid();
    if (env_flag("MAZE_GG", false) && env_flag("MAZE_PROFILE", true)) gg_map_profile();
    build_graph();
    if (DBG) fprintf(stderr,"[MAZEDBG-PRE] graph: free=%u nodes=%u zipes=%u edges=%u @%.0fms\n", FREE_COUNT, NODES, ZIPES, EDGES, ms());
    build_operations();
    if (DBG) fprintf(stderr,"[MAZEDBG-PRE] ops=%zu @%.0fms\n", OPS.size(), ms());
    if (!G_PLAN_DEFAULT) {
        hm_build();
        if (DBG) fprintf(stderr,"[MAZEDBG-PRE] hm built @%.0fms\n", ms());
        omap_build();
        if (DBG) fprintf(stderr,"[MAZEDBG-PRE] omap built @%.0fms (threads=%d)\n", ms(), G_THREADS);
    }
    DefaultPlanner::initialize(time_limit_ms, env);
    g_ready = true;
}

bool ready() { return g_ready; }

uint32_t graph_node(int location, int orientation) {
    if (location < 0 || orientation < 0 || orientation >= 4) return 0;
    uint32_t pos = (uint32_t)location + 1;
    if (!is_free(pos)) return 0;
    return node_of(pos, (uint32_t)orientation);
}

uint32_t dist(uint32_t source_node, int target_location) {
    if (target_location < 0) return UNREACH;
    return hm_get(source_node, (uint32_t)target_location + 1);
}

}

void plan_initialize(int time_limit_ms, SharedEnvironment* env) {
    core::build_once(time_limit_ms, env);
}

void plan(int time_limit, std::vector<std::vector<Action>>& actions, SharedEnvironment* env, int num_steps) {
    if (!core::ready()) core::build_once(time_limit, env);
    int N = env->num_of_agents;
    if ((int)actions.size() != N) actions.assign(N, std::vector<Action>(DEPTH, Action::W));
    bool use_block = !G_PLAN_DEFAULT && select_block_mode(env);
    if (use_block) {
        run_plan(time_limit, actions, env, num_steps);
    } else {
        try { DefaultPlanner::plan(time_limit, actions, env, num_steps); }
        catch (...) { actions.assign(std::max(0, N), std::vector<Action>(DEPTH, Action::W)); }
    }
}

}
