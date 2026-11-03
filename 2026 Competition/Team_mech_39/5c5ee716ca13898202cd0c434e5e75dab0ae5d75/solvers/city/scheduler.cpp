#include "city/scheduler.hpp"
#include "Tasks.h"

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <list>
#include <queue>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace city_map {
namespace {

using Clock = std::chrono::steady_clock;
using TP = Clock::time_point;

static double cpu_scale() {
    static double cached = -1.0;
    if (cached < 0.0) {
        const char* ev = std::getenv("LORR_CPU_SCALE");
        double v = 1.0;
        if (ev) { v = std::atof(ev); if (!(v > 0.0 && v <= 10.0)) v = 1.0; }
        cached = v;
    }
    return cached;
}
static std::size_t dist_cache_mb() {
    static std::size_t cached = 0;
    if (cached == 0) {
        const char* ev = std::getenv("LORR_DIST_CACHE_MB");
        std::size_t v = 512;
        if (ev) { long parsed = std::atol(ev); if (parsed >= 1 && parsed <= 1024L * 1024) v = (std::size_t)parsed; }
        cached = v;
    }
    return cached;
}
static int scale_time(int ms) {
    int scaled = (int)(ms * cpu_scale());
    if (scaled < 1) scaled = 1;
    return scaled;
}

static double env_num(const char* k, double d) { const char* v = std::getenv(k); return v ? std::atof(v) : d; }
static int    env_i(const char* k, int d)       { const char* v = std::getenv(k); return v ? std::atoi(v) : d; }
static bool   env_on(const char* k, bool d)     { const char* v = std::getenv(k); return v ? (std::atoi(v) != 0) : d; }

static int s_free_cells = 0;
static std::vector<int> s_rt_snapshot;
static int s_rt_last_window = -1;
static double s_rt_move_ema = 1.0;
static bool s_rt_ema_init = false;
static int s_rt_cap = INT_MAX;
static int s_rt_low_run = 0;
static int s_rt_high_run = 0;

class DistOracle {
public:
    static constexpr int MAX_DIST = 1 << 29;
    static constexpr std::uint16_t UNKNOWN_DIST = 0xFFFF;

    void initialize(SharedEnvironment* env) {
        _rows = env->rows;
        _cols = env->cols;
        _map = &env->map;
        _tables.clear();
        _lru.clear();
        std::size_t all_cells = (std::size_t)_rows * (std::size_t)_cols + 1;
        if (std::getenv("LORR_DIST_CACHE_MB")) {
            std::size_t table_bytes = (std::size_t)_rows * (std::size_t)_cols * sizeof(std::uint16_t);
            std::size_t cap_bytes = dist_cache_mb() * (std::size_t)1024 * 1024;
            std::size_t limit = (table_bytes > 0) ? (cap_bytes / 10 * 9) / table_bytes : 1;
            _max_tables = (limit < 1) ? 1 : limit;
            if (_max_tables > all_cells) _max_tables = all_cells;
        } else {
            _max_tables = all_cells;
        }
    }

    int lower_bound(int from, int to) const {
        int fr = from / _cols, fc = from % _cols;
        int tr = to / _cols, tc = to % _cols;
        return std::abs(fr - tr) + std::abs(fc - tc);
    }

    int peek(int from, int to) {
        auto it = _tables.find(to);
        if (it == _tables.end()) return MAX_DIST;
        std::uint16_t d = it->second.dist[from];
        return (d == UNKNOWN_DIST) ? MAX_DIST : (int)d;
    }

    int distance(int from, int to, TP deadline) {
        DistTable& t = table_for(to);
        if (t.dist[from] != UNKNOWN_DIST) return (int)t.dist[from];
        if (t.finished) return MAX_DIST;
        expand_until(t, from, deadline);
        std::uint16_t d = t.dist[from];
        if (d != UNKNOWN_DIST) return (int)d;
        return lower_bound(from, to);
    }

    bool reachable(int from, int to, TP deadline) {
        if (from == to) return true;
        DistTable& t = table_for(to);
        if (t.dist[from] != UNKNOWN_DIST) return true;
        if (t.finished) return false;
        expand_until(t, from, deadline);
        return t.dist[from] != UNKNOWN_DIST;
    }

    int warmup(const std::vector<int>& targets, TP deadline) {
        int missing = 0;
        for (int g : targets) {
            if (Clock::now() >= deadline) { missing++; continue; }
            DistTable& t = table_for(g);
            if (t.finished) continue;
            while (!t.frontier.empty()) {
                int u = t.frontier.front();
                t.frontier.pop();
                int du = t.dist[u];
                int new_d = du + 1;
                if (new_d >= UNKNOWN_DIST) continue;
                std::uint16_t nd = (std::uint16_t)new_d;
                int ur = u / _cols, uc = u % _cols;
                if (ur > 0)         { int v = u - _cols; if ((*_map)[v] == 0 && t.dist[v] > nd) { t.dist[v] = nd; t.frontier.push(v); } }
                if (ur < _rows - 1) { int v = u + _cols; if ((*_map)[v] == 0 && t.dist[v] > nd) { t.dist[v] = nd; t.frontier.push(v); } }
                if (uc > 0)         { int v = u - 1;     if ((*_map)[v] == 0 && t.dist[v] > nd) { t.dist[v] = nd; t.frontier.push(v); } }
                if (uc < _cols - 1) { int v = u + 1;     if ((*_map)[v] == 0 && t.dist[v] > nd) { t.dist[v] = nd; t.frontier.push(v); } }
                if (Clock::now() >= deadline) { missing++; break; }
            }
            if (t.frontier.empty()) t.finished = true;
        }
        return missing;
    }

    int rows() const { return _rows; }
    int cols() const { return _cols; }

private:
    struct DistTable {
        int target = -1;
        bool finished = false;
        std::vector<std::uint16_t> dist;
        std::queue<int> frontier;
        std::list<int>::iterator lru_it;
    };

    int _rows = 0;
    int _cols = 0;
    const std::vector<int>* _map = nullptr;
    std::unordered_map<int, DistTable> _tables;
    std::list<int> _lru;
    std::size_t _max_tables = 1;

    DistTable& table_for(int target) {
        auto it = _tables.find(target);
        if (it != _tables.end()) {
            _lru.splice(_lru.begin(), _lru, it->second.lru_it);
            return it->second;
        }
        while (_tables.size() >= _max_tables && !_lru.empty()) {
            int victim = _lru.back();
            _lru.pop_back();
            _tables.erase(victim);
        }
        DistTable& t = _tables[target];
        t.target = target;
        _lru.push_front(target);
        t.lru_it = _lru.begin();
        t.dist.assign((size_t)_rows * _cols, UNKNOWN_DIST);
        if (target >= 0 && target < (int)t.dist.size() && (*_map)[target] == 0) {
            t.dist[target] = 0;
            t.frontier.push(target);
        } else {
            t.finished = true;
        }
        return t;
    }

    bool expand_until(DistTable& t, int from, TP deadline) {
        if (t.finished) return t.dist[from] != UNKNOWN_DIST;
        int reached = t.dist[from];
        int budget_check = 0;
        const int neigh_offsets[4] = {-_cols, _cols, -1, 1};
        while (!t.frontier.empty()) {
            int u = t.frontier.front();
            t.frontier.pop();
            int du = t.dist[u];
            int ur = u / _cols, uc = u % _cols;
            for (int d = 0; d < 4; d++) {
                int v;
                if (d == 0) { if (ur == 0) continue; v = u + neigh_offsets[0]; }
                else if (d == 1) { if (ur == _rows - 1) continue; v = u + neigh_offsets[1]; }
                else if (d == 2) { if (uc == 0) continue; v = u + neigh_offsets[2]; }
                else { if (uc == _cols - 1) continue; v = u + neigh_offsets[3]; }
                if ((*_map)[v] != 0) continue;
                int new_d = du + 1;
                if (new_d >= UNKNOWN_DIST) continue;
                if (t.dist[v] <= (std::uint16_t)new_d) continue;
                t.dist[v] = (std::uint16_t)new_d;
                t.frontier.push(v);
            }
            if (++budget_check >= 4096) {
                budget_check = 0;
                if (Clock::now() >= deadline) return t.dist[from] != UNKNOWN_DIST;
            }
            if (t.dist[from] != UNKNOWN_DIST && t.dist[from] != reached) reached = t.dist[from];
        }
        t.finished = true;
        return t.dist[from] != UNKNOWN_DIST;
    }
};

static DistOracle s_oracle;

struct PersistentState {
    bool init = false;
    std::unordered_set<int> open_agents;
    std::unordered_set<int> open_tasks;
    std::vector<int> stalled;
    std::vector<int> last_assigned;

    std::unordered_map<int,int> task_first_seen;
    std::vector<int> pressure;
    int last_pressure_tick = -1;
};
static PersistentState s_state;

struct DistrictGrid {
    int zR = 8;
    int zC = 8;
    int cellH = 32;
    int cellW = 32;
    int rows = 0, cols = 0;

    void init(int R, int C) {
        rows = R; cols = C;
        cellH = std::max(1, (R + zR - 1) / zR);
        cellW = std::max(1, (C + zC - 1) / zC);
    }
    int num_zones() const { return zR * zC; }
    int zone_of(int loc) const {
        int r = loc / cols, c = loc % cols;
        int zr = std::min(r / cellH, zR - 1);
        int zc = std::min(c / cellW, zC - 1);
        return zr * zC + zc;
    }
    int zone_dist(int za, int zb) const {
        int ar = za / zC, ac = za % zC;
        int br = zb / zC, bc = zb % zC;
        int dr = ar - br; if (dr < 0) dr = -dr;
        int dc = ac - bc; if (dc < 0) dc = -dc;
        return (dr > dc) ? dr : dc;
    }
};
static DistrictGrid s_grid;

inline int errand_cost(SharedEnvironment* env, int agent_loc, int t_id, TP deadline) {
    auto it = env->task_pool.find(t_id);
    if (it == env->task_pool.end()) return DistOracle::MAX_DIST;
    const auto& task = it->second;
    long long total = 0; int prev = agent_loc;
    for (int j = task.idx_next_loc; j < (int)task.locations.size(); j++) {
        int d = s_oracle.distance(prev, task.locations[j], deadline);
        if (d >= DistOracle::MAX_DIST) return DistOracle::MAX_DIST;
        total += d;
        prev = task.locations[j];
    }
    if (total > (long long)DistOracle::MAX_DIST) total = DistOracle::MAX_DIST;
    return (int)total;
}

inline int errand_cost_cached(SharedEnvironment* env, int agent_loc, int t_id) {
    auto it = env->task_pool.find(t_id);
    if (it == env->task_pool.end()) return DistOracle::MAX_DIST;
    const auto& task = it->second;
    long long total = 0; int prev = agent_loc;
    for (int j = task.idx_next_loc; j < (int)task.locations.size(); j++) {
        int d = s_oracle.peek(prev, task.locations[j]);
        if (d >= DistOracle::MAX_DIST) d = s_oracle.lower_bound(prev, task.locations[j]);
        if (d >= DistOracle::MAX_DIST) return DistOracle::MAX_DIST;
        total += d;
        prev = task.locations[j];
    }
    if (total > (long long)DistOracle::MAX_DIST) total = DistOracle::MAX_DIST;
    return (int)total;
}

inline int rotation_penalty(int agent_loc, int agent_ori, int target_loc, int cols) {
    if (agent_ori < 0 || agent_ori >= 4) return 0;
    if (target_loc == agent_loc) return 0;
    int dx = (target_loc % cols) - (agent_loc % cols);
    int dy = (target_loc / cols) - (agent_loc / cols);
    int desired = (std::abs(dx) >= std::abs(dy)) ? (dx >= 0 ? 0 : 2) : (dy >= 0 ? 1 : 3);
    int diff = (agent_ori - desired + 4) & 3;
    return (diff == 0) ? 0 : (diff == 2 ? 2 : 1);
}

struct Edge { int to; int cap; int cost; int rev; };
struct FlowGraph {
    std::vector<std::vector<Edge>> g;
    int source = 0, sink = 0, n = 0;
    void resize(int N) { g.assign(N, {}); n = N; }
    void add_edge(int u, int v, int cap, int cost) {
        g[u].push_back({v, cap, cost, (int)g[v].size()});
        g[v].push_back({u, 0, -cost, (int)g[u].size() - 1});
    }
};

bool find_aug_path(const FlowGraph& fg, std::vector<int>& dist,
                   std::vector<int>& prev_node, std::vector<int>& prev_edge, TP deadline) {
    const int N = fg.n;
    const int INF = INT_MAX / 4;
    dist.assign(N, INF);
    prev_node.assign(N, -1);
    prev_edge.assign(N, -1);
    std::vector<char> in_q(N, 0);
    std::deque<int> q;
    dist[fg.source] = 0;
    q.push_back(fg.source);
    in_q[fg.source] = 1;
    int iter = 0;
    while (!q.empty()) {
        if (((++iter) & 4095) == 0 && Clock::now() >= deadline) return false;
        int u = q.front(); q.pop_front();
        in_q[u] = 0;
        int du = dist[u];
        const auto& adj = fg.g[u];
        for (int i = 0; i < (int)adj.size(); i++) {
            const Edge& e = adj[i];
            if (e.cap <= 0) continue;
            int nd = du + e.cost;
            if (nd < dist[e.to]) {
                dist[e.to] = nd;
                prev_node[e.to] = u;
                prev_edge[e.to] = i;
                if (!in_q[e.to]) {
                    in_q[e.to] = 1;
                    if (!q.empty() && dist[e.to] < dist[q.front()]) q.push_front(e.to);
                    else q.push_back(e.to);
                }
            }
        }
    }
    return dist[fg.sink] < INF;
}

void apply_path(FlowGraph& fg, const std::vector<int>& prev_node, const std::vector<int>& prev_edge) {
    int v = fg.sink;
    while (v != fg.source) {
        int u = prev_node[v];
        Edge& e = fg.g[u][prev_edge[v]];
        Edge& er = fg.g[v][e.rev];
        e.cap -= 1; er.cap += 1;
        v = u;
    }
}

std::vector<int> solve_assignment(int na, int nt,
    const std::vector<std::vector<std::pair<int,int>>>& cands, TP deadline) {
    const int src = 0;
    const int snk = na + nt + 1;
    FlowGraph fg;
    fg.resize(na + nt + 2);
    fg.source = src; fg.sink = snk;
    for (int a = 0; a < na; a++) fg.add_edge(src, 1 + a, 1, 0);
    for (int j = 0; j < nt; j++) fg.add_edge(1 + na + j, snk, 1, 0);
    for (int a = 0; a < na; a++)
        for (const auto& pr : cands[a])
            fg.add_edge(1 + a, 1 + na + pr.second, 1, pr.first);
    std::vector<int> assign(na, -1);
    std::vector<int> dist, pn, pe;
    int budget = std::min(na, nt);
    int pushed = 0;
    while (pushed < budget) {
        if (Clock::now() >= deadline) break;
        if (!find_aug_path(fg, dist, pn, pe, deadline)) break;
        apply_path(fg, pn, pe);
        ++pushed;
    }
    for (int a = 0; a < na; a++) {
        for (const auto& e : fg.g[1 + a]) {
            if (e.to >= 1 + na && e.to < 1 + na + nt && e.cap == 0 && e.cost >= 0) {
                assign[a] = e.to - (1 + na);
                break;
            }
        }
    }
    return assign;
}

static void sched_initialize(int preprocess_time_limit, SharedEnvironment* env) {
    s_oracle.initialize(env);
    s_state.init = false;
    s_state.open_agents.clear();
    s_state.open_tasks.clear();
    s_state.stalled.clear();
    s_state.last_assigned.clear();
    s_state.task_first_seen.clear();
    s_state.pressure.clear();
    s_state.last_pressure_tick = -1;
    s_grid.init(env->rows, env->cols);
    int fc = 0;
    for (size_t i = 0; i < env->map.size(); i++) if (env->map[i] == 0) fc++;
    s_free_cells = fc;
    s_rt_snapshot.clear();
    s_rt_last_window = -1;
    s_rt_move_ema = 1.0;
    s_rt_ema_init = false;
    s_rt_cap = INT_MAX;
    s_rt_low_run = 0;
    s_rt_high_run = 0;
    (void)preprocess_time_limit;
}

static void sched_plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env) {
    auto t_start = Clock::now();
    int tl = scale_time(time_limit);
    auto deadline = t_start + std::chrono::milliseconds(std::max(1, tl));
    const int N = env->num_of_agents;

    if (!s_state.init) {
        s_state.stalled.assign(N, 0);
        s_state.last_assigned.assign(N, -1);
        s_grid.init(env->rows, env->cols);
        s_state.pressure.assign(s_grid.num_zones(), 0);
        s_state.init = true;
    }

    if (env_on("CITY_RTADM", true)) {
        const int now = env->system_timestep;
        const int counter = (env->max_counter > 0) ? env->max_counter : 1;
        const int W = std::max(env_i("CITY_RTADM_WIN", 24), env_i("CITY_RTADM_WINK", 4) * counter);
        if ((int)s_rt_snapshot.size() != N) { s_rt_snapshot.assign(N, -1); s_rt_last_window = -1; }
        if (s_rt_last_window < 0) {
            for (int i = 0; i < N; i++) s_rt_snapshot[i] = env->curr_states[i].location;
            s_rt_last_window = now;
        } else if (now - s_rt_last_window >= W) {
            int considered = 0, moved = 0;
            for (int i = 0; i < N; i++) {
                int t = env->curr_task_schedule[i];
                bool has_task = false;
                if (t != -1) {
                    auto it = env->task_pool.find(t);
                    if (it != env->task_pool.end() && it->second.idx_next_loc < (int)it->second.locations.size())
                        has_task = true;
                }
                if (!has_task) { s_rt_snapshot[i] = env->curr_states[i].location; continue; }
                considered++;
                if (env->curr_states[i].location != s_rt_snapshot[i]) moved++;
                s_rt_snapshot[i] = env->curr_states[i].location;
            }
            double frac = (considered > 0) ? (double)moved / (double)considered : 1.0;
            double alpha = env_num("CITY_RTADM_ALPHA", 0.5);
            if (!s_rt_ema_init) { s_rt_move_ema = frac; s_rt_ema_init = true; }
            else s_rt_move_ema = alpha * frac + (1.0 - alpha) * s_rt_move_ema;
            s_rt_last_window = now;

            const int warmup = env_i("CITY_RTADM_WARMUP", 300);
            const double LO = env_num("CITY_RTADM_LO", 0.57);
            const double HI = env_num("CITY_RTADM_HI", 0.65);
            const int K = env_i("CITY_RTADM_K", 3);
            double dact = env_num("CITY_RTADM_DACT", 0.018);
            int cap_target = (int)(dact * (double)s_free_cells + 0.5);
            if (cap_target < 1) cap_target = 1;
            int ramp = std::max(1, (int)(env_num("CITY_RTADM_RAMP", 0.10) * (double)N));

            if (now < warmup) { s_rt_cap = INT_MAX; s_rt_low_run = 0; s_rt_high_run = 0; }
            else {
                if (s_rt_move_ema < LO) { s_rt_low_run++; s_rt_high_run = 0; }
                else if (s_rt_move_ema > HI) { s_rt_high_run++; s_rt_low_run = 0; }
                else { s_rt_low_run = 0; s_rt_high_run = 0; }
                if (s_rt_low_run >= K) {
                    int cur = (s_rt_cap == INT_MAX) ? N : s_rt_cap;
                    cur -= ramp; if (cur < cap_target) cur = cap_target;
                    s_rt_cap = cur;
                } else if (s_rt_high_run >= env_i("CITY_RTADM_KREL", 20) && s_rt_cap != INT_MAX) {
                    int cur = s_rt_cap + ramp;
                    if (cur >= N) s_rt_cap = INT_MAX;
                    else s_rt_cap = cur;
                }
            }
        }
    }

    s_state.open_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    s_state.open_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    {
        const int now_t = env->curr_timestep;
        for (int t_id : env->new_tasks)
            if (s_state.task_first_seen.find(t_id) == s_state.task_first_seen.end())
                s_state.task_first_seen[t_id] = now_t;
    }

    {
        std::vector<int> cells;
        cells.reserve(env->task_pool.size() * 2);
        for (const auto& kv : env->task_pool) {
            const auto& task = kv.second;
            for (int j = task.idx_next_loc; j < (int)task.locations.size(); j++)
                cells.push_back(task.locations[j]);
        }
        std::sort(cells.begin(), cells.end());
        cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
        auto warm_dl = t_start + std::chrono::milliseconds(std::max(1, tl * 35 / 100));
        if (warm_dl > deadline) warm_dl = deadline;
        s_oracle.warmup(cells, warm_dl);
    }

    for (auto it = s_state.open_tasks.begin(); it != s_state.open_tasks.end(); ) {
        if (env->task_pool.find(*it) == env->task_pool.end()) it = s_state.open_tasks.erase(it);
        else ++it;
    }

    if ((env->curr_timestep & 255) == 0 && !s_state.task_first_seen.empty()) {
        for (auto it = s_state.task_first_seen.begin(); it != s_state.task_first_seen.end(); ) {
            if (env->task_pool.find(it->first) == env->task_pool.end()) it = s_state.task_first_seen.erase(it);
            else ++it;
        }
    }

    for (int i = 0; i < N; i++) {
        int t_id = s_state.last_assigned[i];
        if (t_id == -1) continue;
        auto it = env->task_pool.find(t_id);
        if (it == env->task_pool.end() || it->second.idx_next_loc >= (int)it->second.locations.size())
            s_state.last_assigned[i] = -1;
    }

    std::unordered_set<int> pinned_tasks;
    pinned_tasks.reserve(N);
    for (int i = 0; i < N; i++) {
        int t_id = env->curr_task_schedule[i];
        if (t_id == -1) continue;
        auto it = env->task_pool.find(t_id);
        if (it == env->task_pool.end()) continue;
        const auto& task = it->second;
        if (task.idx_next_loc > 0 && task.idx_next_loc < (int)task.locations.size())
            pinned_tasks.insert(t_id);
    }

    std::unordered_set<int> agent_set;
    for (int aid : s_state.open_agents) agent_set.insert(aid);
    for (int i = 0; i < N; i++) {
        int t_id = env->curr_task_schedule[i];
        if (t_id == -1) continue;
        if (pinned_tasks.count(t_id)) continue;
        auto it = env->task_pool.find(t_id);
        if (it == env->task_pool.end()) continue;
        const auto& task = it->second;
        if (task.idx_next_loc >= (int)task.locations.size()) continue;
        agent_set.insert(i);
        s_state.open_tasks.insert(t_id);
    }

    std::vector<int> agents;
    agents.reserve(agent_set.size());
    for (int aid : agent_set) agents.push_back(aid);
    std::sort(agents.begin(), agents.end(), [&](int a, int b) {
        if (s_state.stalled[a] != s_state.stalled[b]) return s_state.stalled[a] > s_state.stalled[b];
        return a < b;
    });

    {
        int actcap = 0;
        if (!std::getenv("CITY_ACT_OFF") && N > 2500) {
            actcap = (int)(0.6 * (double)N);
            if (actcap > 3500) actcap = 3500;
        }
        { const char* ev = std::getenv("CITY_ACT"); if (ev) actcap = std::atoi(ev); }
        if (actcap > 0) {
            int room_slots = actcap - (int)pinned_tasks.size();
            if (room_slots < 0) room_slots = 0;
            if ((int)agents.size() > room_slots) {
                for (int k = room_slots; k < (int)agents.size(); ++k) {
                    proposed_schedule[agents[k]] = -1;
                    s_state.last_assigned[agents[k]] = -1;
                }
                agents.resize(room_slots);
            }
        }
    }

    std::vector<int> tasks_vec;
    tasks_vec.reserve(s_state.open_tasks.size());
    for (int t_id : s_state.open_tasks) {
        if (pinned_tasks.count(t_id)) continue;
        auto it = env->task_pool.find(t_id);
        if (it != env->task_pool.end() && it->second.idx_next_loc < (int)it->second.locations.size())
            tasks_vec.push_back(t_id);
    }

    std::unordered_map<int,int> task_index;
    task_index.reserve(tasks_vec.size() * 2);
    for (int j = 0; j < (int)tasks_vec.size(); j++) task_index[tasks_vec[j]] = j;

    int na_real = (int)agents.size();
    int nt = (int)tasks_vec.size();
    if (na_real == 0 || nt == 0) {
        for (int aid : agents) {
            int existing = proposed_schedule[aid];
            bool ok = false;
            if (existing != -1) {
                auto it = env->task_pool.find(existing);
                if (it != env->task_pool.end() && it->second.idx_next_loc < (int)it->second.locations.size())
                    ok = true;
            }
            if (!ok) { proposed_schedule[aid] = -1; s_state.last_assigned[aid] = -1; }
            s_state.stalled[aid]++;
        }
        return;
    }

    struct VAgent { int finish_loc; int eta; };
    std::vector<VAgent> vagents;
    const int eta_threshold = 30;
    for (int i = 0; i < N; i++) {
        int t_id = env->curr_task_schedule[i];
        if (t_id == -1) continue;
        auto it = env->task_pool.find(t_id);
        if (it == env->task_pool.end()) continue;
        const auto& task = it->second;
        if (task.idx_next_loc >= (int)task.locations.size()) continue;
        if (task.idx_next_loc == 0) continue;
        int cur = env->curr_states[i].location;
        int eta = 0;
        for (int w = task.idx_next_loc; w < (int)task.locations.size(); w++) {
            eta += s_oracle.distance(cur, task.locations[w], deadline);
            cur = task.locations[w];
        }
        if (eta <= eta_threshold) vagents.push_back({cur, eta});
    }
    int na_virtual = (int)vagents.size();
    int na_total = na_real + na_virtual;

    std::vector<int> tfirst(nt);
    for (int j = 0; j < nt; j++) {
        const auto& task = env->task_pool.at(tasks_vec[j]);
        tfirst[j] = task.locations[task.idx_next_loc];
    }
    auto agent_loc_of = [&](int idx) -> int {
        if (idx < na_real) return env->curr_states.at(agents[idx]).location;
        return vagents[idx - na_real].finish_loc;
    };
    auto agent_ori_of = [&](int idx) -> int {
        if (idx < na_real) return env->curr_states.at(agents[idx]).orientation;
        return -1;
    };
    auto agent_eta_bonus = [&](int idx) -> int {
        if (idx < na_real) return 0;
        return vagents[idx - na_real].eta;
    };
    auto agent_sticky_task = [&](int idx) -> int {
        if (idx < na_real) return s_state.last_assigned[agents[idx]];
        return -1;
    };

    int base_K;
    long long edge_cap;
    {
        const char* ev = std::getenv("CITY_MCMF_K");
        int env_K = 1;
        if (ev) { int parsed = std::atoi(ev); if (parsed >= 1 && parsed <= 128) env_K = parsed; }
        if (env_K == 1) {
            if (na_total >= 5000)      { base_K = 24; edge_cap = 160000; }
            else if (na_total >= 3000) { base_K = 32; edge_cap = 110000; }
            else if (na_total >= 1500) { base_K = 40; edge_cap = 80000;  }
            else                       { base_K = 48; edge_cap = 60000;  }
        } else {
            base_K = env_K;
            edge_cap = (long long)base_K * std::max(1, na_total) + 16;
            if (edge_cap > 500000) edge_cap = 500000;
        }
    }
    const int rev_K  = 24;
    const int STICKY_BONUS = 5;

    bool district_factories_on = true;
    {
        const char* ev = std::getenv("CITY_DISTRICT_FACTORIES");
        if (ev && std::atoi(ev) == 0) district_factories_on = false;
    }
    const int kEscapeT = 64;
    const int kSameZoneBonus = 18;
    const int kNbrZoneBonus  = 9;
    const int kCrossPenalty  = 5;
    const int kDeliveryCrossPenalty = 3;
    const int kPressurePullScale = 4;
    const int kRebalancePeriod = 64;

    const int num_zones = s_grid.num_zones();

    std::vector<int> task_pickup_zone(nt, 0);
    std::vector<int> task_delivery_zone(nt, 0);
    std::vector<int> task_age(nt, 0);
    {
        const int now_t = env->curr_timestep;
        for (int j = 0; j < nt; j++) {
            int pickup_loc = tfirst[j];
            task_pickup_zone[j] = s_grid.zone_of(pickup_loc);
            const auto& task = env->task_pool.at(tasks_vec[j]);
            int last_loc = task.locations.empty() ? pickup_loc : task.locations.back();
            task_delivery_zone[j] = s_grid.zone_of(last_loc);
            auto fit = s_state.task_first_seen.find(tasks_vec[j]);
            int first = (fit != s_state.task_first_seen.end()) ? fit->second : now_t;
            int age = now_t - first;
            if (age < 0) age = 0;
            task_age[j] = age;
        }
    }

    std::vector<int> z_open_pickups(num_zones, 0);
    std::vector<int> z_inbound_delivery(num_zones, 0);
    std::vector<int> z_free_agents(num_zones, 0);
    if (district_factories_on) {
        for (int j = 0; j < nt; j++) {
            z_open_pickups[task_pickup_zone[j]]++;
            z_inbound_delivery[task_delivery_zone[j]]++;
        }
        for (int a = 0; a < na_total; a++) {
            int aloc = agent_loc_of(a);
            int z = s_grid.zone_of(aloc);
            z_free_agents[z]++;
        }
        if (s_state.last_pressure_tick < 0 ||
            env->curr_timestep - s_state.last_pressure_tick >= kRebalancePeriod) {
            s_state.pressure.assign(num_zones, 0);
            for (int z = 0; z < num_zones; z++)
                s_state.pressure[z] = z_open_pickups[z] - z_free_agents[z] + z_inbound_delivery[z];
            s_state.last_pressure_tick = env->curr_timestep;
        }
    }

    std::vector<int> per_K(na_total, base_K);
    for (int a = 0; a < na_total; a++) if (per_K[a] > nt) per_K[a] = nt;

    long long sum_K = 0;
    for (int a = 0; a < na_total; a++) sum_K += per_K[a];
    if (sum_K > edge_cap && sum_K > 0) {
        double scale = (double)edge_cap / (double)sum_K;
        for (int a = 0; a < na_total; a++) {
            int newK = (int)(per_K[a] * scale);
            if (newK < 4) newK = 4;
            if (newK > nt) newK = nt;
            per_K[a] = newK;
        }
    }

    int rev_kk_cap = rev_K;
    if (rev_kk_cap > na_total) rev_kk_cap = na_total;

    std::vector<std::unordered_set<int>> linked_set(na_total);
    std::vector<std::vector<std::pair<int,int>>> cands(na_total);

    const int kCachedCostAgentThreshold = 800;
    const bool use_cached_cost = (na_total >= kCachedCostAgentThreshold);

    auto zone_bias_cost = [&](int agent_zone, int j) -> int {
        if (!district_factories_on) return 0;
        if (task_age[j] >= kEscapeT) return 0;
        int pz = task_pickup_zone[j];
        int dz = task_delivery_zone[j];
        int zd = s_grid.zone_dist(agent_zone, pz);
        int bias = 0;
        if (zd == 0) bias -= kSameZoneBonus;
        else if (zd == 1) bias -= kNbrZoneBonus;
        else bias += kCrossPenalty * (zd - 1);
        bias += kDeliveryCrossPenalty * s_grid.zone_dist(pz, dz);
        int delta = s_state.pressure[pz] - s_state.pressure[agent_zone];
        if (delta > 8) delta = 8;
        if (delta < -8) delta = -8;
        bias -= kPressurePullScale * delta / 4;
        return bias;
    };

    auto add_link = [&](int a, int j) {
        if (linked_set[a].count(j)) return;
        int aloc = agent_loc_of(a);
        int aori = agent_ori_of(a);
        int c = use_cached_cost ? errand_cost_cached(env, aloc, tasks_vec[j])
                                : errand_cost(env, aloc, tasks_vec[j], deadline);
        c += rotation_penalty(aloc, aori, tfirst[j], env->cols);
        c += agent_eta_bonus(a);
        int sticky = agent_sticky_task(a);
        if (sticky != -1 && sticky == tasks_vec[j]) c -= STICKY_BONUS;
        c += zone_bias_cost(s_grid.zone_of(aloc), j);
        cands[a].push_back({c, j});
        linked_set[a].insert(j);
    };

    for (int a = 0; a < na_total; a++) {
        if (Clock::now() >= deadline) break;
        int aloc = agent_loc_of(a);
        int ar = aloc / env->cols, ac = aloc % env->cols;
        int az = s_grid.zone_of(aloc);
        std::vector<std::pair<int,int>> mh(nt);
        for (int j = 0; j < nt; j++) {
            int tr = tfirst[j] / env->cols, tc = tfirst[j] % env->cols;
            int score = std::abs(ar - tr) + std::abs(ac - tc);
            if (district_factories_on && task_age[j] < kEscapeT) {
                int zd = s_grid.zone_dist(az, task_pickup_zone[j]);
                if (zd == 0) score -= kSameZoneBonus;
                else if (zd == 1) score -= kNbrZoneBonus;
                else score += kCrossPenalty * (zd - 1);
            }
            mh[j] = { score, j };
        }
        int kk = per_K[a];
        if (kk > nt) kk = nt;
        if (kk <= 0) continue;
        if (kk < nt) std::partial_sort(mh.begin(), mh.begin() + kk, mh.end());
        else std::sort(mh.begin(), mh.end());
        for (int ki = 0; ki < kk; ki++) add_link(a, mh[ki].second);
        int sticky = agent_sticky_task(a);
        if (sticky != -1) {
            auto sit = task_index.find(sticky);
            if (sit != task_index.end()) add_link(a, sit->second);
        }
    }

    for (int j = 0; j < nt; j++) {
        if (Clock::now() >= deadline) break;
        int have = 0;
        for (int a = 0; a < na_total; a++) if (linked_set[a].count(j)) ++have;
        if (have >= rev_kk_cap) continue;
        int tr = tfirst[j] / env->cols, tc = tfirst[j] % env->cols;
        std::vector<std::pair<int,int>> mh;
        mh.reserve(na_total);
        for (int a = 0; a < na_total; a++) {
            if (linked_set[a].count(j)) continue;
            int aloc = agent_loc_of(a);
            int ar = aloc / env->cols, ac = aloc % env->cols;
            mh.push_back({ std::abs(ar - tr) + std::abs(ac - tc), a });
        }
        int need = std::min(rev_kk_cap - have, (int)mh.size());
        if (need <= 0) continue;
        if (need < (int)mh.size()) std::partial_sort(mh.begin(), mh.begin() + need, mh.end());
        else std::sort(mh.begin(), mh.end());
        for (int ki = 0; ki < need; ki++) add_link(mh[ki].second, j);
    }

    auto match_dl = t_start + std::chrono::milliseconds(std::max(1, tl * 45 / 100));
    if (match_dl > deadline) match_dl = deadline;
    auto solve_dl = (match_dl > deadline) ? deadline : match_dl;
    std::vector<int> assign;
    const int kGreedyAgentThreshold = 800;
    if (na_total >= kGreedyAgentThreshold) {
        std::vector<std::tuple<int,int,int>> edges;
        edges.reserve((size_t)na_total * (size_t)base_K);
        for (int a = 0; a < na_total; a++)
            for (const auto& pr : cands[a]) edges.emplace_back(pr.first, a, pr.second);
        std::sort(edges.begin(), edges.end());
        assign.assign(na_total, -1);
        std::vector<char> task_used(nt, 0);
        for (const auto& e : edges) {
            int a = std::get<1>(e);
            int j = std::get<2>(e);
            if (assign[a] != -1) continue;
            if (task_used[j]) continue;
            assign[a] = j;
            task_used[j] = 1;
        }
    } else {
        assign = solve_assignment(na_total, nt, cands, solve_dl);
    }

    auto opt_dl = t_start + std::chrono::milliseconds(std::max(1, tl * 65 / 100));
    if (opt_dl > deadline) opt_dl = deadline;
    if (na_real >= 2 && Clock::now() < opt_dl) {
        const int CHEB_R = 16;
        const int INF_C = INT_MAX / 4;

        std::vector<int> cur_task(na_real, -1);
        std::vector<int> cur_cost(na_real, 0);
        for (int a = 0; a < na_real; a++) {
            int j = assign[a];
            if (j < 0 || j >= nt) { cur_task[a] = -1; cur_cost[a] = 0; continue; }
            cur_task[a] = j;
            int aloc = agent_loc_of(a);
            int aori = agent_ori_of(a);
            int c = errand_cost_cached(env, aloc, tasks_vec[j]);
            c += rotation_penalty(aloc, aori, tfirst[j], env->cols);
            int sticky = agent_sticky_task(a);
            if (sticky != -1 && sticky == tasks_vec[j]) c -= STICKY_BONUS;
            c += zone_bias_cost(s_grid.zone_of(aloc), j);
            cur_cost[a] = c;
        }

        const int rows = env->rows;
        const int cols = env->cols;
        const int CELL = std::max(1, CHEB_R);
        const int gr = (rows + CELL - 1) / CELL;
        const int gc = (cols + CELL - 1) / CELL;
        std::vector<std::vector<int>> grid((size_t)gr * (size_t)gc);
        std::vector<int> ar_v(na_real), ac_v(na_real);
        for (int a = 0; a < na_real; a++) {
            int loc = agent_loc_of(a);
            int r = loc / cols, c = loc % cols;
            ar_v[a] = r; ac_v[a] = c;
            int gri = std::min(r / CELL, gr - 1);
            int gci = std::min(c / CELL, gc - 1);
            grid[(size_t)gri * (size_t)gc + gci].push_back(a);
        }

        int iter = 0;
        for (int a = 0; a < na_real; a++) {
            if (((++iter) & 63) == 0 && Clock::now() >= opt_dl) break;
            int ja = cur_task[a];
            if (ja < 0) continue;
            int gri = std::min(ar_v[a] / CELL, gr - 1);
            int gci = std::min(ac_v[a] / CELL, gc - 1);
            for (int dr = -1; dr <= 1; dr++) {
                int rr = gri + dr;
                if (rr < 0 || rr >= gr) continue;
                for (int dc = -1; dc <= 1; dc++) {
                    int cc = gci + dc;
                    if (cc < 0 || cc >= gc) continue;
                    const auto& bucket = grid[(size_t)rr * (size_t)gc + cc];
                    for (int b : bucket) {
                        if (b <= a) continue;
                        int jb = cur_task[b];
                        if (jb < 0 || jb == ja) continue;
                        int dxx = ar_v[a] - ar_v[b]; if (dxx < 0) dxx = -dxx;
                        int dyy = ac_v[a] - ac_v[b]; if (dyy < 0) dyy = -dyy;
                        int cheb = (dxx > dyy) ? dxx : dyy;
                        if (cheb > CHEB_R) continue;

                        int aloc = agent_loc_of(a);
                        int aori = agent_ori_of(a);
                        int bloc = agent_loc_of(b);
                        int bori = agent_ori_of(b);
                        int new_a = errand_cost_cached(env, aloc, tasks_vec[jb]);
                        if (new_a >= DistOracle::MAX_DIST) continue;
                        new_a += rotation_penalty(aloc, aori, tfirst[jb], cols);
                        int sa = agent_sticky_task(a);
                        if (sa != -1 && sa == tasks_vec[jb]) new_a -= STICKY_BONUS;
                        new_a += zone_bias_cost(s_grid.zone_of(aloc), jb);

                        int new_b = errand_cost_cached(env, bloc, tasks_vec[ja]);
                        if (new_b >= DistOracle::MAX_DIST) continue;
                        new_b += rotation_penalty(bloc, bori, tfirst[ja], cols);
                        int sb = agent_sticky_task(b);
                        if (sb != -1 && sb == tasks_vec[ja]) new_b -= STICKY_BONUS;
                        new_b += zone_bias_cost(s_grid.zone_of(bloc), ja);

                        if (new_a >= INF_C || new_b >= INF_C) continue;
                        long long old_sum = (long long)cur_cost[a] + (long long)cur_cost[b];
                        long long new_sum = (long long)new_a + (long long)new_b;
                        if (new_sum < old_sum) {
                            cur_task[a] = jb; cur_task[b] = ja;
                            cur_cost[a] = new_a; cur_cost[b] = new_b;
                            assign[a] = jb; assign[b] = ja;
                            ja = jb;
                        }
                    }
                }
            }
        }
    }

    for (int i = 0; i < na_real; i++) {
        int aid = agents[i];
        int chosen = -1;
        if (assign[i] >= 0 && assign[i] < nt) {
            int t_id = tasks_vec[assign[i]];
            auto it = env->task_pool.find(t_id);
            if (it != env->task_pool.end() && it->second.idx_next_loc < (int)it->second.locations.size())
                chosen = t_id;
        }
        if (chosen != -1) {
            proposed_schedule[aid] = chosen;
            s_state.open_agents.erase(aid);
            s_state.open_tasks.erase(chosen);
            s_state.stalled[aid] = 0;
            s_state.last_assigned[aid] = chosen;
        } else {
            int existing = proposed_schedule[aid];
            bool keep = false;
            if (existing != -1) {
                auto it = env->task_pool.find(existing);
                if (it != env->task_pool.end() && it->second.idx_next_loc < (int)it->second.locations.size())
                    keep = true;
            }
            if (!keep) { proposed_schedule[aid] = -1; s_state.last_assigned[aid] = -1; }
            s_state.stalled[aid]++;
        }
    }

    for (int aid = 0; aid < N; aid++) {
        int t_id = proposed_schedule[aid];
        if (t_id == -1) {
            if (s_state.last_assigned[aid] != -1) s_state.last_assigned[aid] = -1;
            continue;
        }
        auto it = env->task_pool.find(t_id);
        if (it == env->task_pool.end() || it->second.idx_next_loc >= (int)it->second.locations.size()) {
            proposed_schedule[aid] = -1;
            s_state.last_assigned[aid] = -1;
        } else {
            s_state.last_assigned[aid] = t_id;
        }
    }

    {
        std::unordered_map<int,int> agent_match_idx;
        agent_match_idx.reserve((size_t)na_real * 2 + 1);
        for (int i = 0; i < na_real; i++) agent_match_idx[agents[i]] = i;

        std::unordered_set<int> claimed;
        claimed.reserve((size_t)N * 2 + 1);
        for (int aid = 0; aid < N; aid++)
            if (proposed_schedule[aid] >= 0) claimed.insert(proposed_schedule[aid]);

        auto chain_reachable = [&](int loc, int t_id) -> bool {
            auto it = env->task_pool.find(t_id);
            if (it == env->task_pool.end()) return false;
            const auto& task = it->second;
            int prev = loc;
            for (int j = task.idx_next_loc; j < (int)task.locations.size(); j++) {
                if (!s_oracle.reachable(prev, task.locations[j], deadline)) return false;
                prev = task.locations[j];
            }
            return true;
        };

        for (int aid = 0; aid < N; aid++) {
            int t_id = proposed_schedule[aid];
            if (t_id < 0) continue;
            int loc = env->curr_states[aid].location;
            if (chain_reachable(loc, t_id)) continue;

            claimed.erase(t_id);
            proposed_schedule[aid] = -1;
            if (s_state.last_assigned[aid] == t_id) s_state.last_assigned[aid] = -1;

            auto mit = agent_match_idx.find(aid);
            if (mit != agent_match_idx.end()) {
                int best_task = -1, best_cost = INT_MAX;
                for (const auto& pr : cands[mit->second]) {
                    if (pr.first >= best_cost) continue;
                    int cand_t = tasks_vec[pr.second];
                    if (cand_t == t_id || claimed.count(cand_t)) continue;
                    auto tit = env->task_pool.find(cand_t);
                    if (tit == env->task_pool.end()) continue;
                    if (tit->second.idx_next_loc >= (int)tit->second.locations.size()) continue;
                    if (!chain_reachable(loc, cand_t)) continue;
                    best_cost = pr.first; best_task = cand_t;
                }
                if (best_task >= 0) {
                    proposed_schedule[aid] = best_task;
                    claimed.insert(best_task);
                    s_state.open_agents.erase(aid);
                    s_state.open_tasks.erase(best_task);
                    s_state.stalled[aid] = 0;
                    s_state.last_assigned[aid] = best_task;
                }
            }
        }
    }

    if (env_on("CITY_RTADM", true) && s_rt_cap != INT_MAX && s_free_cells > 0) {
        int cap = s_rt_cap;
        if (cap < N) {
            int locked = 0;
            std::vector<std::pair<int,int>> parkable;
            parkable.reserve(N);
            for (int aid = 0; aid < N; aid++) {
                int pt = proposed_schedule[aid];
                if (pt < 0) continue;
                int committed = env->curr_task_schedule[aid];
                bool opened = false;
                if (committed != -1) {
                    auto cit = env->task_pool.find(committed);
                    if (cit != env->task_pool.end() &&
                        cit->second.idx_next_loc > 0 &&
                        cit->second.idx_next_loc < (int)cit->second.locations.size())
                        opened = true;
                }
                if (opened) { locked++; continue; }
                int loc = env->curr_states[aid].location;
                int c = errand_cost_cached(env, loc, pt);
                parkable.push_back({c, aid});
            }
            int budget = cap - locked;
            if (budget < 0) budget = 0;
            if ((int)parkable.size() > budget) {
                std::nth_element(parkable.begin(), parkable.begin() + budget, parkable.end());
                for (int k = budget; k < (int)parkable.size(); k++) {
                    int aid = parkable[k].second;
                    int pt = proposed_schedule[aid];
                    proposed_schedule[aid] = -1;
                    s_state.last_assigned[aid] = -1;
                    s_state.open_agents.insert(aid);
                    if (pt >= 0) {
                        auto pit = env->task_pool.find(pt);
                        if (pit != env->task_pool.end() &&
                            pit->second.idx_next_loc < (int)pit->second.locations.size())
                            s_state.open_tasks.insert(pt);
                    }
                }
            }
        }
    }
}

}

void schedule_initialize(int time_limit_ms, SharedEnvironment* env) {
    sched_initialize(time_limit_ms, env);
}

void schedule_plan(int time_limit_ms, std::vector<int>& proposed_schedule, SharedEnvironment* env) {
    sched_plan(time_limit_ms, proposed_schedule, env);
}

}
