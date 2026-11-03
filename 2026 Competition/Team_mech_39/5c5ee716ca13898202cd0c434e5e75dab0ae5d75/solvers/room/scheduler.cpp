#include "room/scheduler.hpp"
#include "room/planner.hpp"
#include "Tasks.h"

#include <vector>
#include <queue>
#include <tuple>
#include <algorithm>
#include <atomic>
#include <thread>
#include <chrono>
#include <cstdlib>

namespace room {
namespace {

using Clock = std::chrono::steady_clock;
inline double env_double(const char* k, double d) { const char* v = std::getenv(k); return v ? std::atof(v) : d; }
inline int    env_int(const char* k, int d)       { const char* v = std::getenv(k); return v ? std::atoi(v) : d; }
inline bool   env_flag(const char* k, bool d)     { const char* v = std::getenv(k); return v ? (std::atoi(v) != 0) : d; }

int    G_THREADS = 32;
double G_MULT    = 5.0;
double G_ROOM_W  = 70.0;
double G_DELAY_DOOR_W = 20.0;
double G_PAIR_LOAD_W = 35.0;
double G_DEST_LOAD_W = 6.0;
const uint32_t BIG = 1u << 30;

int    g_rows = 0, g_cols = 0;
int    g_room_h = 16, g_room_w = 16;
int    g_delayed_door = 0;
bool   G_METER = true;
double G_METER_BUDGET = 20000.0;
double G_METER_APPROACH = 30.0;
int    G_METER_MIN = 40;
int    G_METER_CAP_OVERRIDE = 0;
int    g_meter_cap = 1 << 30;

std::vector<char> g_doorish;

std::vector<int>      g_task_pickup;
std::vector<uint32_t> g_task_chain;
std::vector<char>     g_task_free;
std::vector<char>     g_task_used;

void ensure_cap(size_t n) {
    if (g_task_pickup.size() < n) {
        g_task_pickup.resize(n, -1);
        g_task_chain.resize(n, 0);
        g_task_free.resize(n, 0);
        g_task_used.resize(n, 0);
    }
}

std::vector<int>      g_desire;
std::vector<int>      g_robot_node;
std::vector<int>      g_robot_loc;
std::vector<int>      g_free_robots;
std::vector<int>      g_free_tasks;
std::vector<int>      g_ts_updated;
std::vector<std::vector<std::pair<uint32_t, uint32_t>>> g_dp;

inline bool valid_loc(int loc) {
    return loc >= 0 && loc < g_rows * g_cols;
}

inline int room_row_count() {
    return g_room_h > 0 ? (g_rows + g_room_h - 1) / g_room_h : 1;
}

inline int room_col_count() {
    return g_room_w > 0 ? (g_cols + g_room_w - 1) / g_room_w : 1;
}

inline int room_id(int loc) {
    if (!valid_loc(loc)) return -1;
    int rr = room_row_count();
    int cc = room_col_count();
    int r = loc / g_cols, c = loc % g_cols;
    int a = g_room_h > 0 ? r / g_room_h : 0;
    int b = g_room_w > 0 ? c / g_room_w : 0;
    if (a < 0) a = 0;
    if (b < 0) b = 0;
    if (a >= rr) a = rr - 1;
    if (b >= cc) b = cc - 1;
    return a * cc + b;
}

inline int room_dist(int a, int b) {
    if (!valid_loc(a) || !valid_loc(b)) return 0;
    int ar = a / g_cols, ac = a % g_cols;
    int br = b / g_cols, bc = b % g_cols;
    int ah = g_room_h > 0 ? ar / g_room_h : 0;
    int aw = g_room_w > 0 ? ac / g_room_w : 0;
    int bh = g_room_h > 0 ? br / g_room_h : 0;
    int bw = g_room_w > 0 ? bc / g_room_w : 0;
    return std::abs(ah - bh) + std::abs(aw - bw);
}

inline bool near_doorish(int loc) {
    if (!valid_loc(loc) || g_doorish.empty()) return false;
    if (g_doorish[loc]) return true;
    int r = loc / g_cols, c = loc % g_cols;
    if (c + 1 < g_cols && g_doorish[loc + 1]) return true;
    if (c > 0 && g_doorish[loc - 1]) return true;
    if (r + 1 < g_rows && g_doorish[loc + g_cols]) return true;
    if (r > 0 && g_doorish[loc - g_cols]) return true;
    return false;
}

void build_doorish(SharedEnvironment* env) {
    int sz = g_rows * g_cols;
    g_doorish.assign(sz, 0);
    auto free_at = [&](int loc) {
        return loc >= 0 && loc < sz && loc < (int)env->map.size() && env->map[loc] == 0;
    };
    for (int loc = 0; loc < sz; loc++) {
        if (!free_at(loc)) continue;
        int r = loc / g_cols, c = loc % g_cols;
        bool e = c + 1 < g_cols && free_at(loc + 1);
        bool w = c > 0 && free_at(loc - 1);
        bool s = r + 1 < g_rows && free_at(loc + g_cols);
        bool n = r > 0 && free_at(loc - g_cols);
        int deg = (e ? 1 : 0) + (w ? 1 : 0) + (s ? 1 : 0) + (n ? 1 : 0);
        bool horizontal = e && w && !n && !s;
        bool vertical = n && s && !e && !w;
        if (deg <= 2 && (horizontal || vertical)) g_doorish[loc] = 1;
    }
}

inline uint64_t pair_dist(int r, int t) {
    uint32_t approach = core::dist((uint32_t)g_robot_node[r], g_task_pickup[t]);
    uint64_t d = (uint64_t)(G_MULT * approach) + g_task_chain[t];
    int cross = room_dist(g_robot_loc[r], g_task_pickup[t]);
    if (cross > 0) {
        double extra = G_ROOM_W * (double)cross;
        if (g_delayed_door > 0) extra += G_DELAY_DOOR_W * (double)cross * (double)std::min(g_delayed_door, 8);
        if (extra > 0.0) d += (uint64_t)(extra + 0.5);
    }
    return d;
}

void rebuild_dp_range(SharedEnvironment* env, const std::vector<int>& order, Clock::time_point end) {
    std::atomic<int> cursor{0};
    auto work = [&]() {
        int i;
        while ((i = cursor.fetch_add(1)) < (int)order.size()) {
            if (Clock::now() >= end) break;
            int r = order[i];
            auto& row = g_dp[r];
            row.clear();
            row.reserve(g_free_tasks.size());
            for (int t : g_free_tasks) row.emplace_back((uint32_t)pair_dist(r, t), (uint32_t)t);
            std::sort(row.begin(), row.end());
            g_ts_updated[r] = env->curr_timestep + 1;
        }
    };
    int nthr = std::max(1, G_THREADS);
    std::vector<std::thread> th;
    for (int k = 0; k < nthr; k++) th.emplace_back(work);
    for (auto& t : th) t.join();
}

void update(SharedEnvironment* env) {
    const int N = env->num_of_agents;
    g_desire.assign(N, -1);
    if ((int)g_ts_updated.size() != N) g_ts_updated.assign(N, -1);
    if ((int)g_dp.size() != N) g_dp.resize(N);
    if ((int)g_robot_node.size() != N) g_robot_node.assign(N, 0);
    if ((int)g_robot_loc.size() != N) g_robot_loc.assign(N, -1);

    for (int t : g_free_tasks) { if (t >= 0 && t < (int)g_task_free.size()) { g_task_free[t] = 0; g_task_used[t] = 0; } }
    g_free_robots.clear();
    g_free_tasks.clear();

    g_delayed_door = 0;
    for (int r = 0; r < N && r < (int)env->system_states.size(); r++) {
        int loc = env->system_states[r].location;
        if (env->system_states[r].delay.inDelay && near_doorish(loc)) g_delayed_door++;
    }

    int max_t = -1;
    for (auto& kv : env->task_pool) {
        Task& task = kv.second;
        if (task.agent_assigned == -1 || task.idx_next_loc == 0) {
            g_free_tasks.push_back(kv.first);
            if (kv.first > max_t) max_t = kv.first;
        }
    }
    ensure_cap((size_t)max_t + 1);

    for (int r = 0; r < N; r++) {
        int t = env->curr_task_schedule[r];
        auto it = env->task_pool.find(t);
        if (it != env->task_pool.end() && it->second.idx_next_loc != 0) { g_desire[r] = t; continue; }
        if (it == env->task_pool.end() || it->second.idx_next_loc == 0) g_free_robots.push_back(r);
    }

    for (int r : g_free_robots) {
        g_robot_loc[r] = env->curr_states[r].location;
        g_robot_node[r] = (int)core::graph_node(env->curr_states[r].location, env->curr_states[r].orientation);
    }

    for (int t : g_free_tasks) {
        Task& task = env->task_pool[t];
        g_task_free[t] = 1;
        g_task_used[t] = 0;
        g_task_pickup[t] = task.locations.empty() ? -1 : task.locations[0];
        uint32_t chain = 0;
        for (size_t i = 0; i + 1 < task.locations.size(); i++) {
            uint32_t node = core::graph_node(task.locations[i], 0);
            chain += core::dist(node, task.locations[i + 1]);
        }
        g_task_chain[t] = chain;
    }

    if (G_METER_CAP_OVERRIDE > 0) {
        g_meter_cap = G_METER_CAP_OVERRIDE;
    } else if (G_METER && !g_free_tasks.empty()) {
        double sum_j = 0.0; int nj = 0;
        for (int t : g_free_tasks) { sum_j += (double)g_task_chain[t]; nj++; }
        double avg_j = (nj > 0 ? sum_j / nj : 0.0) + G_METER_APPROACH;
        int cap = (int)(G_METER_BUDGET / (avg_j > 1.0 ? avg_j : 1.0));
        if (cap < G_METER_MIN) cap = G_METER_MIN;
        if (cap > env->num_of_agents) cap = env->num_of_agents;
        g_meter_cap = cap;
    } else {
        g_meter_cap = 1 << 30;
    }
}

void greedy(SharedEnvironment* env, Clock::time_point end) {

    using HItem = std::tuple<uint64_t, int, int>;
    std::priority_queue<HItem, std::vector<HItem>, std::greater<HItem>> heap;
    for (int r : g_free_robots)
        if (!g_dp[r].empty()) heap.emplace((uint64_t)g_dp[r][0].first, r, 0);

    int rooms = std::max(1, room_row_count() * room_col_count());
    std::vector<int> pair_load(rooms * rooms, 0);
    std::vector<int> dest_load(rooms, 0);

    auto adjusted = [&](int r, int t, int index) -> uint64_t {
        uint64_t d = (uint64_t)g_dp[r][index].first;
        int a = room_id(g_robot_loc[r]);
        int b = room_id(g_task_pickup[t]);
        if (a >= 0 && b >= 0 && a != b) {
            double extra = G_PAIR_LOAD_W * (double)pair_load[a * rooms + b] + G_DEST_LOAD_W * (double)dest_load[b];
            if (g_delayed_door > 0) extra *= 1.0 + 0.15 * (double)std::min(g_delayed_door, 8);
            if (extra > 0.0) d += (uint64_t)(extra + 0.5);
        }
        return d;
    };

    int allowed = (int)g_free_robots.size();
    if (G_METER || G_METER_CAP_OVERRIDE > 0) {
        int active_now = env->num_of_agents - (int)g_free_robots.size();
        int slots = g_meter_cap - active_now;
        if (slots < 0) slots = 0;
        if (slots < allowed) allowed = slots;
    }
    int guard = 0;
    while (!heap.empty() && allowed > 0) {
        if ((++guard & 1023) == 0 && Clock::now() >= end) break;
        auto [dist, r, index] = heap.top();
        heap.pop();
        int t = (int)g_dp[r][index].second;
        bool ok = (t >= 0 && t < (int)g_task_free.size() && g_task_free[t] && !g_task_used[t] &&
                   env->task_pool.find(t) != env->task_pool.end());
        if (!ok) {
            int ni = index + 1;
            if (ni < (int)g_dp[r].size()) heap.emplace((uint64_t)g_dp[r][ni].first, r, ni);
            continue;
        }
        uint64_t nd = adjusted(r, t, index);
        if (dist < nd) {
            heap.emplace(nd, r, index);
            continue;
        }
        g_desire[r] = t;
        g_task_used[t] = 1;
        int a = room_id(g_robot_loc[r]);
        int b = room_id(g_task_pickup[t]);
        if (a >= 0 && b >= 0 && a != b) {
            pair_load[a * rooms + b]++;
            dest_load[b]++;
        }
        allowed--;
    }
}

}

void schedule_initialize(int time_limit_ms, SharedEnvironment* env) {
    g_rows = env->rows; g_cols = env->cols;
    G_THREADS = env_int("ROOM_THREADS", 32);
    if (G_THREADS < 1) G_THREADS = 1;
    G_MULT = env_double("ROOM_MULT", 5.0);
    G_ROOM_W = env_double("ROOM_ASSIGN_ROOM_W", 70.0);
    G_DELAY_DOOR_W = env_double("ROOM_ASSIGN_DELAY_DOOR_W", 20.0);
    G_PAIR_LOAD_W = env_double("ROOM_ASSIGN_PAIR_LOAD_W", 35.0);
    G_DEST_LOAD_W = env_double("ROOM_ASSIGN_DEST_LOAD_W", 6.0);
    G_METER = env_flag("ROOM_METER", true);
    G_METER_BUDGET = env_double("ROOM_METER_BUDGET", 20000.0);
    G_METER_APPROACH = env_double("ROOM_METER_APPROACH", 30.0);
    G_METER_MIN = env_int("ROOM_METER_MIN", 40);
    G_METER_CAP_OVERRIDE = env_int("ROOM_METER_CAP", 0);
    g_room_h = env_int("ROOM_ASSIGN_ROOM_H", g_rows >= 4 ? g_rows / 4 : g_rows);
    g_room_w = env_int("ROOM_ASSIGN_ROOM_WID", g_cols >= 4 ? g_cols / 4 : g_cols);
    if (g_room_h < 1) g_room_h = 1;
    if (g_room_w < 1) g_room_w = 1;

    build_doorish(env);
    core::build_once(time_limit_ms, env);
    g_free_robots.clear();
    g_free_tasks.clear();
}

void schedule_plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env) {
    const int N = env->num_of_agents;
    if ((int)proposed_schedule.size() != N) proposed_schedule.assign(N, -1);
    if (!core::ready()) core::build_once(time_limit, env);

    double scale = env_double("LORR_CPU_SCALE", 1.0);
    int margin = (int)(10.0 * scale);
    int budget = std::max(1, time_limit - margin);
    Clock::time_point t0 = Clock::now();
    Clock::time_point overall_end = t0 + std::chrono::milliseconds(budget);

    update(env);

    if (!g_free_robots.empty() && !g_free_tasks.empty()) {

        std::vector<int> order = g_free_robots;
        std::stable_sort(order.begin(), order.end(),
                         [&](int a, int b) { return g_ts_updated[a] < g_ts_updated[b]; });
        long long rb_ms = std::min<long long>((long long)(350.0 * scale), (long long)(budget) * 7 / 10);
        Clock::time_point rebuild_end = std::min(overall_end, Clock::now() + std::chrono::milliseconds(rb_ms));
        rebuild_dp_range(env, order, rebuild_end);
        greedy(env, overall_end);
    }

    for (int r = 0; r < N; r++) proposed_schedule[r] = g_desire[r];
}

}
