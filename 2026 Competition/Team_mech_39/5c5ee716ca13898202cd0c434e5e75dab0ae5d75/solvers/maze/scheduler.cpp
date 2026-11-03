#include "maze/scheduler.hpp"
#include "maze/planner.hpp"
#include "Tasks.h"

#include <vector>
#include <queue>
#include <tuple>
#include <algorithm>
#include <atomic>
#include <thread>
#include <chrono>
#include <cstdlib>

namespace maze {
namespace {

using Clock = std::chrono::steady_clock;
inline double env_double(const char* k, double d) { const char* v = std::getenv(k); return v ? std::atof(v) : d; }
inline int    env_int(const char* k, int d)       { const char* v = std::getenv(k); return v ? std::atoi(v) : d; }

int    G_THREADS = 32;
double G_MULT    = 5.0;
const uint32_t BIG = 1u << 30;

int    g_rows = 0, g_cols = 0;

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
std::vector<int>      g_free_robots;
std::vector<int>      g_free_tasks;
std::vector<int>      g_ts_updated;
std::vector<std::vector<std::pair<uint32_t, uint32_t>>> g_dp;

inline uint64_t pair_dist(int r, int t) {
    uint32_t approach = core::dist((uint32_t)g_robot_node[r], g_task_pickup[t]);
    uint64_t d = (uint64_t)(G_MULT * approach) + g_task_chain[t];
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

    for (int t : g_free_tasks) { if (t >= 0 && t < (int)g_task_free.size()) { g_task_free[t] = 0; g_task_used[t] = 0; } }
    g_free_robots.clear();
    g_free_tasks.clear();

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

    for (int r : g_free_robots)
        g_robot_node[r] = (int)core::graph_node(env->curr_states[r].location, env->curr_states[r].orientation);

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
}

void greedy(SharedEnvironment* env, Clock::time_point end) {

    using HItem = std::tuple<uint32_t, int, int>;
    std::priority_queue<HItem, std::vector<HItem>, std::greater<HItem>> heap;
    for (int r : g_free_robots)
        if (!g_dp[r].empty()) heap.emplace(g_dp[r][0].first, r, 0);

    int allowed = (int)g_free_robots.size();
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
            if (ni < (int)g_dp[r].size()) heap.emplace(g_dp[r][ni].first, r, ni);
            continue;
        }
        g_desire[r] = t;
        g_task_used[t] = 1;
        allowed--;
    }
}

}

void schedule_initialize(int time_limit_ms, SharedEnvironment* env) {
    g_rows = env->rows; g_cols = env->cols;
    G_THREADS = env_int("MAZE_THREADS", 32);
    if (G_THREADS < 1) G_THREADS = 1;
    G_MULT = env_double("MAZE_MULT", 5.0);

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
