#include <scheduler/ssp/ssp_greedy_scheduler.hpp>

#include <environment/heuristic_matrix.hpp>
#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>
#include <vector>


namespace straple {

uint32_t SspGreedyScheduler::get_dist(uint32_t r, uint32_t t) const {
    if (t == kNoTask) {
        return kUnreachablePenalty;
    }
    const uint32_t source = robots[r].node;
    const uint64_t dist_to_target = get_hm().get(source, task_target[t]);
    const uint64_t dist = dist_to_target * source_weight + task_metric[t];
    constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
    return static_cast<uint32_t>(std::min(dist, kMax));
}

void SspGreedyScheduler::on_update_begin(uint32_t /*timestep*/) {
    const auto &cfg = get_config().scheduler.ssp_greedy;
    source_weight = std::max<uint32_t>(1, cfg.source_weight);
    threshold     = std::max<uint32_t>(1, cfg.threshold);
    k_topk        = std::max<uint32_t>(1, cfg.k);
}

void SspGreedyScheduler::solve_ssp(TimePoint end_time) {
    const uint32_t n = static_cast<uint32_t>(free_robots.size());
    const uint32_t m = static_cast<uint32_t>(free_tasks.size());
    if (n == 0 || m == 0) {
        return;
    }

    // Vertex layout: 0 = source, [1..N] = robots, [N+1..N+M] = tasks, N+M+1 = sink.
    const uint32_t SRC = 0;
    const uint32_t SINK = n + m + 1;
    const uint32_t V = n + m + 2;

    struct Edge {
        uint32_t to;
        int32_t cap;
        int64_t cost;
        uint32_t rev;
    };
    std::vector<std::vector<Edge>> g(V);
    auto add_edge = [&](uint32_t u, uint32_t v, int32_t cap, int64_t cost) {
        const uint32_t ru = static_cast<uint32_t>(g[v].size());
        const uint32_t rv = static_cast<uint32_t>(g[u].size());
        g[u].push_back({v, cap, cost, ru});
        g[v].push_back({u, 0, -cost, rv});
    };

    for (uint32_t i = 0; i < n; i++) {
        add_edge(SRC, 1 + i, 1, 0);
    }
    for (uint32_t j = 0; j < m; j++) {
        add_edge(1 + n + j, SINK, 1, 0);
    }

    std::vector<uint32_t> task_to_v(task_to_robot.size(), std::numeric_limits<uint32_t>::max());
    for (uint32_t j = 0; j < m; j++) {
        task_to_v[free_tasks[j]] = 1 + n + j;
    }

    // Robot → task edges (cost = dist, cap 1) для top-K задач.
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t r = free_robots[i];
        const auto &row = dp[r];
        const uint32_t take = std::min(k_topk, static_cast<uint32_t>(row.size()));
        for (uint32_t k = 0; k < take; k++) {
            const uint32_t d = row[k].first;
            const uint32_t t = row[k].second;
            const uint32_t v_task = task_to_v[t];
            if (v_task == std::numeric_limits<uint32_t>::max()) {
                continue;
            }
            add_edge(1 + i, v_task, 1, static_cast<int64_t>(d));
        }
    }

    // Successive Shortest Path с Dijkstra + потенциалы.
    constexpr int64_t kInf = std::numeric_limits<int64_t>::max() / 4;
    std::vector<int64_t> h(V, 0);

    while (true) {
        if (get_now() >= end_time) {
            break;
        }

        std::vector<int64_t> dist(V, kInf);
        std::vector<uint32_t> prev_v(V, std::numeric_limits<uint32_t>::max());
        std::vector<uint32_t> prev_e(V, std::numeric_limits<uint32_t>::max());
        std::vector<char> visited(V, 0);
        using Entry = std::pair<int64_t, uint32_t>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<>> pq;
        dist[SRC] = 0;
        pq.push({0, SRC});
        while (!pq.empty()) {
            auto [d, u] = pq.top();
            pq.pop();
            if (visited[u]) {
                continue;
            }
            visited[u] = 1;
            for (uint32_t ei = 0; ei < g[u].size(); ei++) {
                const auto &e = g[u][ei];
                if (e.cap <= 0) {
                    continue;
                }
                const int64_t reduced = e.cost + h[u] - h[e.to];
                ASSERT(reduced >= 0, 720, "ssp: negative reduced cost");
                const int64_t nd = d + reduced;
                if (nd < dist[e.to]) {
                    dist[e.to] = nd;
                    prev_v[e.to] = u;
                    prev_e[e.to] = ei;
                    pq.push({nd, e.to});
                }
            }
        }

        if (dist[SINK] >= kInf) {
            break;  // нет augmenting path
        }

        for (uint32_t v = 0; v < V; v++) {
            if (dist[v] < kInf) {
                h[v] += dist[v];
            }
        }

        uint32_t v = SINK;
        while (v != SRC) {
            const uint32_t pu = prev_v[v];
            const uint32_t pe = prev_e[v];
            ASSERT(pu != std::numeric_limits<uint32_t>::max(), 721, "ssp: missing prev");
            g[pu][pe].cap -= 1;
            g[v][g[pu][pe].rev].cap += 1;
            v = pu;
        }
    }

    // Извлекаем assignments: robot vertex с исходящим robot→task edge у которого cap=0.
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t v_robot = 1 + i;
        const uint32_t r = free_robots[i];
        for (const auto &e : g[v_robot]) {
            if (e.to >= 1 + n && e.to < 1 + n + m && e.cap == 0) {
                const uint32_t j = e.to - (1 + n);
                const uint32_t t = free_tasks[j];
                if (!task_pool.contains(t)) {
                    continue;
                }
                if (task_pool.at(t).agent_assigned != kNoRobot) {
                    continue;
                }
                if (task_to_robot[t] != kNoRobot) {
                    continue;
                }
                add(r, t);
                stats_.assigned++;
                break;
            }
        }
    }
}

void SspGreedyScheduler::solve(TimePoint end_time) {
    Timer timer_solve;
    {
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(
                end_time - get_now()).count();
        stats_.solve_budget_remaining_us = remaining;
    }
    for (uint32_t r : free_robots) {
        remove(r);
    }

    const uint32_t n = static_cast<uint32_t>(free_robots.size());
    if (n > 0 && n < threshold) {
        solve_ssp(end_time);
    } else {
        solve_greedy_heap(end_time);
    }

    validate();
    fallback_fill();

    stats_.solve_ms = static_cast<double>(timer_solve.get_ns()) / 1e6;
}

} // namespace straple
