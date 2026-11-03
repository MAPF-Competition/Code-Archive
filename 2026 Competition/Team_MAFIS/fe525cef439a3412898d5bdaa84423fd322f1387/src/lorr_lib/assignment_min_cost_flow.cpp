#include "lorr_lib/Assignment.h"

#include <algorithm>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace lorr {

// Graph: source(0) -> agents(1..N) -> tasks(N+1..N+M) -> sink(N+M+1)
// Edge capacity 1 everywhere. Cost: source/sink edges = 0, agent->task edge = cost_matrix value.
struct Edge {
    int to;
    int cap;
    float cost;
    int rev;     // index of reverse edge in graph[to]
};

static std::vector<int> ssp_min_cost_flow(
    int num_nodes, int source, int sink,
    std::vector<std::vector<Edge>>& graph) {

    const float INF = std::numeric_limits<float>::infinity();
    std::vector<int> result_prev_node(num_nodes, -1);
    std::vector<int> result_prev_edge(num_nodes, -1);

    std::vector<int> agent_to_task(num_nodes, -1);

    while (true) {
        std::vector<float> dist(num_nodes, INF);
        std::vector<int> prev_node(num_nodes, -1), prev_edge(num_nodes, -1);
        std::vector<char> in_queue(num_nodes, 0);
        std::queue<int> q;
        dist[source] = 0;
        q.push(source);
        in_queue[source] = 1;
        while (!q.empty()) {
            int u = q.front(); q.pop();
            in_queue[u] = 0;
            for (int i = 0; i < (int)graph[u].size(); ++i) {
                const Edge& e = graph[u][i];
                if (e.cap <= 0) continue;
                if (dist[u] + e.cost < dist[e.to] - 1e-9f) {
                    dist[e.to] = dist[u] + e.cost;
                    prev_node[e.to] = u;
                    prev_edge[e.to] = i;
                    if (!in_queue[e.to]) { q.push(e.to); in_queue[e.to] = 1; }
                }
            }
        }
        if (dist[sink] == INF) break;
        // Augment by 1 along path from source to sink
        int v = sink;
        while (v != source) {
            int u = prev_node[v];
            int idx = prev_edge[v];
            graph[u][idx].cap -= 1;
            graph[v][graph[u][idx].rev].cap += 1;
            v = u;
        }
    }
    return agent_to_task;
}

std::vector<int> MinCostFlowSolver::solve(
    const std::vector<AgentRef>& agents,
    const std::vector<TaskRef>& tasks,
    const std::vector<std::vector<int>>& candidates,
    CostMatrix& cm,
    int /*time_limit_ms*/) {

    int n = (int)agents.size();
    std::unordered_map<int, int> task_id_to_idx;
    for (int i = 0; i < (int)tasks.size(); ++i) task_id_to_idx[tasks[i].task_id] = i;
    int m = (int)tasks.size();

    int num_nodes = 2 + n + m;
    int source = 0, sink = 1 + n + m;

    std::vector<std::vector<Edge>> graph(num_nodes);
    auto add_edge = [&](int u, int v, int cap, float cost) {
        graph[u].push_back({v, cap, cost, (int)graph[v].size()});
        graph[v].push_back({u, 0, -cost, (int)graph[u].size() - 1});
    };

    for (int i = 0; i < n; ++i) add_edge(source, 1 + i, 1, 0.0f);
    for (int j = 0; j < m; ++j) add_edge(1 + n + j, sink, 1, 0.0f);
    for (int i = 0; i < n; ++i) {
        for (int tid : candidates[i]) {
            auto it = task_id_to_idx.find(tid);
            if (it == task_id_to_idx.end()) continue;
            float c = cm.cost(agents[i], tasks[it->second]);
            add_edge(1 + i, 1 + n + it->second, 1, c);
        }
    }

    // Run SSP
    ssp_min_cost_flow(num_nodes, source, sink, graph);

    // Extract agent->task assignments by scanning forward edges from agent layer.
    std::vector<int> assignment(n, -1);
    for (int i = 0; i < n; ++i) {
        for (const Edge& e : graph[1 + i]) {
            if (e.to >= 1 + n && e.to < 1 + n + m && e.cap == 0) {
                int task_idx = e.to - (1 + n);
                assignment[i] = tasks[task_idx].task_id;
                break;
            }
        }
    }
    return assignment;
}

}  // namespace lorr
