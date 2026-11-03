#include "scheduler.h"
#include "lacam.h"
#include "const.h"
#include "default_planner/scheduler.h"
#include <random>
#include <chrono>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <climits>
#include <algorithm>

#ifdef USE_LEMON
#include <lemon/network_simplex.h>
#include <lemon/smart_graph.h>
#endif

namespace {

// Built-in min-cost max-flow (SSP + Johnson's potentials) — fallback when LEMON is unavailable
struct MCF {
    struct Edge { int to, rev, cap, cost; };
    int n;
    std::vector<std::vector<Edge>> adj;
    std::vector<int> pot, dist, parent, parent_edge;

    MCF(int n) : n(n), adj(n), pot(n, 0), dist(n), parent(n), parent_edge(n) {}

    void add_edge(int u, int v, int cap, int cost) {
        adj[u].push_back({v, (int)adj[v].size(), cap, cost});
        adj[v].push_back({u, (int)adj[u].size() - 1, 0, -cost});
    }

    std::pair<int,int> min_cost_flow(int s, int t, int maxf) {
        int flow = 0, cost = 0;
        while (flow < maxf) {
            std::fill(dist.begin(), dist.end(), INT_MAX / 2);
            dist[s] = 0;
            std::priority_queue<std::pair<int,int>,
                std::vector<std::pair<int,int>>,
                std::greater<std::pair<int,int>>> pq;
            pq.push({0, s});
            while (!pq.empty()) {
                auto [d, u] = pq.top(); pq.pop();
                if (dist[u] < d) continue;
                for (int i = 0; i < (int)adj[u].size(); i++) {
                    auto& e = adj[u][i];
                    if (e.cap > 0) {
                        int nd = d + e.cost + pot[u] - pot[e.to];
                        if (nd < dist[e.to]) {
                            dist[e.to] = nd;
                            parent[e.to] = u;
                            parent_edge[e.to] = i;
                            pq.push({nd, e.to});
                        }
                    }
                }
            }
            if (dist[t] >= INT_MAX / 2) break;
            for (int i = 0; i < n; i++)
                if (dist[i] < INT_MAX / 2) pot[i] += dist[i];
            int f = maxf - flow;
            for (int v = t; v != s; v = parent[v])
                f = std::min(f, adj[parent[v]][parent_edge[v]].cap);
            for (int v = t; v != s; v = parent[v]) {
                auto& e = adj[parent[v]][parent_edge[v]];
                e.cap -= f;
                adj[v][e.rev].cap += f;
            }
            flow += f;
            cost += f * pot[t];
        }
        return {flow, cost};
    }
};

// Trace flow from agent locations to extract assignments
static void trace_flow(MCF& mcf, SharedEnvironment* env, int src, int snk,
    int cell_base, std::vector<int>& agent_list,
    std::vector<int>& task_list, std::vector<int>& proposed_schedule,
    std::unordered_set<int>& free_agents, std::unordered_set<int>& free_tasks)
{
    int map_size = env->rows * env->cols;
    std::unordered_map<int, std::vector<int>> loc_to_agents;
    for (int a : agent_list)
        loc_to_agents[env->curr_states[a].location].push_back(a);

    std::unordered_map<int, std::vector<int>> loc_to_tasks;
    for (int t_id : task_list)
        loc_to_tasks[env->task_pool[t_id].locations[0]].push_back(t_id);

    auto remaining_tasks = loc_to_tasks;

    for (auto& [loc, agents] : loc_to_agents)
    {
        int node = cell_base + loc;
        // Check flow from source to this node via reverse edge capacity
        int flow_to_agent = 0;
        for (auto& e : mcf.adj[src])
            if (e.to == node) { flow_to_agent = mcf.adj[node][e.rev].cap; break; }
        if (flow_to_agent <= 0) continue;

        for (int k = 0; k < flow_to_agent && k < (int)agents.size(); k++)
        {
            int agent_id = agents[k];
            int assigned = -1;
            int cur = node;

            // Follow positive flow edges through the graph to a sink node
            for (int step = 0; step < map_size * 3 && assigned == -1; step++)
            {
                // Check if current node has flow to sink
                for (auto& e : mcf.adj[cur])
                {
                    if (e.to == snk && mcf.adj[snk][e.rev].cap > 0)
                    {
                        // Consume one unit of flow
                        mcf.adj[snk][e.rev].cap--;
                        int t_loc = cur - cell_base;
                        auto it = remaining_tasks.find(t_loc);
                        if (it != remaining_tasks.end() && !it->second.empty())
                        {
                            assigned = it->second.back();
                            it->second.pop_back();
                        }
                        break;
                    }
                }
                if (assigned != -1) break;

                // Follow positive flow on an environment graph edge
                bool advanced = false;
                for (auto& e : mcf.adj[cur])
                {
                    int nxt = e.to;
                    if (nxt == src || nxt == snk) continue;
                    // Reverse edge capacity > 0 means flow goes cur -> nxt
                    if (mcf.adj[nxt][e.rev].cap > 0)
                    {
                        mcf.adj[nxt][e.rev].cap--;
                        cur = nxt;
                        advanced = true;
                        break;
                    }
                }
                if (!advanced) break;
            }

            if (assigned != -1)
            {
                proposed_schedule[agent_id] = assigned;
                free_agents.erase(agent_id);
                free_tasks.erase(assigned);
            }
            else
            {
                proposed_schedule[agent_id] = -1;
                free_agents.erase(agent_id);
            }
        }
    }
}

} // anonymous namespace

namespace MyPlanner
{

static std::mt19937 mt;
static std::unordered_set<int> free_agents;
static std::unordered_set<int> free_tasks;

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    mt.seed(0);
    for (int i = 0; i < env->num_of_agents; i++)
        free_agents.insert(i);
}

void schedule_plan(int time_limit, std::vector<int>& proposed_schedule,
                   SharedEnvironment* env)
{
    TimePoint endtime = std::chrono::steady_clock::now()
        + std::chrono::milliseconds(time_limit);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // Remove stale tasks
    std::vector<int> to_remove;
    for (int t_id : free_tasks)
    {
        if (env->task_pool.count(t_id) == 0 ||
            env->task_pool[t_id].idx_next_loc != 0 ||
            env->task_pool[t_id].agent_assigned != -1)
            to_remove.push_back(t_id);
    }
    for (int t_id : to_remove) free_tasks.erase(t_id);

    // Build agent list
    std::vector<int> agent_list;
    std::vector<int> remove_agents;
    for (int a : free_agents)
    {
        if (env->curr_task_schedule[a] == -1)
            agent_list.push_back(a);
        else
            remove_agents.push_back(a);
    }
    for (int a : remove_agents) free_agents.erase(a);

    std::vector<int> task_list(free_tasks.begin(), free_tasks.end());
    int A = agent_list.size();
    int T = task_list.size();

    if (A == 0 || T == 0)
    {
        for (int a : agent_list) proposed_schedule[a] = -1;
        return;
    }

    int rows = env->rows;
    int cols = env->cols;
    int map_size = rows * cols;

#ifdef USE_LEMON

    // ---- Build and solve the environment-graph flow network ----
    // ---- LEMON NetworkSimplex (fast) ----
    using Graph = lemon::SmartDigraph;
    Graph g;
    Graph::Node g_src = g.addNode();
    Graph::Node g_snk = g.addNode();
    std::vector<Graph::Node> cell_node(map_size);
    for (int i = 0; i < map_size; i++) cell_node[i] = g.addNode();

    Graph::ArcMap<int> upper(g, 0), cost(g, 0);

    // Source -> agent locations
    for (int a : agent_list)
    {
        auto arc = g.addArc(g_src, cell_node[env->curr_states[a].location]);
        upper[arc] = 1; cost[arc] = 0;
    }

    // Task locations -> sink
    std::unordered_map<int, std::vector<int>> task_at_loc;
    for (int t_id : task_list)
    {
        int loc = env->task_pool[t_id].locations[0];
        task_at_loc[loc].push_back(t_id);
        auto arc = g.addArc(cell_node[loc], g_snk);
        upper[arc] = 1; cost[arc] = 0;
    }

    // Multi-errand tiebreaker: sort tasks at each location so that
    // back()/pop_back() assigns the task with shortest remaining errand chain first.
    // Strict weak ordering: use task ID if costs are equal.
    for (auto& [loc, tasks] : task_at_loc)
    {
        std::sort(tasks.begin(), tasks.end(), [&](int a, int b) {
            int da = 0, db = 0, prev = env->task_pool[a].locations[0];
            for (size_t e = 1; e < env->task_pool[a].locations.size(); e++)
                da += DefaultPlanner::get_h(env, prev, env->task_pool[a].locations[e]),
                prev = env->task_pool[a].locations[e];
            prev = env->task_pool[b].locations[0];
            for (size_t e = 1; e < env->task_pool[b].locations.size(); e++)
                db += DefaultPlanner::get_h(env, prev, env->task_pool[b].locations[e]),
                prev = env->task_pool[b].locations[e];
            if (da > db) return true;   // longer errand → earlier in list → popped last
            if (da < db) return false;
            return a > b;
        });
    }

    // Environment edges (FIXED: single addArc per direction)
    int edge_cap = std::max(A, T) + 1;
    for (int r = 0; r < rows && std::chrono::steady_clock::now() <= endtime; r++)
    {
        for (int c = 0; c < cols; c++)
        {
            int loc = r * cols + c;
            if (env->map[loc] == 1) continue;
            if (c + 1 < cols && env->map[loc + 1] == 0)
            {
                auto a1 = g.addArc(cell_node[loc], cell_node[loc + 1]);
                upper[a1] = edge_cap; cost[a1] = 1;
                auto a2 = g.addArc(cell_node[loc + 1], cell_node[loc]);
                upper[a2] = edge_cap; cost[a2] = 1;
            }
            if (r + 1 < rows && env->map[loc + cols] == 0)
            {
                auto a1 = g.addArc(cell_node[loc], cell_node[loc + cols]);
                upper[a1] = edge_cap; cost[a1] = 1;
                auto a2 = g.addArc(cell_node[loc + cols], cell_node[loc]);
                upper[a2] = edge_cap; cost[a2] = 1;
            }
        }
    }

    int supply = std::min(A, T);
    Graph::NodeMap<int> supply_map(g, 0);
    supply_map[g_src] = supply;
    supply_map[g_snk] = -supply;
    lemon::NetworkSimplex<Graph> ns(g);
    ns.costMap(cost).upperMap(upper).supplyMap(supply_map);
    auto status = ns.run();

    if (status == lemon::NetworkSimplex<Graph>::OPTIMAL)
    {
        std::unordered_map<int, int> node_to_loc;
        for (int i = 0; i < map_size; i++)
            node_to_loc[g.id(cell_node[i])] = i;

        auto remaining = task_at_loc;
        int snk_id = g.id(g_snk), src_id = g.id(g_src);

        for (int a : agent_list)
        {
            auto agent_node = cell_node[env->curr_states[a].location];
            int flow_to = 0;
            for (Graph::OutArcIt ar(g, g_src); ar != lemon::INVALID; ++ar)
                if (g.id(g.target(ar)) == g.id(agent_node))
                    { flow_to = (int)ns.flow(ar); break; }
            if (flow_to <= 0) { free_agents.erase(a); continue; }

            auto cur = agent_node;
            int assigned = -1;
            for (int step = 0; step < map_size * 3 && assigned == -1; step++)
            {
                // Check if cur has flow to sink
                for (Graph::OutArcIt ar(g, cur); ar != lemon::INVALID; ++ar)
                    if (g.id(g.target(ar)) == snk_id && ns.flow(ar) > 0)
                    {
                        int t_loc = node_to_loc[g.id(cur)];
                        auto it = remaining.find(t_loc);
                        if (it != remaining.end() && !it->second.empty())
                        { assigned = it->second.back(); it->second.pop_back(); }
                        break;
                    }
                if (assigned != -1) break;
                // Follow positive flow on environment edge
                for (Graph::OutArcIt ar(g, cur); ar != lemon::INVALID; ++ar)
                {
                    int nid = g.id(g.target(ar));
                    if (nid == src_id || nid == snk_id) continue;
                    if (ns.flow(ar) > 0) { cur = g.target(ar); break; }
                }
            }
            if (assigned != -1)
            { proposed_schedule[a] = assigned; free_agents.erase(a); free_tasks.erase(assigned); }
            else { free_agents.erase(a); }
        }
    }
#else
    // ---- Built-in SSP (always available) ----
    int cell_base = 2;
    int total_nodes = cell_base + map_size;
    int mcf_src = 0, mcf_snk = 1;
    MCF mcf(total_nodes);

    // Source -> agent locations: one edge per location with capacity = agent count
    std::unordered_map<int, int> agent_loc_count;
    for (int a : agent_list)
        agent_loc_count[env->curr_states[a].location]++;

    for (auto& [loc, cnt] : agent_loc_count)
        mcf.add_edge(mcf_src, cell_base + loc, cnt, 0);

    // Task locations -> sink: one edge per location with capacity = task count
    std::unordered_map<int, int> task_loc_count;
    for (int t_id : task_list)
        task_loc_count[env->task_pool[t_id].locations[0]]++;

    for (auto& [loc, cnt] : task_loc_count)
        mcf.add_edge(cell_base + loc, mcf_snk, cnt, 0);

    // Environment edges between adjacent free cells (guidance-aware costs)
    int edge_cap = std::max(A, T) + 1;
    int base_cost = 1;
    auto congestion = [&](int loc) -> int {
        return (loc >= 0 && loc < (int)guidance_edge_usage.size()) ?
               guidance_edge_usage[loc] : 0;
    };
    for (int r = 0; r < rows && std::chrono::steady_clock::now() <= endtime; r++)
    {
        for (int c = 0; c < cols; c++)
        {
            int loc = r * cols + c;
            if (env->map[loc] == 1) continue;
            if (c + 1 < cols && env->map[loc + 1] == 0)
            {
                mcf.add_edge(cell_base + loc, cell_base + loc + 1, edge_cap,
                    base_cost + congestion(loc + 1));
                mcf.add_edge(cell_base + loc + 1, cell_base + loc, edge_cap,
                    base_cost + congestion(loc));
            }
            if (r + 1 < rows && env->map[loc + cols] == 0)
            {
                mcf.add_edge(cell_base + loc, cell_base + loc + cols, edge_cap,
                    base_cost + congestion(loc + cols));
                mcf.add_edge(cell_base + loc + cols, cell_base + loc, edge_cap,
                    base_cost + congestion(loc));
            }
        }
    }

    if (std::chrono::steady_clock::now() > endtime)
    {
        for (int a : agent_list) proposed_schedule[a] = -1;
        return;
    }

    int max_flow = std::min(A, T);
    auto [flow_sent, total_cost] = mcf.min_cost_flow(mcf_src, mcf_snk, max_flow);

    if (flow_sent > 0)
        trace_flow(mcf, env, mcf_src, mcf_snk, cell_base, agent_list, task_list,
            proposed_schedule, free_agents, free_tasks);
#endif

    for (int a : agent_list)
        if (proposed_schedule[a] == -1) free_agents.erase(a);
}

}
