#include "HighwayFlow.h"

#include "heap.h"
#include "heuristics.h"
#include "utils.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdlib>
#include <iostream>

namespace HighwayPlanner
{

using namespace DefaultPlanner;

s_node astar(SharedEnvironment* env,
             std::vector<Int4>& flow,
             HeuristicTable& ht,
             Traj& traj,
             const std::vector<std::vector<int>>& extra_weights,
             MemoryPool& mem,
             int start,
             int goal,
             Neighbors* ns,
             const TimePoint* deadline)
{
    mem.reset();

    int h;
    if (is_large_map(env))
    {
        h = manhattanDistance(start, goal, env);
    }
    else
    {
        h = ht.empty() ? manhattanDistance(start, goal, env) : get_heuristic(ht, env, start, ns);
    }

    s_node* root = mem.generate_node(start, 0, h, 0, 0, 0);

    if (start == goal)
    {
        traj.clear();
        traj.push_back(start);
        return *root;
    }

    pqueue_min_of open;
    re_of re;
    open.push(root);

    int diff, d, cost, op_flow, all_vertex_flow, depth, p_diff, p_d;
    int temp_op, temp_vertex;
    double tie_breaker = 0;

    s_node* goal_node = nullptr;
    int neighbors[4];

    while (open.size() > 0)
    {
        if (deadline != nullptr && std::chrono::steady_clock::now() >= *deadline)
        {
            return s_node();
        }

        s_node* curr = open.pop();
        curr->close();

        if (curr->id == goal)
        {
            goal_node = curr;
            break;
        }

        getNeighborLocs(ns, neighbors, curr->id);

        for (int i = 0; i < 4; i++)
        {
            int next = neighbors[i];
            if (next == -1)
            {
                continue;
            }

            cost = curr->g + 1;
            assert(next >= 0 && next < env->map.size());
            depth = curr->depth + 1;
            op_flow = 0;
            all_vertex_flow = 0;

            if (is_large_map(env))
            {
                h = manhattanDistance(next, goal, env);
            }
            else
            {
                h = ht.empty() ? manhattanDistance(next, goal, env) : get_heuristic(ht, env, next, ns);
            }

            diff = next - curr->id;
            d = get_d(diff, env);
            if (curr->id >= 0 && curr->id < static_cast<int>(extra_weights.size()) &&
                d >= 0 && d < static_cast<int>(extra_weights[curr->id].size()))
            {
                cost += extra_weights[curr->id][d];
            }

            if (curr->parent != nullptr)
            {
                p_diff = curr->id - curr->parent->id;
                p_d = get_d(p_diff, env);
                tie_breaker = p_d != d ? 0.1 : 0;
            }

            temp_op = ((flow[curr->id].d[d] + 1) * flow[next].d[(d + 2) % 4]);

            temp_vertex = 1;
            for (int j = 0; j < 4; j++)
            {
                temp_vertex += flow[next].d[j];
            }

            op_flow += temp_op;
            all_vertex_flow += (temp_vertex - 1) / 2;

            op_flow += curr->op_flow;
            all_vertex_flow += curr->all_vertex_flow;

            s_node temp_node(next, cost, h, op_flow, depth);
            temp_node.tie_breaker = tie_breaker;
            temp_node.set_all_flow(op_flow, all_vertex_flow);

            if (!mem.has_node(next))
            {
                s_node* next_node = mem.generate_node(next, cost, h, op_flow, depth, all_vertex_flow);
                next_node->parent = curr;
                next_node->tie_breaker = tie_breaker;
                open.push(next_node);
            }
            else
            {
                s_node* existing = mem.get_node(next);

                if (!existing->is_closed())
                {
                    if (re(temp_node, *existing))
                    {
                        existing->g = cost;
                        existing->parent = curr;
                        existing->depth = depth;
                        existing->tie_breaker = tie_breaker;
                        existing->set_all_flow(op_flow, all_vertex_flow);
                        open.decrease_key(existing);
                    }
                }
                else if (re(temp_node, *existing))
                {
                    std::cout << "error in astar: re-expansion" << std::endl;
                    assert(false);
                    exit(1);
                }
            }
        }
    }

    if (goal_node == nullptr)
    {
        std::cout << "error in highway astar: no path found " << start << "," << goal << std::endl;
        assert(false);
        exit(1);
    }

    traj.resize(goal_node->depth + 1);
    s_node* curr = goal_node;
    for (int i = goal_node->depth; i >= 0; i--)
    {
        traj[i] = curr->id;
        curr = curr->parent;
    }

    return *goal_node;
}

bool update_traj(TrajLNS& lns,
                 const std::vector<std::vector<int>>& extra_weights,
                 int i,
                 const TimePoint* deadline)
{
    int start = lns.env->curr_states[i].location;
    int goal = lns.tasks[i];
    s_node goal_node = astar(lns.env, lns.flow, lns.heuristics[goal], lns.trajs[i],
        extra_weights, lns.mem, start, goal, &(lns.neighbors), deadline);
    if (goal_node.id == -1)
    {
        return false;
    }
    lns.goal_nodes[i] = goal_node;
    DefaultPlanner::add_traj(lns, i);
    DefaultPlanner::update_dist_2_path(lns, i);
    return true;
}

void frank_wolfe(TrajLNS& lns,
                 const std::vector<std::vector<int>>& extra_weights,
                 std::unordered_set<int>& updated,
                 TimePoint timelimit)
{
    (void)updated;
    DefaultPlanner::update_fw_metrics(lns);
    std::vector<FW_Metric> replan_order = lns.fw_metrics;
    assert(replan_order.size() == lns.env->num_of_agents);

    std::sort(replan_order.begin(), replan_order.end(),
        [](FW_Metric& a, FW_Metric& b)
        {
            if (a.deviation > b.deviation)
                return true;
            if (a.deviation < b.deviation)
                return false;
            if (a.last_replan_t < b.last_replan_t)
                return true;
            if (a.last_replan_t > b.last_replan_t)
                return false;
            return a.rand > b.rand;
        });

    int count = 0;
    while (std::chrono::steady_clock::now() < timelimit)
    {
        int index = count % lns.env->num_of_agents;
        int agent = replan_order[index].id;
        count++;
        if (lns.traj_dists[agent].empty() || lns.trajs[agent].empty())
        {
            continue;
        }
        std::vector<int> old_traj = lns.trajs[agent];
        DefaultPlanner::remove_traj(lns, agent);
        if (!update_traj(lns, extra_weights, agent, &timelimit))
        {
            lns.trajs[agent] = old_traj;
            DefaultPlanner::add_traj(lns, agent);
            break;
        }
    }
}

}
