#include "learnable_pibt.h"

#include <algorithm>
#include <numeric>
#include <unordered_map>

namespace sillm {

LearnablePIBT::LearnablePIBT(LearnablePIBTOptions options): options_(options)
{
    if (options_.max_recursion_depth < 0) options_.max_recursion_depth = 0;
}

LearnablePIBTResult LearnablePIBT::plan(const MapAdapter& map,
                                        const std::vector<AgentLocalState>& agents,
                                        const PolicyOutput& policy,
                                        const std::vector<GuidanceField>& guidance_fields,
                                        const std::vector<double>& priorities) const
{
    LearnablePIBTResult result;
    const int n = static_cast<int>(agents.size());
    result.actions.assign(n, CardinalAction::Wait);
    result.next_locations.resize(n);
    for (int i = 0; i < n; ++i) result.next_locations[i] = agents[i].location;
    if (!policy.available || static_cast<int>(policy.logits.size()) != n)
    {
        result.used_wait_fallback = true;
        return result;
    }

    std::vector<std::vector<CardinalAction>> rankings(n);
    for (int i = 0; i < n; ++i)
    {
        const GuidanceField* g = i < static_cast<int>(guidance_fields.size()) ? &guidance_fields[i] : nullptr;
        rankings[i] = rankedActionsForAgent(map, agents[i], policy.logits[i], g);
    }

    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        const double pa = a < static_cast<int>(priorities.size()) ? priorities[a] : 0.0;
        const double pb = b < static_cast<int>(priorities.size()) ? priorities[b] : 0.0;
        if (pa != pb) return pa > pb;
        return a < b;
    });
    std::vector<int> order_rank(n, 0);
    for (int i = 0; i < n; ++i) order_rank[order[i]] = i;

    std::vector<int> owner_of_next(map.size(), -1);
    std::vector<char> assigned(n, 0);
    std::vector<char> visiting(n, 0);

    for (int agent : order)
    {
        if (assigned[agent]) continue;
        const bool ok = assignAgent(agent, 0, map, agents, rankings, result.actions, result.next_locations,
                                    owner_of_next, assigned, visiting, result.bounded_recursion_triggered);
        if (!ok) result.used_wait_fallback = true;
    }

    if (options_.sanitize_conflicts)
        sanitize(agents, order_rank, result.actions, result.next_locations, result.used_wait_fallback);

    return result;
}

int LearnablePIBT::nextLocationFor(const MapAdapter& map, const AgentLocalState& agent, CardinalAction action) const
{
    if (action == CardinalAction::Wait) return agent.location;
    return map.neighbor(agent.location, action);
}

bool LearnablePIBT::hasEdgeSwap(int agent,
                                int candidate_loc,
                                const std::vector<AgentLocalState>& agents,
                                const std::vector<int>& next_locations) const
{
    for (int other = 0; other < static_cast<int>(agents.size()); ++other)
    {
        if (other == agent) continue;
        if (agents[other].location == candidate_loc &&
            next_locations[other] == agents[agent].location)
            return true;
    }
    return false;
}

bool LearnablePIBT::assignAgent(int agent,
                                int depth,
                                const MapAdapter& map,
                                const std::vector<AgentLocalState>& agents,
                                const std::vector<std::vector<CardinalAction>>& rankings,
                                std::vector<CardinalAction>& actions,
                                std::vector<int>& next_locations,
                                std::vector<int>& owner_of_next,
                                std::vector<char>& assigned,
                                std::vector<char>& visiting,
                                bool& bounded_recursion_triggered) const
{
    if (assigned[agent]) return true;
    if (depth > options_.max_recursion_depth || visiting[agent])
    {
        bounded_recursion_triggered = true;
        return false;
    }
    visiting[agent] = 1;

    std::unordered_map<int, int> occupant;
    for (int i = 0; i < static_cast<int>(agents.size()); ++i)
        occupant[agents[i].location] = i;

    for (CardinalAction action : rankings[agent])
    {
        const int candidate = nextLocationFor(map, agents[agent], action);
        if (candidate < 0) continue;
        const int current_owner = owner_of_next[candidate];
        if (current_owner != -1 && current_owner != agent) continue; // vertex conflict.
        if (hasEdgeSwap(agent, candidate, agents, next_locations)) continue;

        auto occ_it = occupant.find(candidate);
        if (occ_it != occupant.end())
        {
            const int blocking_agent = occ_it->second;
            if (blocking_agent != agent && !assigned[blocking_agent])
            {
                if (!assignAgent(blocking_agent, depth + 1, map, agents, rankings, actions, next_locations,
                                 owner_of_next, assigned, visiting, bounded_recursion_triggered))
                    continue;
            }
            if (blocking_agent != agent && next_locations[blocking_agent] == candidate)
                continue; // stationary occupancy remains.
            if (blocking_agent != agent && next_locations[blocking_agent] == agents[agent].location)
                continue; // edge swap after inherited move.
        }

        actions[agent] = action;
        next_locations[agent] = candidate;
        owner_of_next[candidate] = agent;
        assigned[agent] = 1;
        visiting[agent] = 0;
        return true;
    }

    const int wait_loc = agents[agent].location;
    if (map.passable(wait_loc) && (owner_of_next[wait_loc] == -1 || owner_of_next[wait_loc] == agent))
    {
        actions[agent] = CardinalAction::Wait;
        next_locations[agent] = wait_loc;
        owner_of_next[wait_loc] = agent;
    }
    assigned[agent] = 1;
    visiting[agent] = 0;
    return false;
}

void LearnablePIBT::sanitize(const std::vector<AgentLocalState>& agents,
                             const std::vector<int>& order_rank,
                             std::vector<CardinalAction>& actions,
                             std::vector<int>& next_locations,
                             bool& used_wait_fallback) const
{
    const int n = static_cast<int>(agents.size());
    bool changed = true;
    int guard = 0;
    while (changed && guard++ < n + 1)
    {
        changed = false;
        for (int i = 0; i < n; ++i)
        {
            for (int j = i + 1; j < n; ++j)
            {
                const bool vertex = next_locations[i] == next_locations[j];
                const bool swap = next_locations[i] == agents[j].location && next_locations[j] == agents[i].location;
                if (!vertex && !swap) continue;
                const int loser = order_rank[i] <= order_rank[j] ? j : i;
                if (actions[loser] != CardinalAction::Wait || next_locations[loser] != agents[loser].location)
                {
                    actions[loser] = CardinalAction::Wait;
                    next_locations[loser] = agents[loser].location;
                    used_wait_fallback = true;
                    changed = true;
                }
            }
        }
    }
}

} // namespace sillm
