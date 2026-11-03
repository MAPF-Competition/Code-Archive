# Executor Override v4 — Design Sketch

Date: 2026-04-18. Status: draft. Not implemented.

## Context

- v1 (chain-follow): caused 17-54% regression on all maps except Paris. Anti-pattern.
- v2 (safety_scorer drift-override): 72-86% throughput drop; false drift + over-STOP.
- v3 (delay-driven STOP on bottleneck + delayed neighbor): mixed. Server gains on warehouse/open maps (fulfill-C +0.438, orz +0.059). Losses on small narrow maps (room-B -0.201). Patched via per-map `override_threshold` gating (commit bcb87cd).

## Problem

Server exec track gap vs top:
- Fulfill-A -0.146, maze-A -0.109, maze-B -0.093, room-A -0.133, room-B -0.201, iron -0.045.
- On these maps my override doesn't fire (pDelay below threshold) → exec ≈ default. Top teams have active improvements over default.

v3 only does REACTIVE STOP on confirmed delay. Need PROACTIVE technique that improves baseline without chain-follow regression.

## Hypothesis

Default MCP uses TPG (temporal priority graph) + front-of-queue rule to resolve GO/STOP. Vulnerable to:
1. **Chain-stall**: agent A waiting for B (front of queue), B waiting for C, C waiting for A. No live-agent is moving. Default takes many ticks to unwind.
2. **Bottleneck starvation**: at doorways, one agent holds the cell while queue builds behind. Throughput capped by 1/cycle_time.
3. **Delay propagation**: agent X delays → downstream agents wait. Default doesn't re-route.

## v4 Core idea — Lookahead staged-action conflict scan + single-step swap

At each `next_command` tick:
1. After default MCP fills `agent_command`, compute predicted next-cells for all GO agents (using staged_actions[0]).
2. Detect a conflict class: agents i,j both GO and their targets swap (i→cell of j AND j→cell of i → head-to-head swap that framework will convert to 2× Wait).
3. For each swap pair, pick one agent based on:
   - priority (e.g., closer to task goal, or lower agent_id)
   - STOP the lower-priority one
4. This gives the higher-priority agent a free GO, unblocking forward progress on narrow corridor.

This is a LOCAL fix, no global chain propagation → no chain-follow risk.

## v4 Additional — Priority propagation (one hop only)

If agent i is STOPped by default MCP because tpg[next_cell].front() == j, and j is in a delay window (framework State.delay.inDelay), then:
- Check j's staged_actions[0]. If j's next is FW into cell k where tpg[k].front() == i, then we have a circular wait.
- STOP both for 1 tick, let framework re-plan next cycle.

Limit: ONLY 1-hop propagation. Never follow beyond direct blocker. Prevents recursive chain-follow.

## v4 Gating

Same per-map `override_threshold` mechanism:
- Applies only when observed pDelay exceeds threshold OR when 10%+ of agents are in STOP state (stall indicator).
- Maps: enable on maze/room/fulfill/orz. Disable on random/iron (open or too large for overhead).

## Expected gain

- Head-to-head swap resolution: 1-2 tasks/cycle on narrow maps (maze/room: doorways seeing opposing agents)
- Server estimate: +0.05 to +0.15 on small maps (maze-B, room-A/B).
- Low risk of regression because we only STOP extra; default still fires.

## Open questions

1. How to prioritize in swap case? (Closer-to-goal needs h_table distance. Available via preprocess pd_.h_table.)
2. Overhead per tick? (n_agents scan of staged_actions[0] — O(n). Fits in tick budget.)
3. Interaction with v3's delay-driven STOP? (Sequential: v3 runs after v4. If v4 STOPs agent already STOP from default, v3 no-op.)

## Implementation sketch (future session)

Location: `src/Executor.cpp::next_command` right after `DefaultPlanner::execute_next_command`.

Pseudocode:
```cpp
// After default MCP, before v3 override
if (override_enabled) {
    // Build target_cell map for GO agents
    std::vector<int> target_cell(n, -1);
    for (int i = 0; i < n; ++i) {
        if (agent_command[i] != GO) continue;
        target_cell[i] = predicted_target(i);  // current + direction if FW
    }
    std::unordered_map<int, int> cell_to_agent;  // claimed targets
    for (int i = 0; i < n; ++i) {
        if (target_cell[i] < 0) continue;
        auto it = cell_to_agent.find(target_cell[i]);
        if (it != cell_to_agent.end()) {
            // Conflict: 2 agents want same cell. Current loc vs this?
            int j = it->second;
            // Prefer agent with lower distance-to-goal
            if (dist_to_goal(i) < dist_to_goal(j)) {
                agent_command[j] = STOP;
                cell_to_agent[target_cell[i]] = i;
            } else {
                agent_command[i] = STOP;
            }
        } else {
            cell_to_agent[target_cell[i]] = i;
        }
        // Head-to-head swap
        int my_curr = env->curr_states[i].location;
        for (int j = i+1; j < n; ++j) {
            if (target_cell[j] == my_curr && target_cell[i] == env->curr_states[j].location) {
                // swap — STOP the one further from goal
                if (dist_to_goal(i) >= dist_to_goal(j)) agent_command[i] = STOP;
                else agent_command[j] = STOP;
            }
        }
    }
}
```

Complexity: O(n²) swap scan — too slow for iron (10k agents). Optimize:
- Build reverse map `curr_cell → agent_id` first (O(n))
- For each GO agent with target T, check if agent at cell T has target = my current → swap
- O(n) total

## Do NOT

- Recurse beyond 1 hop (chain-follow anti-pattern)
- Override `staged_actions` or `predicted_states` (only agent_command)
- GO when default says STOP (v4 can only STOP additionally, not enable GO)
- Use v4 on random/iron where bottleneck density is near zero
