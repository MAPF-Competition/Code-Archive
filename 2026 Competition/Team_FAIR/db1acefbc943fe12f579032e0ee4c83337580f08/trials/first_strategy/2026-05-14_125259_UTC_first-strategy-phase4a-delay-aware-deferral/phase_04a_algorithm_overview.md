# Phase 04a: Delay-Aware Scarce-Task Deferral

## Purpose

Phase 4a tests a conservative delay-aware scheduler on top of the Phase 3d guardrail candidate. It avoids congestion features and uses only the runtime delay state exposed through `State.delay.inDelay`.

The goal is to avoid giving scarce newly available tasks to agents that are currently delayed when non-delayed free agents can use those tasks immediately.

## Baseline Preserved

Phase 4a keeps the Phase 3d guardrail scheduler:

- persistent scheduler-owned free agent and free task sets
- preserved incoming `proposed_schedule`
- current/proposed assignments treated as reserved
- stale agents and invalid tasks filtered before assignment
- unopened tasks only
- nearest-task greedy score
- valid partial schedule on timeout

## Delay Deferral Rule

After valid free agents and available tasks are filtered, the scheduler counts non-delayed free agents.

Delayed free agents are skipped for the current planning call only when all conditions hold:

```text
agent.delay.inDelay == true
and available_tasks.size() < free_agents.size()
and non_delayed_free_agents > 0
```

Skipped delayed agents remain in the scheduler-owned `free_agents` set and can be considered again in later planning calls.

## Anti-Overfit Constraints

This phase does not use:

- map or domain names
- public benchmark score tuning
- congestion or region features
- planner/executor/task-manager state mutation

It uses only current agent delay state and task scarcity observed at runtime.

## Expected Effect

Expected behavior:

- preserve Phase 3d safety
- avoid assigning scarce tasks to currently delayed free agents
- reduce risk from stochastic execution delays without changing path planning or execution policy
