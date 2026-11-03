# Phase 03e Algorithm Overview

## Purpose

Phase 3e is a safety hotfix on top of the Phase 3d nearest-task greedy scheduler.

The trigger was a hidden Maze-B style warning for invalid schedules. The Phase 3d assignment logic already filters newly assigned free agents and tasks, but it trusted the incoming `proposed_schedule` before building `reserved_tasks`. If that vector carried stale data from a task that finished, an open task owned by another agent, or a duplicate task id, the scheduler could return a vector that the simulator repaired while counting a schedule warning.

This phase does not add a scoring heuristic. It keeps the Phase 3d greedy objective and only normalizes the outgoing schedule before the existing reservation and free-agent/free-task filtering.

## Sanitization Rules

At the start of `TaskScheduler::plan()`, after the agent-count size check, Phase 3e validates every entry in `proposed_schedule` against the current environment snapshot.

Rules:

- If the schedule length does not match `env->num_of_agents`, reset the whole vector to `-1`.
- If an agent is already executing an open current task (`idx_next_loc > 0`), force that agent's schedule entry back to `env->curr_task_schedule[agent]`.
- If a proposed task is not in `env->task_pool`, clear it to `-1`.
- If a proposed task is finished, clear it to `-1`.
- If a task is open and `task.agent_assigned` is another agent, clear it to `-1`.
- If `task.agent_assigned != -1`, only that assigned agent may keep the task.
- If the same task id appears more than once after those checks, keep the first valid owner and clear later duplicates.

The sanitizer only edits the returned schedule vector. It does not mutate `env->task_pool`, `env->curr_task_schedule`, planner state, executor state, or system state.

## Difference From Phase 3d

Phase 3d built `reserved_tasks` directly from the incoming `proposed_schedule` plus `env->curr_task_schedule`. That protected new greedy assignments from obvious collisions, but stale entries already present in `proposed_schedule` could still reach the simulator.

Phase 3e adds one step before reservations:

1. Normalize `proposed_schedule`.
2. Build `reserved_tasks` from the normalized schedule and current assignments.
3. Run the same Phase 3d free-agent/free-task filtering.
4. Run the same nearest-task greedy assignment.
5. Preserve the same timeout-safe partial schedule behavior.

The expected effect is safety only: fewer invalid schedule warnings, with the same assignment heuristic for free agents and free tasks.
