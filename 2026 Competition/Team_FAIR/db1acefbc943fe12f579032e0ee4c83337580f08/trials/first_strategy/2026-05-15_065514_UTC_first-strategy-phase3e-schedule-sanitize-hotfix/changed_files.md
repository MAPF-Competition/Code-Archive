# Changed Files

## `src/TaskScheduler.cpp`

Added an early `proposed_schedule` sanitization pass in `TaskScheduler::plan()`.

The pass removes stale or invalid entries before `reserved_tasks` is built:

- missing or finished task ids
- tasks opened by another agent
- tasks already assigned to a different agent
- duplicate task ids after the first valid owner

It also preserves an agent's currently open task from `env->curr_task_schedule`, matching the simulator validator's requirement that an agent already executing an open task must stay on that task.

The existing Phase 3d free-agent/free-task filtering, nearest-task greedy distance objective, and timeout-safe partial schedule behavior are unchanged.

## `trials/first_strategy/README.md`

Recorded Phase 3e as the current first-strategy safety hotfix and kept Phase 3d as the recorded scoring baseline.

## `trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/`

Added trial notes for the Phase 3e hotfix:

- `phase_03e_algorithm_overview.md`
- `changed_files.md`
- `results.md`

## `trials/first_strategy/2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix/outputs/.gitignore`

Keeps raw benchmark JSON and log artifacts out of git while preserving the local validation outputs.
