# Changed Files

## `src/TaskScheduler.cpp`

Added Phase 4a delay-aware scarce-task deferral.

Key changes:

- counts non-delayed free agents after filtering valid free agents
- detects scarce-task situations with `available_tasks.size() < free_agents.size()`
- skips currently delayed free agents only when at least one non-delayed free agent exists
- leaves skipped delayed agents in the persistent scheduler free-agent set
- keeps the nearest-task greedy objective unchanged for assigned agents

No planner, executor, simulator, task manager, input/output, default planner, or shared environment files were modified.

## `trials/2026-05-14_125259_UTC_first-strategy-phase4a-delay-aware-deferral/phase_04a_algorithm_overview.md`

Documents the delay-aware deferral rule and anti-overfit constraints.

## `trials/2026-05-14_125259_UTC_first-strategy-phase4a-delay-aware-deferral/results.md`

Records build and benchmark results.

## `trials/2026-05-14_125259_UTC_first-strategy-phase4a-delay-aware-deferral/outputs/.gitignore`

Keeps raw benchmark outputs and logs out of git.
