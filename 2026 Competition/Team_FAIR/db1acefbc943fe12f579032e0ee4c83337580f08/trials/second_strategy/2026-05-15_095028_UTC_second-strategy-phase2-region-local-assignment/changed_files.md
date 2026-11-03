# Changed Files

## `src/TaskScheduler.cpp`

Connected Phase 1 region preprocessing to online assignment:

- bucketed available tasks by next-goal region
- scanned current-region tasks first
- scanned adjacent-region tasks second
- fell back to the full Phase 3e nearest-task scan when region-local candidates did not assign a task
- disabled region buckets under short scheduler budgets (`time_limit < 500ms`) and used the Phase 3e global path there

The existing Phase 3e sanitizer, safety filters, reservation tracking, and timeout-safe partial schedule behavior remain in place.

## `trials/second_strategy/README.md`

Recorded the Phase 2 trial directory under the existing Phase 2 section.

## `trials/second_strategy/2026-05-15_095028_UTC_second-strategy-phase2-region-local-assignment/`

Added Phase 2 documentation:

- `phase_02_region_local_assignment.md`
- `changed_files.md`
- `results.md`
- `outputs/.gitignore`
