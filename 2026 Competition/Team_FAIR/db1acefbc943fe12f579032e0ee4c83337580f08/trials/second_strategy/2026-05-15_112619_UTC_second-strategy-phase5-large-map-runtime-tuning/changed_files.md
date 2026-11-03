# Changed Files

## `src/TaskScheduler.cpp`

Added Phase 5 runtime scan limiting:

- `RuntimeScanProfile` for large-map and large-team profiles
- per-agent exact distance check limits
- local, adjacent, and global candidate scan budgets
- radius-limited global fallback for large profiles
- relaxed bounded global fallback when the radius pass finds no task

Preserved:

- Phase 3e schedule sanitization
- Phase 2 local, adjacent, global assignment order
- Phase 3 shadow traffic scoring
- Phase 4 delay/wait heat scoring
- short-budget fallback for `time_limit < 500ms`

## `trials/second_strategy/README.md`

Records the Phase 5 trial directory and decision.

## `trials/second_strategy/2026-05-15_112619_UTC_second-strategy-phase5-large-map-runtime-tuning/`

Adds Phase 5 documentation:

- `phase_05_large_map_runtime_tuning.md`
- `changed_files.md`
- `results.md`
- `outputs/.gitignore`
