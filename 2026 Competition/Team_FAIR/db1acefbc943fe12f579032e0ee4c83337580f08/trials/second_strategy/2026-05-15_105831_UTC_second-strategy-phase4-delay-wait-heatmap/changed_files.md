# Changed Files

## `src/TaskScheduler.cpp`

Added Phase 4 delay/wait heat scoring:

- persistent scheduler-local region heat state
- decay and cap for delay/wait heat by region
- actual delay observation from `env->system_states` with `env->curr_states` fallback
- wait heat from assigned agents that stay at the same actual pose while staged actions remain
- capped heat penalty in candidate scoring
- conservative heat scoring gate

Preserved:

- Phase 3e schedule sanitization
- Phase 2 region-local assignment and short-budget fallback
- Phase 3 shadow traffic scoring
- direct assignment updates without staged finalization

## `trials/second_strategy/README.md`

Records the Phase 4 trial directory and decision.

## `trials/second_strategy/2026-05-15_105831_UTC_second-strategy-phase4-delay-wait-heatmap/`

Adds Phase 4 documentation:

- `phase_04_delay_wait_heatmap.md`
- `changed_files.md`
- `results.md`
- `outputs/.gitignore`
