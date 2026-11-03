# Changed Files

## `src/TaskScheduler.cpp`

Added Phase 3 shadow traffic scoring on top of the Phase 2 region-local assignment path:

- temporary per-call target-region load
- temporary per-call directed region flow counts
- capped traffic penalty inside candidate scoring
- conservative gating for small maps, small task sets, and short communication budgets

Preserved existing safety behavior:

- Phase 3e proposed schedule sanitization
- Phase 2 local, adjacent, then global candidate scan order
- short communication fallback when `time_limit < 500ms`
- direct assignment updates without staged finalization

## `trials/second_strategy/README.md`

Recorded the Phase 3 trial directory and decision.

## `trials/second_strategy/2026-05-15_103401_UTC_second-strategy-phase3-shadow-traffic/`

Added Phase 3 documentation:

- `phase_03_shadow_traffic.md`
- `changed_files.md`
- `results.md`
- `outputs/.gitignore`
