# Changed Files

## `src/TaskScheduler.cpp`

Restored the scheduler to the Phase 1 guardrail-only candidate.

Removed:

- region cache helpers
- region load computation
- congestion penalty
- strict overload trigger
- congestion score adjustment

Kept:

- Phase 1 safety guardrails
- nearest-task greedy objective
- persistent free-agent/free-task sets
- timeout-safe partial schedule behavior

## `trials/2026-05-14_124436_UTC_first-strategy-phase3d-restore-guardrail-candidate/candidate_restore.md`

Explains why the current submission candidate is restored to the guardrail scheduler before testing delay-aware logic.

## `trials/2026-05-14_124436_UTC_first-strategy-phase3d-restore-guardrail-candidate/results.md`

Records build and benchmark results.

## `trials/2026-05-14_124436_UTC_first-strategy-phase3d-restore-guardrail-candidate/outputs/.gitignore`

Keeps raw benchmark outputs and logs out of git.
