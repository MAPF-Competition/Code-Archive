# Phase 03d: Restore Guardrail Scheduler Candidate

## Purpose

Phase 3d restores the submission candidate to the Phase 1 guardrail-only scheduler. The congestion experiments in Phase 3, Phase 3b, and Phase 3c were rule-safe, but none met the `keep` criterion against Phase 1.

This phase does not reject the congestion idea entirely. It moves congestion out of the current mainline candidate because the public smoke/regression results were not consistently better than the simpler guardrail scheduler.

## Restored Candidate

The restored scheduler keeps:

- persistent scheduler-owned `free_agents` and `free_tasks`
- incoming `proposed_schedule` preservation
- current/proposed task reservations
- stale free-agent filtering
- missing, finished, opened, assigned, or reserved task filtering
- nearest-task distance greedy assignment
- valid partial schedule on timeout

The restored scheduler removes:

- region cache
- region occupancy and obstacle statistics
- delayed-region counts
- congestion penalty
- strict overload gate

## Why Restore Before Phase 4a

Phase 4a should test delay-aware scheduling on a clean, known-safe base. If delay-aware logic were added on top of the congestion code, it would be harder to separate the effect of delay handling from the already mixed congestion signal.

Phase 3d makes the submission candidate explicit again before adding the next structural idea.

## Decision Criteria

The restored candidate should be considered valid if:

- build succeeds
- all smoke/regression benchmarks complete
- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

Throughput is compared against recorded Phase 1 and Phase 3c, but public benchmark totals are still treated as smoke/regression signals rather than hidden-performance guarantees.
