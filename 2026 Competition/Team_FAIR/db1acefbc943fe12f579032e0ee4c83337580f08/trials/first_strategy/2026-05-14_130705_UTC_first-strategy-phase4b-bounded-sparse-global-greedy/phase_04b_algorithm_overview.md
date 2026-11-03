# Phase 4b Algorithm Overview: Bounded Sparse Global Greedy

## Baseline

The comparison baseline is Phase 3d, the guardrail-only nearest-task scheduler. It keeps the start-kit nearest-task greedy objective, but filters invalid free agents and unavailable tasks before assigning.

## Hypothesis

Phase 4b tested whether a bounded global assignment pass can reduce agent-order sensitivity in large, high-contention cases. The design intentionally avoids map names, domain names, and public-example-specific thresholds.

## Algorithm Difference

Phase 4b keeps every Phase 3d guardrail and only changes the assignment phase when all of these runtime conditions hold:

| Condition | Value |
| --- | ---: |
| Total agents | `>= 300` |
| Currently free agents | `>= 32` |
| Currently available tasks | `>= 64` |

When active, each free agent contributes up to `K=4` nearest task candidates. The scheduler sorts all candidates by `(distance, agent_id, task_id)`, assigns each agent/task at most once, then runs the Phase 3d local greedy cleanup for agents that were not assigned during the global pass.

When inactive, Phase 4b falls back to the Phase 3d local greedy behavior.

## Expected Benefit

The expected benefit was better large-instance assignment quality by letting very cheap agent-task pairs claim tasks before the current unordered free-agent iteration order consumes them.

## Main Risk

The top-K global pass can be too myopic. A task that is locally cheap for one agent may be strategically important for another agent that has fewer good alternatives. The cleanup pass reduces starvation risk, but it does not undo earlier globally sorted assignments.

## Decision

The experiment is not a submission candidate. It is safe, but it underperforms Phase 3d on the benchmark set used for smoke/regression checks, especially on the city/bos case. The branch should be restored to the Phase 3d scheduler after recording this trial.
