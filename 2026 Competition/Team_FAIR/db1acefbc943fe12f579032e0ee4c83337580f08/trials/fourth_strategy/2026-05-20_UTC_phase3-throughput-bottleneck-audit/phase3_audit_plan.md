# Phase 3: Throughput Bottleneck Audit

Date: 2026-05-20
Branch: `fourth_strategy`
Base: Phase 0/second Phase 5 scheduler behavior, after rejected Phase 2 source
was reverted.

## Reason

Phase 2 showed that broad bucket-local auction is safety-clean but hurts the
dense target case:

- primary total: `2564 -> 2475`
- `fulfill_1000`: `505 -> 412`

This suggests the remaining question is not "which auction budget is best" but
"what bottleneck is second Phase 5 actually managing?" Phase 3 therefore adds
diagnostics only. It must not change normal-build scheduler behavior.

## Hypotheses

### Pacing

Second Phase 5 greedy order may act as a queue discipline. It can preserve a
rolling flow of assignments that broad auction disrupts.

Evidence to seek:

- many local bucket choices are available
- assignments remain high
- shadow auction would concentrate tasks in fewer target regions
- shadow auction differs from greedy even when distances are similar

### Planner Coupling

Distance-optimal scheduler choices may be poor planner choices when many agents
enter the same region or corridor.

Evidence to seek:

- high assignment counts but poor finish rate
- high target-region concentration
- heat/shadow traffic enabled often
- global fallback assignments have high average distance

### Wall-clock

The scheduler/planner loop may be sensitive to small overhead changes.

Evidence to seek:

- diagnostic elapsed time approaches scheduler budget
- normal acceptance remains fine but diagnostic output lowers `fulfill`
- many free agents remain unassigned when elapsed time is high

## Instrumentation

`src/TaskScheduler.cpp` adds diagnostics only under:

```text
FOURTH_STRATEGY_DIAGNOSTICS
```

CSV output is enabled only if:

```text
FOURTH_STRATEGY_DIAG_FILE=<path>
```

Normal builds must not emit diagnostics and must preserve Phase 0 scheduler
behavior.

Per scheduler call, record:

- `timestep`, `elapsed_ms`, `time_limit`
- `free_agents`, `available_tasks`, `assignments_made`
- `local_assignments`, `adjacent_assignments`
- `global_radius_assignments`, `global_relaxed_assignments`
- `unassigned_free_agents`
- `avg_assigned_distance`, `max_assigned_distance`
- `avg_local_bucket_size`, `max_local_bucket_size`
- `avg_adjacent_bucket_size`, `max_adjacent_bucket_size`
- `scan_profile_enabled`, `use_heat_penalty`, `shadow_traffic_enabled`
- shadow-auction counters from at most 64 sampled agents

Shadow-auction diagnostics are counterfactual only. They do not mutate
`proposed_schedule`, scheduler state, `env`, planner, executor, or task pool.

## Expected Decision

Phase 3 does not produce a submission candidate by itself.

Use the result to choose the next strategy:

- pacing confirmed: avoid auction and try only greedy-preserving scan/tie-break
  changes
- planner coupling confirmed: inspect throttling or heat-aware fallback
- wall-clock confirmed: reduce runtime checks before adding heuristics
- no clear signal: stop fourth-strategy code exploration and keep second Phase 5
  as the submission base

## Outcome

Phase 3 completed and supports the pacing / dispatch-coverage hypothesis.

The dense `fulfill` workload leaves many free agents unassigned in early calls,
while `random` and `room` clear free agents almost completely. This points away
from broad auction and toward a very narrow dense-start dispatch probe.
