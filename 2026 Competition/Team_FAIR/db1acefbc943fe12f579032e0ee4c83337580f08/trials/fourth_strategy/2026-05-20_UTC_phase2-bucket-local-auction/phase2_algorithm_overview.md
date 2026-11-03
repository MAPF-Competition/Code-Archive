# Phase 2: Bucket-Local Bounded Auction

Date: 2026-05-20
Branch: `fourth_strategy`
Base milestone: Phase 0 acceptance baseline commit `43b74c3`

## Reason

Second-strategy Phase 5 already gives the best robust global structure found so
far: preprocessing, region buckets, shadow traffic, delay/wait heat, and
large-profile runtime limits. Its weak point in the reproduced fourth baseline
is dense medium-large work, especially `fulfill_1000`.

Third-strategy Phase B showed that bounded auction can improve dense assignment
quality, but global auction and stabilization refactors were fragile. Phase 2
therefore tests only the narrow claim:

```text
Within an agent's current or adjacent region buckets, bounded edge sorting can
choose better pairings than agent-order greedy without changing global fallback.
```

## Scope

Allowed:

- edit `src/TaskScheduler.cpp`
- build candidate edges from current-region and adjacent-region task buckets
- score edges with route distance, existing shadow/heat penalties, and a weak
  task-age bonus
- keep all candidate generation bounded and deadline-aware

Not allowed:

- global auction over all tasks
- public map or input-name branches
- direct default scheduler fallback
- mutation of shared environment, task pool, planner, executor, robot state, or
  system state
- moving assignment commits outside the existing scheduler mutation point unless
  the code review explicitly justifies it

## Algorithm

For eligible middle-band instances:

- `time_limit >= 500`
- region buckets are available
- `500 <= teamSize < 5000`
- enough free agents and available tasks exist

For each free agent:

1. Inspect a bounded number of current-region candidate tasks.
2. Inspect a smaller bounded number of adjacent-region candidate tasks.
3. Build local `(agent, task, cost, distance)` edges.
4. Sort by cost, then distance, then agent id, then task id.
5. Pick the first non-reserved task as the agent's local/adjacent candidate.
6. If no auction candidate is usable, keep the existing greedy local/adjacent
   path and existing global fallback.

Initial budgets:

- current region: up to `8` candidate tasks per free agent
- adjacent regions: up to `4` total adjacent candidate tasks per free agent
- no auction inside global fallback

Cost:

```text
route_distance
  + existing shadow traffic penalty
  + existing delay/wait heat penalty
  - min(6, task_age / 200)
```

## Expected Outcome

Keep only if the same-protocol acceptance matrix improves over Phase 0 without
guard-map damage.

Minimum useful signal:

- primary total improves over Phase 0 acceptance `2564`
- `fulfill_1000` improves meaningfully over Phase 0 acceptance `505`
- `bos_1000 >= 350`
- `orz_1000 >= 360`
- `iron_1000 >= 300`
- hard-fail fields remain zero

Strong success target:

- `fulfill_1000 >= 600` with no primary or guard regression

## Known Risks

- Candidate sorting can consume scheduler budget and reduce throughput.
- `tasks_by_region` is a snapshot; every selected task must still be checked
  against `reserved_tasks` and task validity.
- Broad helper refactors hurt third-strategy B2, so Phase 2 should stay small.
- Trend-output runs can change throughput; acceptance must stay trend-free.

## Outcome

Rejected after acceptance validation.

The candidate stayed safety-clean but missed the core objective:

- primary total: `2564 -> 2475`
- `fulfill_1000`: `505 -> 412`

Do not use this implementation as a base. The result suggests that broad
all-agent region-local auction changes the pacing of dense workloads too much.
