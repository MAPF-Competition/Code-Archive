# Phase 01: Safe Scheduler Guardrails

## Hypothesis

Phase 1 should establish a rule-safe scheduler base before adding global assignment or congestion costs. The initial plan also tried deterministic ordering, but benchmark results showed that changing assignment order is itself a performance-sensitive algorithmic change.

## Implementation

Changed `src/TaskScheduler.cpp` only.

Final implementation:

- Keeps scheduler-owned persistent `free_agents` and `free_tasks`, matching the default scheduler's incremental model.
- Preserves the incoming `proposed_schedule` instead of overwriting it from `env->curr_task_schedule`; this avoids reviving stale assignments while the simulator continues during planning.
- Filters invalid stale candidates:
  - missing or finished tasks
  - already opened tasks (`idx_next_loc > 0`)
  - tasks already assigned or reserved in the current/proposed schedule
  - agents that are no longer free
- Uses the same distance objective as the default scheduler.
- Keeps default set iteration order in the final version. Ascending and fixed-hash deterministic order variants were tested but caused material domain regressions.

## Rule Safety

- Modified scheduler-track file only: `src/TaskScheduler.cpp`.
- Did not modify planner, executor, simulator, evaluation, task manager, input/output, or default planner files.
- Did not mutate `SharedEnvironment` or task/state data to steer default components.
- Scheduler only returns `proposed_schedule`.
- Final benchmark has `numScheduleErrors == 0` on all smoke and medium cases.

## Commands

```bash
./compile.sh
./build/lifelong -i example_problems/maze.domain/maze-example_40.json -o trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/phase1_maze.json -s 1000 --outputScreen 3 -l trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/phase1_maze.log -d 3
./build/lifelong -i example_problems/room.domain/room-example_150.json -o trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/phase1_room.json -s 1000 --outputScreen 3 -l trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/phase1_room.log -d 3
./build/lifelong -i example_problems/random.domain/random-example_400.json -o trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/phase1_random.json -s 1000 --outputScreen 3 -l trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/phase1_random.log -d 3
./build/lifelong -i example_problems/city.domain/bos-example_600.json -o trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/phase1_city.json -s 1000 --outputScreen 3 -l trials/2026-05-14_055931_UTC_first-strategy-phase1/outputs/phase1_city.log -d 3
```

## Metrics

| problem | baseline finished | phase finished | delta | schedule errors | planner errors | entry timeouts |
|---|---:|---:|---:|---:|---:|---:|
| maze-example_40 | 98 | 93 | -5 | 0 | 0 | 0 |
| room-example_150 | 162 | 152 | -10 | 0 | 0 | 0 |
| random-example_400 | 657 | 689 | +32 | 0 | 0 | 0 |
| bos-example_600 | 308 | 312 | +4 | 0 | 0 | 0 |
| total | 1225 | 1246 | +21 | 0 | 0 | 0 |

## Analysis

Safety improved: all final runs completed with zero schedule errors, planner errors, and entry timeouts.

Throughput is mixed. The final guardrail version improves `random` and `city`, but regresses `maze` and `room`. Total finished tasks across the four selected cases improved by 21, but the small-domain regressions mean this phase should not be considered a final submission strategy by itself.

Important implementation finding: resetting `proposed_schedule` from `env->curr_task_schedule` caused intermittent schedule errors. The system mutates `proposed_schedule` as tasks finish while planning can still be running, so preserving the incoming vector is safer than rebuilding it from the planning snapshot.

Ordering experiments:

- Ascending deterministic order caused a severe `city` regression.
- Fixed-hash deterministic order recovered `city` but caused a severe `room` regression.
- Final code keeps default set iteration order and only adds safety guards.

## Decision

`modify`.

Keep the trial branch as a safety/measurement base, but do not treat Phase 1 as a standalone scoring improvement. The result is good enough to proceed to Phase 2 experimentation because all error counters are clean and the total score improved, but the next phase must explicitly address small-domain regressions.

## Next Phase

Phase 2 should implement heap-based sparse global greedy as a separate commit and compare:

- final Phase 1 guardrails
- default baseline
- Phase 2 top-K heap assignment

Phase 2 should also include per-domain fallback logic if small maps continue to regress.

