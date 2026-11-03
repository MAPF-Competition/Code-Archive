# Phase 6 Results

Status: complete.

## Final Matrix

Fresh `./compile.sh` succeeded and produced executable
`./build/lifelong`.

Primary matrix from frozen fourth-strategy candidate:

| Case | Phase 0 | Final | Delta | Schedule Errors | Planner Errors | Entry Timeouts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze_1000 | 95 | 101 | +6 | 0 | 0 | 0 |
| room_1000 | 185 | 182 | -3 | 0 | 0 | 0 |
| random_1000 | 732 | 723 | -9 | 0 | 0 | 0 |
| bos_1000 | 360 | 371 | +11 | 0 | 0 | 0 |
| fulfill_1000 | 505 | 603 | +98 | 0 | 0 | 0 |
| orz_1000 | 366 | 365 | -1 | 0 | 0 | 0 |
| iron_1000 | 321 | 331 | +10 | 0 | 0 | 0 |
| Primary total | 2564 | 2676 | +112 | 0 | 0 | 0 |

Communication guards:

| Case | Final | Schedule Errors | Planner Errors | Entry Timeouts |
| --- | ---: | ---: | ---: | ---: |
| maze_1000_t250 | 98 | 0 | 0 | 0 |
| iron_500_t250 | 94 | 0 | 0 | 0 |

## Submission Audit

| Requirement | Evidence | Status |
| --- | --- | --- |
| Build with `./compile.sh` | fresh build completed; `./build/lifelong` exists and is executable | pass |
| Evaluation binary path | `test -x ./build/lifelong` passed; file is Linux x86-64 executable | pass |
| Scheduling Track API unchanged | `inc/TaskScheduler.h` still declares `initialize(int)` and `plan(int, vector<int>&)`; implementation signatures match | pass |
| Planner/Executor/Entry APIs unchanged | `src/MAPFPlanner.cpp`, `src/Executor.cpp`, and `src/Entry.cpp` signatures remain default | pass |
| Scheduler output contract | source assigns only `proposed_schedule[agent] = task_id` or leaves `-1`; sanitizer remains active | pass |
| Implementation scope | code changes relative to second Phase 5 are limited to `src/TaskScheduler.cpp`; planner/executor/Entry sources unchanged | pass |
| Hard-fail fields | all final primary and communication guard runs have schedule/planner/entry timeout fields at zero | pass |
| Raw artifacts | final outputs and diagnostics are under ignored `outputs/` and `diagnostics/` directories | pass |

## Decision

Freeze current branch as Scheduling Track submission candidate.

Frozen source commit before Phase 6 docs:

```text
e19c0dd Record fourth strategy guard hardening
```

Phase 6 docs will be committed separately as the final validation record.
