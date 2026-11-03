# Phase 4b Results

## Setup

All runs used `./build/lifelong`, `-s 1000`, `--outputScreen 3`, and `-d 3`.

The first run was executed in parallel and is excluded from the decision because the scheduler uses wall-clock limits and parallel runs can introduce CPU contention. The decision below uses the sequential rerun.

## Sequential Result

| Case | Phase 3d | Phase 4b | Delta | Schedule errors | Planner errors | Entry timeouts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze | 98 | 92 | -6 | 0 | 0 | 0 |
| room | 155 | 163 | +8 | 0 | 0 | 0 |
| random | 687 | 685 | -2 | 0 | 0 | 0 |
| city/bos | 315 | 301 | -14 | 0 | 0 | 0 |
| total | 1255 | 1241 | -14 | 0 | 0 | 0 |

## Interpretation

Phase 4b is safe but fails the keep criteria. The total score regresses by 14 tasks, and city/bos regresses by 14 tasks on its own. The room gain does not compensate for the broad risk profile.

The result suggests that bounded global top-K assignment is not a reliable next layer on top of Phase 3d in this form. It can improve one medium case while disrupting large-map assignment quality.

## Decision

Decision: `modify`, then restore Phase 3d as the branch HEAD candidate.

The trial should remain as evidence against this version of sparse/global greedy. The implementation should not remain in the final scheduler.
