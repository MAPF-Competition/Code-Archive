# Phase 5 Results

Status: complete.

## Summary

Phase 5 hardens the Phase 4 candidate with communication guards, repeated
sentinels, and diagnostic activation audits. No source changes were needed.

All normal and diagnostic runs kept hard-fail fields at zero:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

## Communication Guards

| Case | Tasks | Schedule Errors | Planner Errors | Entry Timeouts | Notes |
| --- | ---: | ---: | ---: | ---: | --- |
| maze_1000_t250 | 97 | 0 | 0 | 0 | no collapse; Phase 0 acceptance guard was 98 |
| iron_500_t250 | 94 | 0 | 0 | 0 | above strategic floor; Phase 0 acceptance guard was 93 |

## Sentinel Repeats

| Case | Runs | Min | Avg | Max | Hard-fail fields |
| --- | --- | ---: | ---: | ---: | --- |
| room_1000 | `190, 176, 183` | 176 | 183.0 | 190 | all zero |
| random_1000 | `722, 738, 736` | 722 | 732.0 | 738 | all zero |

The repeated sentinel runs do not show a causal dense-profile regression.
`room` remains noisy, but it also has positive runs above the Phase 0 baseline.

## Diagnostic Activation Audit

| Case | Tasks | Scan rows | Dense rows | Avg elapsed ms | Max elapsed ms | Interpretation |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| room_1000 | 186 | 0 | 0 | 1.45 | 78 | profile inactive |
| random_1000 | 735 | 0 | 0 | 5.10 | 303 | profile inactive |
| maze_1000_t250 | 94 | 0 | 0 | 0.01 | 3 | profile inactive |
| iron_500_t250 | 93 | 1 | 0 | 2.46 | 200 | large scan profile only; dense profile inactive |

Dense-start activation remains rare outside the targeted warehouse-like dense
case. The Phase 4 code path is therefore not implicated in the `room` or
communication guard variance.

## Decision

Keep Phase 4 unchanged and freeze it as the fourth-strategy base.

Next work should be final submission validation rather than more algorithmic
tuning:

- rerun the primary acceptance matrix once from the frozen base
- verify the submission-facing files and fixed API signatures
- confirm `./compile.sh` leaves `./build/lifelong`
- update final docs and commit
