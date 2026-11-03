# Phase 4 Results

Status: complete.

## Summary

Phase 4 tested a narrow dense-start dispatch coverage profile. It does not add
auction logic. It keeps the existing local, adjacent, and global fallback order,
but when dense-start bucket signals are active it lowers per-agent scan caps so
the scheduler can assign more agents before the per-call budget is consumed.

Hard-fail fields stayed zero in all recorded normal and diagnostic runs:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

## Gate Result

`fulfill_500` is too short for normal finished-task count to be a stable success
metric, but it exposes the early dispatch backlog clearly.

| Run | Tasks | Assignment/free ratio | Dense rows | First five assignment counts | Avg elapsed ms | Max elapsed ms |
| --- | ---: | ---: | ---: | --- | ---: | ---: |
| baseline diagnostic fulfill_500 | 1 | 0.080 | 0 | `2, 3, 1, 4, 2` | 119.1 | 505 |
| Phase 4 diagnostic fulfill_500 | 1 | 0.105 | 11 | `32, 40, 43, 67, 68` | 114.2 | 500 |

Normal `fulfill_500` moved from `1` to `0`, which is not useful as a hard
decision signal at this horizon. The diagnostic gate did show the intended
effect: early rows assign tens of agents instead of only a few, with hard-fail
fields still zero.

## Primary Matrix

Compared against Phase 0 same-branch acceptance baseline:

| Case | Phase 0 | Phase 4 | Delta | Schedule Errors | Planner Errors | Entry Timeouts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze_1000 | 95 | 100 | +5 | 0 | 0 | 0 |
| room_1000 | 185 | 180 | -5 | 0 | 0 | 0 |
| random_1000 | 732 | 727 | -5 | 0 | 0 | 0 |
| bos_1000 | 360 | 363 | +3 | 0 | 0 | 0 |
| fulfill_1000 | 505 | 605 | +100 | 0 | 0 | 0 |
| orz_1000 | 366 | 364 | -2 | 0 | 0 | 0 |
| iron_1000 | 321 | 324 | +3 | 0 | 0 | 0 |
| Primary total | 2564 | 2663 | +99 | 0 | 0 | 0 |

## Diagnostic Notes

Phase 4 diagnostic `fulfill_1000` finished `620` tasks. Diagnostic runs are not
acceptance numbers, but they show the same mechanism as the gate:

| Case | Dense rows | Active rows | Assignment/free ratio | Avg elapsed ms | Max elapsed ms | First five assignment counts |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Phase 4 diagnostic fulfill_1000 | 12 | 61 | 0.121 | 69.1 | 506 | `29, 38, 42, 62, 64` |

`room_1000` is the only guard with a single-run drop beyond the original 2%
guard rule, but the dense profile is inactive there. A final diagnostic room run
finished `187` tasks and showed `dense_start_dispatch == 0` and
`scan_profile_enabled == 0` for all rows. Additional control runs show this case
has notable run-to-run variance under the same protocol:

| Build | room_1000 repeated tasks |
| --- | --- |
| Phase 4 current build | `180, 177, 180` |
| Phase 3 control worktree | `184, 166, 178` |

Interpretation: the observed `room` drop should not be treated as a causal
Phase 4 regression, but it should remain a first-class guard in the next phase.

## Decision

Keep Phase 4 as a candidate.

Reasons:

- primary total improved by `+99`
- `fulfill_1000` improved by `+100`, the targeted dense-start case
- all hard-fail fields stayed zero
- `bos`, `orz`, and `iron` stayed inside strategic guard thresholds
- the one strict guard concern, `room`, did not activate the new profile and
  reproduced broad run-to-run variance in a Phase 3 control worktree

Next phase should not return to auction immediately. It should first harden this
coverage profile:

- repeat guard checks under communication limits
- keep `room` as the first regression sentinel
- verify that dense-start activation remains data-derived on hidden-style
  instances
- avoid broad matching, global auction, or all-agent task pre-reservation
