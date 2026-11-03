# Phase 0: Baseline Reproduction

Date: 2026-05-20
Branch: `fourth_strategy`
Base commit: `0860b38` plus fourth-strategy planning docs

## Reason

Fourth strategy is intended to branch from second strategy Phase 5, not from
third strategy. Before changing scheduler behavior, reproduce the second Phase 5
baseline under the current fourth-strategy validation matrix.

This prevents later bucket-local auction results from being compared against a
stale or non-reproducible baseline.

## Expected Result And Caveat

Second Phase 5 historical primary total was `2604` on the comparable 1000-step
public-style matrix:

| Case | Historical Phase 5 |
| --- | ---: |
| maze_1000 | 101 |
| room_1000 | 177 |
| random_1000 | 729 |
| bos_1000 | 360 |
| fulfill_1000 | 551 |
| orz_1000 | 368 |
| iron_1000 | 318 |

Phase 0 should stay close enough to this result to be a valid fourth-strategy
base. If it does not, implementation should pause and explain the reproducibility
gap before adding new code.

Actual Phase 0 acceptance total was `2564` with all hard-fail fields clean.
That is close enough to proceed, but it exposed wall-clock sensitivity:
`fulfill_1000` was `544` in a single historical-style check, `505` in the
acceptance matrix, and `470` when trend output plus `-d 3` were enabled.

Fourth strategy should therefore compare future probes against a same-protocol
local acceptance baseline. Trend output should be used for diagnosis only, not
for keep/revert acceptance.

## Limits

Second strategy does not include the third-strategy diagnostic CSV macros. Phase
0 therefore records normal output JSON and optional trend files. Scheduler
diagnostic CSV support can be added in a later instrumentation-only phase if
needed, but acceptance should stay trend-free because the scheduler is sensitive
to wall-clock budget effects.
