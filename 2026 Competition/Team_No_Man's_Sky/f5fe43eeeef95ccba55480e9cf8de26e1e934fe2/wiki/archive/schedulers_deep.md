# Archive Synthesis: Schedulers Deep Dive

## Raw Source

- `schedulers_deep.md`

## Status

Historical scheduler taxonomy and sweep-priority source.

## Key Claims

- `TOPK_HUNGARIAN_GREEDY` with source weight and top-K controls was treated as a
  strong default in the reviewed context.
- `HUNGARIAN_GREEDY` and `TOPK_HUNGARIAN_GREEDY` can fall back to heap mode on
  large N, making source weight the real variable.
- `MULTI_GREEDY`, `CONGESTION_GREEDY`, `SSP_GREEDY`, and `LNS2` were considered
  under-tested.
- Source weight is map-family dependent and can hide severe per-map losses.

## Current Caveats

Some file/enum lists may be old. Recheck current scheduler files and config
before implementation.

## Maintained Links

- [scheduler/assignment.md](../scheduler/assignment.md)
- [archive/review_sched_exec.md](review_sched_exec.md)

## Next Check

Run a paired source-weight sweep only after defining the scenario family and
noise threshold.
