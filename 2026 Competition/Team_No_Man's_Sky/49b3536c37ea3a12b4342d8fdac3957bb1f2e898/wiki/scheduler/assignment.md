# Scheduler: Assignment

## Current Config

- Status: current
- Evidence: [solution/src/utils/config.hpp](../../solution/src/utils/config.hpp)

`kDefaults.scheduler.type` is `TOPK_HUNGARIAN_GREEDY`.

The current code check for this page was made on `2026-06-08`, HEAD
`f8a697f`.

## Historical May Claims

- Evidence: `solution/research/ideas/README.md`,
  `solution/research/schedulers_deep.md`,
  `solution/research/_archive/schedulers_deep.md`,
  `solution/research/_archive/REVIEW_sched_exec.md`,
  [solution/readme/scheduler/greedy_vs_default_scheduler.md](../../solution/readme/scheduler/greedy_vs_default_scheduler.md),
  [solution/readme/scheduler/improve.md](../../solution/readme/scheduler/improve.md)

Historical May roadmap claimed:

- TOPK/Hungarian source-weight sweeps were important on warehouse and dense.
- `MULTI_GREEDY` and `CONGESTION_GREEDY` were implemented but under-tested.
- Scheduler gains were often map-family dependent.

These claims remain useful as idea backlog, but they were written for an older
`PMSEPIBTX_LNS` context. Revalidate against current `EPIBTX + STEP`.

## Current Actionability

High-signal, low-code follow-up:

- paired source-weight sweep for `TOPK_HUNGARIAN_GREEDY`;
- explicit comparison with `MULTI_GREEDY` and `CONGESTION_GREEDY`;
- keep maze/room regressions visible, because average wins hid family-specific
  losses in older sweeps.

## Readme Ingest Note

[docs/solution_readme.md](../docs/solution_readme.md) indexes all historical
`solution/readme/scheduler/` files. Use it when deciding which raw scheduler
doc to open first.

## Next Check

Create an experiment page before running the next scheduler sweep, with exact
scenario set, ticks, delay setting, and pairing order.
