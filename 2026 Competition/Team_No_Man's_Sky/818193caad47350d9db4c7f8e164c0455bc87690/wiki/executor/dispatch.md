# Executor: Dispatch

## Current Config

- Status: current
- Evidence: [solution/src/utils/config.hpp](../../solution/src/utils/config.hpp)

Current combined-stack notes and research commands use `PRIORITY_TPG`.

The current code/config check for this page was made on `2026-06-08`, HEAD
`f8a697f`.

## Known Constraints

- Evidence: [solution/CLAUDE.md](../../solution/CLAUDE.md),
  [solution/readme/AGENTS.md](../../solution/readme/AGENTS.md)

Do not violate prefix invariants. Do not rewrite `staged_actions` in ways the
simulator cannot validate. Executor experiments should be measured through
remote runs, not local `lifelong`.

## Historical Backlog

- Evidence: `solution/research/ideas/executor.md`,
  `solution/research/_archive/priority_tpg_deep.md`,
  `solution/research/_archive/REVIEW_sched_exec.md`,
  [solution/readme/executor/improve.md](../../solution/readme/executor/improve.md),
  `solution/readme/executor/next_session_tick_micro.md`

Older idea bank emphasizes:

- `PRIORITY_TPG` tie-breaking;
- chain bonus and random tie experiments;
- predict-state quality metrics.

## Readme Ingest Note

[docs/solution_readme.md](../docs/solution_readme.md) indexes all historical
executor docs, including the TICK_MICRO degradation handoff. Use those notes as
failure memory before adding another micro/inheritance experiment.

These are still plausible, but must be tested against the current EPIBTX STEP
default rather than the May PMSEPIBTX stack.

## Next Check

Before changing executor defaults, create a paired sweep page under
`wiki/experiments/` and define regression thresholds for dense, warehouse, and
tunnel separately.
